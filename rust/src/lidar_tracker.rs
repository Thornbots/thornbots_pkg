// Copyright 2026 Thornbots
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License

//! The `lidar_tracker` node.

use std::collections::VecDeque;
use std::sync::Arc;
use std::time::Duration;

use rclrs::*;
use ros_env::builtin_interfaces::msg::Duration as DurationMsg;
use ros_env::dji_serial_bridge::msg::{PanelDetectionArray, RefSysStatus, TargetState};
use ros_env::nav_msgs::msg::OccupancyGrid;
use ros_env::sensor_msgs::msg::LaserScan;
use ros_env::std_msgs::msg::Header;
use ros_env::thornbots_pkg::msg::{LidarTrack, LidarTrackArray};
use ros_env::visualization_msgs::msg::{Marker, MarkerArray};
use thornbots_ros::node::{self, Result};
use thornbots_ros::tf::{self, At, Rotation, TfError, TfListener};

use crate::lidar_tracker_core::{
    sweep_is_still, Grid, Label, Point, Track, Tracker, DEFAULT_MARGIN,
};
use crate::target_selector::{is_excluded_by_team, team_from_ref_sys, Team};

#[cfg(test)]
mod tests;

type TfResult<T = ()> = std::result::Result<T, TfError>;

const MAP: &str = "map";
const CAMERA_MAX_AGE_S: f64 = 0.3;
const TF_WAIT_NS: i64 = 500_000_000;
const MAX_PENDING: usize = 8;

/// Divides, as rclcpp does: multiplying by 1e-9 can differ in the last bit.
fn seconds(ns: i64) -> f64 {
    ns as f64 / 1e9
}

fn nanoseconds(seconds: f64) -> i64 {
    (seconds * 1e9) as i64
}

/// As `tf2::Matrix3x3::getRPY`: 0 when pitched straight up or down, NaN for an all-zero quaternion.
fn heading([x, y, z, w]: Rotation) -> f64 {
    let s = 2.0 / (x * x + y * y + z * z + w * w);
    if ((x * z - w * y) * s).abs() >= 1.0 {
        return 0.0;
    }
    ((x * y + w * z) * s).atan2(1.0 - (y * y + z * z) * s)
}

struct State {
    node: Node,
    clock: Clock,
    tf: TfListener,
    tracker: Tracker,
    saved_map: bool,
    instantaneous: bool,
    rays_reversed: bool,
    odom_frame: String,
    /// rad/s
    max_rate: f64,
    map: Grid,
    /// s
    camera_stamp: Option<f64>,
    enemy_panel_stamp: Option<f64>,
    team: Option<Team>,
    target: Option<TargetState>,
    /// Scans waiting for TF, with their arrival time, ns.
    pending: VecDeque<(LaserScan, i64)>,
    height: f64,
    tracks: Publisher<LidarTrackArray>,
    markers: Publisher<MarkerArray>,
}

impl State {
    fn throttled(&self) -> LogParams<'_> {
        (&*self.node)
            .throttle(Duration::from_secs(5))
            .throttle_clock(ThrottleClock::Clock(&self.clock))
    }

    fn on_map(&mut self, message: OccupancyGrid) {
        self.map = Grid::default();
        if message.header.frame_id != MAP {
            return;
        }
        let info = message.info;
        self.map = Grid {
            width: info.width as i32,
            height: info.height as i32,
            resolution: info.resolution.into(),
            x: info.origin.position.x,
            y: info.origin.position.y,
            yaw: heading(tf::rotation(&info.origin.orientation)),
            cells: message.data,
        };
    }

    fn on_panels(&mut self, message: &PanelDetectionArray) {
        let stamp = seconds(node::nanoseconds(&message.header.stamp));
        self.camera_stamp = Some(stamp);
        let mut panels = message.detections.iter();
        if panels.any(|panel| !is_excluded_by_team(panel.class_id, self.team)) {
            self.enemy_panel_stamp = Some(stamp);
        }
    }

    fn on_target(&mut self, message: TargetState) {
        if message.clear {
            self.target = None;
        } else if message.valid {
            self.target = Some(message);
        }
    }

    fn on_scan(&mut self, scan: LaserScan) {
        self.pending.push_back((scan, self.clock.now().nsec));
        while self.pending.len() > MAX_PENDING {
            self.pending.pop_front();
        }
    }

    fn drain(&mut self) {
        while let Some((scan, arrival)) = self.pending.pop_front() {
            if self.clock.now().nsec < arrival {
                self.pending.clear();
                self.tracker.clear();
                return;
            }
            // Usually TF is a few ms behind the scan, so try again on the next tick.
            if let Err(error) = self.process(&scan) {
                if self.clock.now().nsec - arrival > TF_WAIT_NS {
                    log_warn!(
                        self.throttled(),
                        "Dropped scan: no capture-time TF within 0.5 s ({error})"
                    );
                } else {
                    self.pending.push_front((scan, arrival));
                    return;
                }
            }
        }
    }

    fn process(&mut self, scan: &LaserScan) -> TfResult {
        let start = node::nanoseconds(&scan.header.stamp);
        // f32, as the message fields are.
        let duration = if scan.time_increment > 0.0 && !scan.ranges.is_empty() {
            scan.time_increment * (scan.ranges.len() - 1) as f32
        } else {
            scan.scan_time.max(0.0)
        };
        let duration = nanoseconds(duration.into());
        let (sweep_start, end) = if self.instantaneous {
            (start - duration, start)
        } else {
            (start, start + duration)
        };
        if !self.saved_map || !self.map.valid() {
            self.tracker.clear();
            self.publish(&[], end);
            log_warn!(
                self.throttled(),
                "No saved field map: lidar tracks unavailable (saved_map={})",
                i32::from(self.saved_map)
            );
            return Ok(());
        }
        let frame = &scan.header.frame_id;
        let headings = self.sweep_headings(frame, sweep_start, end)?;
        let still = sweep_is_still(&headings, seconds(sweep_start), seconds(end), self.max_rate);
        if end > sweep_start && !still {
            log_info!(
                self.throttled(),
                "Skipping a sweep: the lidar was turning too fast"
            );
        } else {
            let (first, _) = self.tf.lookup(MAP, frame, At::Time(start))?;
            let (last, _) = self.tf.lookup(MAP, frame, At::Time(end))?;
            let (min, max) = (f64::from(scan.range_min), f64::from(scan.range_max));
            let steps = scan.ranges.len().saturating_sub(1).max(1) as f64;
            let rays: Vec<Option<Point>> = scan
                .ranges
                .iter()
                .enumerate()
                .map(|(i, range)| {
                    let range = f64::from(*range);
                    if !range.is_finite() || range < min || range > max {
                        return None;
                    }
                    let along = i as f64 / steps;
                    let fraction = if self.rays_reversed {
                        1.0 - along
                    } else {
                        along
                    };
                    let angle = f64::from(scan.angle_min + i as f32 * scan.angle_increment);
                    let pose = first.interpolate(&last, fraction);
                    let [x, y, _] = pose.apply([range * angle.cos(), range * angle.sin(), 0.0]);
                    Some(Point { x, y })
                })
                .collect();
            self.height = last.translation[2];
            self.tracker.update(seconds(end), &rays, &self.map);
        }
        // Missing camera data must not suppress lidar tracks.
        let _ = self.label(end);
        self.publish(&self.tracker.snapshot(seconds(end)), end);
        Ok(())
    }

    fn sweep_headings(&self, frame: &str, from: i64, to: i64) -> TfResult<Vec<(f64, f64)>> {
        const STEPS: i64 = 8;
        (0..=STEPS)
            .map(|k| {
                let t = from + (to - from) * k / STEPS;
                let (lidar, _) = self.tf.lookup(&self.odom_frame, frame, At::Time(t))?;
                Ok((seconds(t), heading(lidar.rotation)))
            })
            .collect()
    }

    fn label(&mut self, end: i64) -> TfResult {
        let (camera, _) = self.tf.lookup(MAP, "camera", At::Time(end))?;
        let mut enemy = None;
        if let Some(target) = &self.target {
            let age = seconds(end - node::nanoseconds(&target.header.stamp));
            if age.abs() <= CAMERA_MAX_AGE_S {
                // Not at the target's own stamp: TF may not reach one newer than this scan.
                let frame = &target.header.frame_id;
                let (cv, _) = self.tf.lookup(MAP, frame, At::Time(end))?;
                let (c, v) = (&target.center, &target.velocity);
                let [x, y, _] = cv.apply([c.x + v.x * age, c.y + v.y * age, c.z + v.z * age]);
                enemy = Some(Point { x, y });
            }
        }
        let end = seconds(end);
        // An enemy panel with no assigned target must not read as an empty view.
        let recent =
            |stamp: Option<f64>| stamp.is_some_and(|s| (end - s).abs() <= CAMERA_MAX_AGE_S);
        let camera_active = recent(self.camera_stamp) && !recent(self.enemy_panel_stamp);
        let [x, y, _] = camera.translation;
        let yaw = heading(camera.rotation);
        self.tracker
            .camera(end, Point { x, y }, yaw, enemy, camera_active);
        Ok(())
    }

    fn publish(&self, tracks: &[Track], stamp: i64) {
        let header = Header {
            stamp: node::stamp(stamp),
            frame_id: MAP.into(),
        };
        let mut markers = vec![Marker {
            header: header.clone(),
            action: Marker::DELETEALL,
            ..Marker::default()
        }];
        let mut messages = Vec::with_capacity(tracks.len());
        for track in tracks {
            let message = self.message(track, &header, stamp);
            markers.push(marker(track, &message));
            messages.push(message);
        }
        let array = LidarTrackArray {
            header,
            tracks: messages,
        };
        node::publish(&self.node, &self.tracks, array);
        node::publish(&self.node, &self.markers, MarkerArray { markers });
    }

    fn message(&self, track: &Track, header: &Header, stamp: i64) -> LidarTrack {
        // From the exact stamp: a double holds today's time only to about 0.2 us.
        let last_return = stamp - nanoseconds(seconds(stamp) - track.last_return);
        let mut out = LidarTrack {
            header: header.clone(),
            id: track.id,
            width: track.width as f32,
            hits: track.hits,
            last_return: node::stamp(last_return),
            label: track.label as u8,
            ..LidarTrack::default()
        };
        out.position.x = track.position.x;
        out.position.y = track.position.y;
        out.position.z = self.height;
        out.velocity.x = track.velocity.x;
        out.velocity.y = track.velocity.y;
        out
    }
}

fn marker(track: &Track, message: &LidarTrack) -> Marker {
    let mut marker = Marker {
        header: message.header.clone(),
        ns: "lidar_tracks".into(),
        id: track.id as i32,
        type_: Marker::SPHERE,
        action: Marker::ADD,
        lifetime: DurationMsg {
            sec: 0,
            nanosec: 500_000_000,
        },
        ..Marker::default()
    };
    marker.pose.position = message.position.clone();
    marker.pose.orientation.w = 1.0;
    marker.scale.x = track.width;
    marker.scale.y = track.width;
    marker.scale.z = 0.15;
    let bright = |label: Label, otherwise: f32| {
        if track.label == label {
            1.0
        } else {
            otherwise
        }
    };
    marker.color.a = 0.8;
    marker.color.r = bright(Label::Enemy, 0.4);
    marker.color.g = bright(Label::Unchecked, 0.4);
    marker.color.b = bright(Label::CheckedEmpty, 0.2);
    marker
}

/// Runs until dropped.
pub struct LidarTracker {
    _worker: Worker<State>,
    _map: WorkerSubscription<OccupancyGrid, State>,
    _panels: WorkerSubscription<PanelDetectionArray, State>,
    _ref_sys: WorkerSubscription<RefSysStatus, State>,
    _target: WorkerSubscription<TargetState, State>,
    _scan: WorkerSubscription<LaserScan, State>,
    _timer: WorkerTimer<State>,
}

impl LidarTracker {
    pub fn new(node: &Node) -> Result<Self> {
        let topic = |name, default| node::string_param(node, name, default);
        let margin = node::param(node, "lidar_obstacle_margin_m", DEFAULT_MARGIN)?;
        if !(0.0..=2.0).contains(&margin) {
            return Err("lidar_obstacle_margin_m must be in [0, 2]".into());
        }
        let state = State {
            node: Arc::clone(node),
            clock: node.get_clock(),
            tf: TfListener::new(node)?,
            tracker: Tracker::new(margin),
            saved_map: node::param(node, "saved_map", false)?,
            instantaneous: node::param(node, "scan_is_instantaneous", false)?,
            // sllidar publishes an upright lidar's rays last-measured first.
            rays_reversed: node::param(node, "rays_reversed", false)?,
            odom_frame: topic("odom_frame", "odom")?,
            max_rate: node::param(node, "max_lidar_rate_rad_s", 0.75)?,
            map: Grid::default(),
            camera_stamp: None,
            enemy_panel_stamp: None,
            team: None,
            target: None,
            pending: VecDeque::new(),
            height: 0.0,
            tracks: node.create_publisher("/lidar/tracks".keep_last(10))?,
            markers: node.create_publisher("/lidar/markers".keep_last(10))?,
        };
        if !state.max_rate.is_finite() || state.max_rate <= 0.0 {
            return Err("max_lidar_rate_rad_s must be positive".into());
        }
        let panels = topic("panel_array_topic", "/cv/panel_detections")?;
        let ref_sys = topic("ref_sys_topic", "/dji_serial_bridge/ref_sys")?;
        let target = topic("target_state_topic", "/cv/target_state")?;

        let worker = node.create_worker(state);
        Ok(Self {
            _map: worker.create_subscription(
                "/map".keep_last(1).transient_local().reliable(),
                |state: &mut State, message: OccupancyGrid| state.on_map(message),
            )?,
            _panels: worker.create_subscription(
                panels.keep_last(10),
                |state: &mut State, message: PanelDetectionArray| state.on_panels(&message),
            )?,
            _ref_sys: worker.create_subscription(
                ref_sys.sensor_data_qos(),
                |state: &mut State, message: RefSysStatus| {
                    state.team = team_from_ref_sys(message.robot_id, message.is_on_blue_team);
                },
            )?,
            _target: worker.create_subscription(
                target.keep_last(10),
                |state: &mut State, message: TargetState| state.on_target(message),
            )?,
            _scan: worker.create_subscription(
                "/scan".sensor_data_qos(),
                |state: &mut State, message: LaserScan| state.on_scan(message),
            )?,
            _timer: worker
                .create_timer_repeating(Duration::from_millis(10), |state: &mut State| {
                    state.drain()
                })?,
            _worker: worker,
        })
    }
}

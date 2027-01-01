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

use std::f64::consts::{FRAC_1_SQRT_2, PI};
use std::sync::{Mutex, MutexGuard};
use std::thread::{sleep, JoinHandle};
use std::time::Instant;

use ros_env::dji_serial_bridge::msg::PanelDetection;
use ros_env::geometry_msgs::msg::TransformStamped;
use ros_env::tf2_msgs::msg::TFMessage;

use super::*;

/// The rigs share topic names, so they take turns.
static TURN: Mutex<()> = Mutex::new(());

const TAU_360: f32 = (2.0 * PI / 360.0) as f32;

#[derive(Clone, Copy)]
struct Setup {
    saved_map: bool,
    rolling: bool,
    odom: &'static str,
}

const STILL: Setup = Setup {
    saved_map: true,
    rolling: false,
    odom: "odom",
};

struct Rig {
    clock: Clock,
    moving: Publisher<TFMessage>,
    scan: Publisher<LaserScan>,
    target: Publisher<TargetState>,
    camera: Publisher<PanelDetectionArray>,
    referee: Publisher<RefSysStatus>,
    latest: Arc<Mutex<Option<LidarTrackArray>>>,
    commands: Arc<ExecutorCommands>,
    spinning: Option<JoinHandle<()>>,
    _kept: Vec<Box<dyn std::any::Any>>,
    _turn: MutexGuard<'static, ()>,
}

impl Drop for Rig {
    fn drop(&mut self) {
        self.commands.halt_spinning();
        if let Some(thread) = self.spinning.take() {
            let _ = thread.join();
        }
    }
}

fn wait(seconds: f64) {
    sleep(Duration::from_secs_f64(seconds));
}

fn link(at: i64, parent: &str, child: &str, xy: f64) -> TransformStamped {
    let mut tf = TransformStamped::default();
    tf.header.stamp = node::stamp(at);
    tf.header.frame_id = parent.into();
    tf.child_frame_id = child.into();
    tf.transform.translation.x = xy;
    tf.transform.translation.y = xy;
    tf.transform.rotation.w = 1.0;
    tf
}

fn empty_scan(at: i64) -> LaserScan {
    let mut scan = LaserScan {
        angle_min: -PI as f32,
        angle_increment: TAU_360,
        range_min: 0.05,
        range_max: 12.0,
        ranges: vec![f32::INFINITY; 360],
        ..LaserScan::default()
    };
    scan.header.stamp = node::stamp(at);
    scan.header.frame_id = "lidar".into();
    scan
}

fn head_ahead(at: i64) -> LaserScan {
    let mut scan = empty_scan(at);
    scan.ranges[177..=183].fill(2.0);
    scan
}

fn panels(at: i64, class_id: Option<i32>) -> PanelDetectionArray {
    let mut frame = PanelDetectionArray::default();
    frame.header.stamp = node::stamp(at);
    frame.detections = class_id
        .map(|class_id| PanelDetection {
            class_id,
            ..PanelDetection::default()
        })
        .into_iter()
        .collect();
    frame
}

impl Rig {
    fn start(setup: Setup) -> Self {
        let turn = TURN.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
        let mut executor = Context::default().create_basic_executor();
        let arguments = [
            "--ros-args".to_string(),
            "-p".into(),
            format!("saved_map:={}", setup.saved_map),
            "-p".into(),
            format!("scan_is_instantaneous:={}", !setup.rolling),
            "-p".into(),
            format!("rays_reversed:={}", setup.rolling),
            "-p".into(),
            format!("odom_frame:={}", setup.odom),
        ];
        let tracker = executor
            .create_node("lidar_tracker".arguments(arguments))
            .unwrap();
        let tracker = LidarTracker::new(&tracker).unwrap();
        let io = executor.create_node("rig").unwrap();
        let clock = io.get_clock();
        let map = io
            .create_publisher::<OccupancyGrid>("/map".keep_last(1).transient_local().reliable())
            .unwrap();
        let fixed = io
            .create_publisher::<TFMessage>("/tf_static".keep_last(1).transient_local().reliable())
            .unwrap();
        let latest = Arc::new(Mutex::new(None));
        let heard = Arc::clone(&latest);
        let tracks = io
            .create_subscription("/lidar/tracks".keep_last(10), move |m: LidarTrackArray| {
                *heard.lock().unwrap() = Some(m);
            })
            .unwrap();
        let scan = io.create_publisher("/scan".sensor_data_qos()).unwrap();
        let target = io
            .create_publisher("/cv/target_state".keep_last(10))
            .unwrap();
        let camera = io
            .create_publisher("/cv/panel_detections".keep_last(10))
            .unwrap();
        let referee = io
            .create_publisher("/dji_serial_bridge/ref_sys".sensor_data_qos())
            .unwrap();
        let moving = tf::broadcaster(&io).unwrap();

        let mut grid = OccupancyGrid::default();
        grid.header.frame_id = "map".into();
        grid.info.width = 100;
        grid.info.height = 100;
        grid.info.resolution = 0.1;
        grid.info.origin.orientation.w = 1.0;
        grid.data = vec![0; 10000];
        map.publish(grid).unwrap();
        let now = clock.now().nsec;
        let links = ["lidar", "camera"].map(|child| link(now, "odom", child, 5.0));
        fixed
            .publish(TFMessage {
                transforms: links.into(),
            })
            .unwrap();

        let commands = Arc::clone(executor.commands());
        let spinning = std::thread::spawn(move || {
            executor.spin(SpinOptions::default());
        });
        let rig = Self {
            clock,
            moving,
            scan,
            target,
            camera,
            referee,
            latest,
            commands,
            spinning: Some(spinning),
            _kept: vec![
                Box::new(tracker),
                Box::new(map),
                Box::new(fixed),
                Box::new(tracks),
                Box::new(io),
            ],
            _turn: turn,
        };
        rig.connect();
        rig
    }

    fn connect(&self) {
        let deadline = Instant::now() + Duration::from_secs(20);
        loop {
            // TF history from before the first scan.
            self.send(link(self.now(), "map", "odom", 0.0));
            let counts = [
                self.moving.get_subscription_count().unwrap(),
                self.scan.get_subscription_count().unwrap(),
                self.target.get_subscription_count().unwrap(),
                self.camera.get_subscription_count().unwrap(),
                self.referee.get_subscription_count().unwrap(),
            ];
            if counts.iter().all(|count| *count > 0) {
                break;
            }
            assert!(Instant::now() < deadline, "not connected: {counts:?}");
            wait(0.02);
        }
        self.send(link(self.now(), "map", "odom", 0.0));
        wait(0.2);
    }

    fn now(&self) -> i64 {
        self.clock.now().nsec
    }

    fn send(&self, transform: TransformStamped) {
        self.moving
            .publish(TFMessage {
                transforms: vec![transform],
            })
            .unwrap();
    }

    /// Turns the lidar about itself by `yaw` during a sweep of `scan_time` ending at `at`.
    fn scan_at(&self, at: i64, yaw: f64, scan_time: f64) {
        self.camera.publish(panels(at, None)).unwrap();
        for back in [scan_time + 0.01, 0.0] {
            let angle: f64 = if back > 0.0 && scan_time > 0.0 {
                0.0
            } else {
                yaw
            };
            let mut pose = link(at - nanoseconds(back), "map", "odom", 0.0);
            let (sin, cos) = angle.sin_cos();
            pose.transform.translation.x = 5.0 - 5.0 * cos + 5.0 * sin;
            pose.transform.translation.y = 5.0 - 5.0 * sin - 5.0 * cos;
            pose.transform.rotation.z = (angle / 2.0).sin();
            pose.transform.rotation.w = (angle / 2.0).cos();
            self.send(pose);
        }
        wait(0.03);
        let mut scan = head_ahead(at);
        scan.scan_time = scan_time as f32;
        self.scan.publish(scan).unwrap();
        wait(0.07);
    }

    fn sweep(&self, with_target: bool, panel_class: Option<i32>) {
        let at = self.now();
        self.send(link(self.now(), "map", "odom", 0.0));
        self.camera.publish(panels(at, panel_class)).unwrap();
        if with_target {
            let mut state = TargetState::default();
            state.header.stamp = node::stamp(at + 50_000_000);
            state.header.frame_id = "odom".into();
            state.valid = true;
            state.center.x = 7.2;
            state.center.y = 5.0;
            self.target.publish(state).unwrap();
        }
        wait(0.03);
        self.scan.publish(head_ahead(at)).unwrap();
        wait(0.07);
    }

    fn latest(&self) -> LidarTrackArray {
        let latest = self.latest.lock().unwrap();
        latest.clone().expect("no tracks message")
    }

    fn only_track(&self) -> LidarTrack {
        let tracks = self.latest().tracks;
        assert_eq!(tracks.len(), 1);
        tracks[0].clone()
    }
}

#[track_caller]
fn assert_near(a: f64, b: f64, tolerance: f64) {
    assert!(
        (a - b).abs() <= tolerance,
        "{a} is not within {tolerance} of {b}"
    );
}

const TENTH: i64 = 100_000_000;

#[test]
fn a_target_stamped_ahead_of_tf_still_labels_its_track() {
    let rig = Rig::start(STILL);
    for _ in 0..4 {
        rig.sweep(true, None);
    }
    assert_eq!(rig.latest().header.frame_id, "map");
    let track = rig.only_track();
    assert_near(track.position.x, 7.0, 0.05);
    assert_near(track.position.y, 5.0, 0.05);
    assert!(track.hits >= 3);
    assert_eq!(track.label, LidarTrack::ENEMY);
}

#[test]
fn a_look_without_a_target_checks_the_track() {
    let rig = Rig::start(STILL);
    for _ in 0..12 {
        rig.sweep(false, None);
    }
    assert_eq!(rig.only_track().label, LidarTrack::CHECKED_EMPTY);
}

#[test]
fn a_visible_enemy_without_a_target_is_not_checked_empty() {
    let rig = Rig::start(STILL);
    rig.referee
        .publish(RefSysStatus {
            robot_id: 107,
            is_on_blue_team: true,
            ..RefSysStatus::default()
        })
        .unwrap();
    wait(0.1);
    for _ in 0..12 {
        rig.sweep(false, Some(6));
    }
    assert_eq!(rig.only_track().label, LidarTrack::UNCHECKED);
    for _ in 0..14 {
        rig.sweep(false, Some(2));
    }
    assert_eq!(rig.only_track().label, LidarTrack::CHECKED_EMPTY);
}

/// The lidar is fixed in odom here, so turn that in map.
const TURNING: Setup = Setup {
    odom: "map",
    ..STILL
};

#[test]
fn a_look_away_during_a_skipped_sweep_restarts_the_look() {
    let rig = Rig::start(TURNING);
    let begin = rig.now();
    for i in 0..4 {
        rig.scan_at(begin + i * TENTH, 0.0, 0.0);
    }
    rig.scan_at(begin + 4 * TENTH, 1.0, 0.08);
    for i in 5..9 {
        rig.scan_at(begin + i * TENTH, 0.0, 0.0);
    }
    let track = rig.only_track();
    assert_eq!(track.hits, 8);
    assert_eq!(track.label, LidarTrack::UNCHECKED);
    assert_eq!(track.last_return, rig.latest().header.stamp);
    for i in 9..13 {
        rig.scan_at(begin + i * TENTH, 0.0, 0.0);
    }
    assert_eq!(rig.only_track().label, LidarTrack::CHECKED_EMPTY);
}

#[test]
fn a_restarted_clock_drops_tracks_when_its_first_sweep_is_skipped() {
    let rig = Rig::start(TURNING);
    let begin = rig.now();
    for i in 0..3 {
        rig.scan_at(begin + i * TENTH, 0.0, 0.0);
    }
    rig.only_track();
    let restarted = begin - 50 * TENTH;
    rig.scan_at(restarted, 1.0, 0.08);
    assert_eq!(rig.latest().header.stamp, node::stamp(restarted));
    assert!(rig.latest().tracks.is_empty());
}

#[test]
fn reversed_rays_are_deskewed_in_measured_order() {
    let rig = Rig::start(Setup {
        rolling: true,
        ..STILL
    });
    // The robot behind is in the first published rays, which sllidar measured last.
    let begin = rig.now();
    for t in [0.0, 0.15] {
        let mut pose = link(begin + nanoseconds(t), "map", "odom", 0.0);
        pose.transform.translation.x = 2.0 * t;
        rig.send(pose);
    }
    wait(0.05);
    let mut scan = empty_scan(begin);
    scan.time_increment = (0.1 / 359.0) as f32;
    scan.ranges[..=6].fill(2.0);
    rig.scan.publish(scan).unwrap();
    wait(0.2);
    assert_near(rig.only_track().position.x, 3.2, 0.03);
}

#[test]
fn without_a_saved_map_there_are_no_tracks() {
    let rig = Rig::start(Setup {
        saved_map: false,
        ..STILL
    });
    for _ in 0..3 {
        rig.sweep(false, None);
    }
    assert!(rig.latest().tracks.is_empty());
}

#[test]
fn heading_matches_tf2_at_its_edges() {
    assert!(heading([0.0; 4]).is_nan());
    assert_eq!(heading([0.0, FRAC_1_SQRT_2, 0.0, FRAC_1_SQRT_2]), 0.0);
    let turned = heading([0.0, 0.0, 2.0 * 0.5f64.sin(), 2.0 * 0.5f64.cos()]);
    assert_near(turned, 1.0, 1e-15);
}

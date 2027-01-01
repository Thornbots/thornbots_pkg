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
// along with this program.  If not, see <https://www.gnu.org/licenses/>.
use std::collections::{HashSet, VecDeque};
use std::f64::consts::PI;
use std::sync::Arc;
use std::time::Duration;

use rclrs::*;
use ros_env::dji_serial_bridge::msg::{CVTarget, RefSysStatus, TargetState};
use ros_env::std_msgs::msg::{Header, UInt32};
use ros_env::thornbots_pkg::msg::{LidarTrack, LidarTrackArray};
use thornbots_nodes::epoch_zero::{self, Timers};
use thornbots_nodes::lidar_tracker_core::{Label, LookPicker, Point, Track};
use thornbots_nodes::point_to_cv_target::{enemy_zone, IdleLook, LatencyStat, Source, Vector3};
use thornbots_ros::node::{self, Result};
use thornbots_ros::tf::{At, TfListener, Transform};

/// Under lidar_tracker's look_half_angle (0.35 rad), so the track stays in the look.
const LIDAR_LOOK_SWITCH_RAD: f64 = 0.25;
const TRACKS_MAX_AGE_S: f64 = 0.5;
const LIDAR_LOOK_SETTLE_S: f64 = 2.0;
const LINK_TIMEOUT_S: f64 = 0.6;
const WATCHDOG_PERIOD: Duration = Duration::from_millis(100);
const MAX_PENDING_TRACKS: usize = 8;

type Lookup = Box<dyn Fn(&str, &str, At) -> std::result::Result<Transform, String> + Send + Sync>;

struct Params {
    target_state_topic: String,
    odom_frame: String,
    navigation_frame: String,
    muzzle_frame: String,
    hold: bool,
    idle_zone: Option<Vector3>,
    red_start: [f64; 2],
    blue_start: [f64; 2],
    /// Blue, when a team was given.
    explicit_team: Option<bool>,
    idle_height_m: f64,
    idle_rate_rad_s: f64,
    idle_switch_rad: f64,
    /// false only in lockstep simulation: look up by stamp, not by whatever TF arrived last.
    allow_latest_tf: bool,
    tf_lookup_lag_s: f64,
    nav_tf_lookup_lag_s: f64,
}

fn required(node: &Node, name: &str) -> Result<f64> {
    let parameter = node
        .declare_parameter::<f64>(name)
        .mandatory()
        .map_err(|e| format!("parameter {name}: {e}"))?;
    let value = parameter.get();
    // Dropping the handle undeclares the parameter.
    std::mem::forget(parameter);
    Ok(value)
}

impl Params {
    fn read(node: &Node) -> Result<Self> {
        let text = |name, default| node::string_param(node, name, default);
        let number = |name, default: f64| node::param(node, name, default);

        let zone: Arc<[f64]> = node::param(node, "idle_zone", Arc::from([]))?;
        let idle_zone = match zone[..] {
            [] => None,
            [x, y] if x.is_finite() && y.is_finite() => Some([x, y, 0.0]),
            _ => return Err("idle_zone must be empty or two finite field coordinates".into()),
        };
        let hold = match text("idle_direction", "zone")?.as_str() {
            "zone" => false,
            "hold" => true,
            _ => return Err("idle_direction must be zone or hold".into()),
        };
        let red_start = [
            required(node, "red_start_x")?,
            required(node, "red_start_y")?,
        ];
        let blue_start = [
            required(node, "blue_start_x")?,
            required(node, "blue_start_y")?,
        ];
        if red_start.iter().chain(&blue_start).any(|v| !v.is_finite()) {
            return Err("Team starts must be finite field coordinates".into());
        }
        let explicit_team = match text("explicit_team", "")?.as_str() {
            "" => None,
            "red" => Some(false),
            "blue" => Some(true),
            _ => return Err("explicit_team must be empty, red or blue".into()),
        };
        let params = Self {
            target_state_topic: text("target_state_topic", "/cv/target_state")?,
            odom_frame: text("odom_frame", "odom")?,
            navigation_frame: text("navigation_frame", "nav_odom")?,
            muzzle_frame: text("muzzle_frame", "muzzle")?,
            hold,
            idle_zone,
            red_start,
            blue_start,
            explicit_team,
            idle_height_m: number("idle_height_m", 0.15)?,
            idle_rate_rad_s: number("idle_rate_rad_s", 0.5)?,
            idle_switch_rad: number("idle_switch_rad", PI / 6.0)?,
            allow_latest_tf: node::param(node, "allow_latest_tf", true)?,
            tf_lookup_lag_s: number("tf_lookup_lag_s", 0.0)?,
            nav_tf_lookup_lag_s: number("nav_tf_lookup_lag_s", 0.0)?,
        };
        let not_negative = |v: f64| v.is_finite() && v >= 0.0;
        if !not_negative(params.idle_rate_rad_s)
            || params.idle_rate_rad_s == 0.0
            || !not_negative(params.idle_switch_rad)
        {
            return Err("idle rate/switch must be finite and nonnegative".into());
        }
        if !not_negative(params.tf_lookup_lag_s) || !not_negative(params.nav_tf_lookup_lag_s) {
            return Err("TF lookup lags must be finite and nonnegative".into());
        }
        Ok(params)
    }
}

#[derive(Clone, Debug, PartialEq)]
enum Output {
    Target(CVTarget),
    NoTarget(Header),
    Tick(Header),
    StateAck(Header),
    Fallbacks(u32),
}

// Divides, unlike `node::seconds`, to match the C++ nodes to the last bit.
fn seconds(nanoseconds: i64) -> f64 {
    nanoseconds as f64 / 1e9
}

fn ahead(transform: &Transform, distance: f64, height: f64) -> Vector3 {
    let ([x, y, _], yaw) = (transform.translation, transform.yaw());
    [x + distance * yaw.cos(), y + distance * yaw.sin(), height]
}

/// Sends idle look points while no target is assigned. Times passed in are ns.
struct Looker {
    params: Params,
    lookup: Lookup,
    log: String,
    clock: Clock,
    blue: bool,
    idle: IdleLook,
    assigned_at: Option<i64>,
    latest_track: Option<u32>,
    target: Vector3,
    last_sent_point: Option<Vector3>,
    pending_tracks: VecDeque<LidarTrackArray>,
    tracks: Vec<Track>,
    picker: LookPicker,
    latency: LatencyStat,
    fallbacks: u32,
    resolved: HashSet<(String, String)>,
    out: Vec<Output>,
}

impl Looker {
    fn new(params: Params, lookup: Lookup, log: String, clock: Clock) -> Self {
        Self {
            blue: params.explicit_team.unwrap_or(false),
            params,
            lookup,
            log,
            clock,
            idle: IdleLook::default(),
            assigned_at: None,
            latest_track: None,
            target: [0.0; 3],
            last_sent_point: None,
            pending_tracks: VecDeque::new(),
            tracks: Vec::new(),
            picker: LookPicker::default(),
            latency: LatencyStat::default(),
            fallbacks: 0,
            resolved: HashSet::new(),
            out: Vec::new(),
        }
    }

    fn throttled(&self, seconds: u64) -> LogParams<'_> {
        self.log
            .as_str()
            .throttle(Duration::from_secs(seconds))
            .throttle_clock(ThrottleClock::Clock(&self.clock))
    }

    fn on_target_state(&mut self, message: TargetState, now: i64) {
        // Expire the held state before replacing it, even between ticks.
        self.check_timeout(now);
        if self.latest_track != Some(message.robot_track_id) {
            log_info!(
                self.log.as_str(),
                "target_state: tracking robot {}",
                message.robot_track_id
            );
        }
        if message.clear || message.valid {
            self.latest_track = Some(message.robot_track_id);
            let c = &message.center;
            if message.clear {
                self.assigned_at = None;
                self.idle.target_seen(seconds(now), self.idle.last_enemy());
            } else {
                self.assigned_at = Some(now);
                self.target = [c.x, c.y, c.z];
                self.idle.target_seen(seconds(now), self.target);
            }
            let latency_s = seconds(now - node::nanoseconds(&message.header.stamp));
            if latency_s >= 0.0 {
                self.latency.add(latency_s);
                log_info!(
                    self.throttled(10),
                    "target_state age on arrival: {:.1} ms now, {:.1} ms mean over {} samples",
                    latency_s * 1e3,
                    self.latency.mean() * 1e3,
                    self.latency.count()
                );
            }
        }
        self.out.push(Output::StateAck(message.header));
    }

    fn on_ref_sys(&mut self, message: &RefSysStatus) {
        // The blue bit reads 0 while robot_id is 0, which is no evidence against a set team.
        let blue = if self.params.explicit_team.is_some() && message.robot_id == 0 {
            self.blue
        } else {
            message.is_on_blue_team
        };
        if self.blue != blue {
            self.idle.reset();
            self.last_sent_point = None;
        }
        self.blue = blue;
        // A NaN angle fails this too.
        if message.delta_angle_got_hit_in.abs() <= std::f32::consts::PI {
            self.idle
                .hit(seconds(node::nanoseconds(&message.header.stamp)));
        }
    }

    fn on_lidar_tracks(&mut self, message: LidarTrackArray) {
        self.pending_tracks.push_back(message);
        while self.pending_tracks.len() > MAX_PENDING_TRACKS {
            self.pending_tracks.pop_front();
        }
    }

    fn lookup_tf(
        &mut self,
        target: &str,
        source: &str,
        lag_s: f64,
        now: i64,
    ) -> std::result::Result<Transform, String> {
        if self.params.allow_latest_tf {
            return (self.lookup)(target, source, At::Latest);
        }
        let at = now - (lag_s * 1e9) as i64;
        if at <= 0 {
            return Err(format!("the simulation has not run {lag_s:.6} s yet"));
        }
        let pair = (target.to_string(), source.to_string());
        let found = (self.lookup)(target, source, At::Time(at));
        match &found {
            Ok(_) => {
                self.resolved.insert(pair);
            }
            // Until a pair first resolves it is only coming up, not a miss.
            Err(error) if self.resolved.contains(&pair) => {
                self.fallbacks += 1;
                self.out.push(Output::Fallbacks(self.fallbacks));
                if self.fallbacks <= 20 {
                    log_warn!(
                        self.log.as_str(),
                        "latest-TF fallback #{} for {target}<-{source}: {error}",
                        self.fallbacks
                    );
                }
            }
            Err(_) => {}
        }
        found
    }

    fn lidar_look(&mut self, now: i64, gun: Vector3) -> Option<Track> {
        // Not lookup_tf: a wait here is normal and must not count as a latest-TF fallback.
        let newest = self
            .pending_tracks
            .iter()
            .enumerate()
            .rev()
            .find_map(|(i, array)| {
                let at = match node::nanoseconds(&array.header.stamp) {
                    0 => At::Latest,
                    ns => At::Time(ns),
                };
                (self.lookup)(&self.params.odom_frame, &array.header.frame_id, at)
                    .ok()
                    .map(|transform| (i, transform))
            });
        if let Some((i, transform)) = newest {
            self.tracks.clear();
            for array in self.pending_tracks.drain(..=i).skip(i) {
                let stamp = seconds(node::nanoseconds(&array.header.stamp));
                self.tracks.extend(array.tracks.iter().map(|m| {
                    let (p, v) = (&m.position, &m.velocity);
                    let [x, y, _] = transform.apply([p.x, p.y, p.z]);
                    let [vx, vy, _] = transform.rotate([v.x, v.y, v.z]);
                    let mut track = Track::default();
                    track.id = m.id;
                    track.position = Point { x, y };
                    track.velocity = Point { x: vx, y: vy };
                    track.stamp = stamp;
                    track.hits = m.hits;
                    track.label = match m.label {
                        LidarTrack::ENEMY => Label::Enemy,
                        LidarTrack::CHECKED_EMPTY => Label::CheckedEmpty,
                        _ => Label::Unchecked,
                    };
                    track
                }));
            }
        }
        let now_s = seconds(now);
        let predicted: Vec<Track> = self
            .tracks
            .iter()
            .filter(|track| (now_s - track.stamp).abs() <= TRACKS_MAX_AGE_S)
            .cloned()
            .map(|mut track| {
                let age = now_s - track.stamp;
                track.position.x += track.velocity.x * age;
                track.position.y += track.velocity.y * age;
                track
            })
            .collect();
        self.picker.pick(
            &predicted,
            Point {
                x: gun[0],
                y: gun[1],
            },
            now_s,
            PI / self.params.idle_rate_rad_s + LIDAR_LOOK_SETTLE_S,
        )
    }

    fn gun_pose(&mut self, now: i64) -> Option<Transform> {
        let (odom, muzzle) = (
            self.params.odom_frame.clone(),
            self.params.muzzle_frame.clone(),
        );
        self.lookup_tf(&odom, &muzzle, self.params.tf_lookup_lag_s, now)
            .inspect_err(|error| {
                log_error!(
                    self.throttled(1),
                    "TF lookup {odom}<-{muzzle} failed: {error}"
                );
            })
            .ok()
    }

    /// The enemy's zone, or straight ahead until navigation is up.
    fn zone(&mut self, gun: &Transform, now: i64) -> Vector3 {
        let (odom, navigation) = (
            self.params.odom_frame.clone(),
            self.params.navigation_frame.clone(),
        );
        let lag_s = self.params.nav_tf_lookup_lag_s;
        match self.lookup_tf(&odom, &navigation, lag_s, now) {
            Ok(transform) => {
                let p = &self.params;
                transform.apply(p.idle_zone.unwrap_or_else(|| {
                    enemy_zone(self.blue, p.red_start, p.blue_start, p.idle_height_m)
                }))
            }
            Err(error) => {
                log_warn!(
                    self.throttled(2),
                    "Idle zone waits for nav_odom->odom: {error}"
                );
                ahead(gun, 3.0, gun.translation[2])
            }
        }
    }

    fn idle_point(&mut self, now: i64) -> Option<Vector3> {
        let now_s = seconds(now);
        let Some(gun) = self.gun_pose(now) else {
            self.picker.pause();
            return self.last_sent_point;
        };
        let zone = self.zone(&gun, now);
        let hold = self.params.hold;
        let height = self.params.idle_height_m;
        let mut switch_rad = self.params.idle_switch_rad;
        let mut source = self.idle.source(now_s, 0.0, hold, true);
        let mut track = None;
        if source == Source::LidarTrack {
            track = self.lidar_look(now, gun.translation);
            source = self.idle.source(now_s, 0.0, hold, track.is_some());
        } else {
            self.picker.pause();
        }
        let desired = match (source, track) {
            (Source::Hit | Source::Hold, _) => {
                self.idle.reset();
                return Some(ahead(&gun, 3.0, height));
            }
            (Source::LidarTrack, Some(track)) => {
                switch_rad = switch_rad.min(LIDAR_LOOK_SWITCH_RAD);
                [track.position.x, track.position.y, height]
            }
            (Source::LastEnemy, _) => {
                let [x, y, z] = self.idle.last_enemy();
                [x, y, if z.is_finite() && z > 0.0 { z } else { height }]
            }
            _ => [zone[0], zone[1], height],
        };
        Some(self.idle.point(
            now_s,
            gun.translation,
            gun.yaw(),
            desired,
            self.params.idle_rate_rad_s,
            switch_rad,
        ))
    }

    fn check_timeout(&mut self, now: i64) {
        let Some(assigned_at) = self.assigned_at else {
            return;
        };
        let age_s = seconds(now - assigned_at);
        if (0.0..LINK_TIMEOUT_S).contains(&age_s) {
            return;
        }
        self.assigned_at = None;
        self.idle.target_seen(seconds(now), self.idle.last_enemy());
        log_info!(
            self.log.as_str(),
            "Newest '{}' is {age_s:.2} s old - no target until the next one arrives.",
            self.params.target_state_topic
        );
    }

    fn on_publish_tick(&mut self, now: i64) {
        self.check_timeout(now);
        let stamped = |frame_id: &str| Header {
            stamp: node::stamp(now),
            frame_id: frame_id.into(),
        };
        let mut tick = stamped("");
        if self.assigned_at.is_some() {
            self.picker.reset();
            self.idle.target_seen(seconds(now), self.target);
        } else if let Some(point) = self.idle_point(now) {
            tick = stamped(&self.params.odom_frame);
            self.last_sent_point = Some(point);
            let [x, y, z] = point.map(|v| v as f32);
            self.out.push(Output::Target(CVTarget {
                header: tick.clone(),
                x,
                y,
                z,
                turn_to_hit: true,
                ..CVTarget::default()
            }));
        }
        if tick.frame_id.is_empty() {
            self.out.push(Output::NoTarget(tick.clone()));
        }
        self.out.push(Output::Tick(tick));
    }
}

enum Input {
    State(TargetState),
    RefSys(RefSysStatus),
    Tracks(LidarTrackArray),
}

struct PointToCvTarget {
    node: Node,
    clock: Clock,
    looker: Looker,
    inbox: Vec<Input>,
    target: Publisher<CVTarget>,
    fallbacks: Publisher<UInt32>,
    no_target: Option<Publisher<Header>>,
    tick: Option<Publisher<Header>>,
    state_ack: Option<Publisher<Header>>,
}

impl PointToCvTarget {
    fn run(&mut self, step: impl FnOnce(&mut Looker, i64)) {
        step(&mut self.looker, self.clock.now().nsec);
        for output in self.looker.out.drain(..) {
            let (publisher, header) = match output {
                Output::Target(target) => {
                    node::publish(&self.node, &self.target, target);
                    continue;
                }
                Output::Fallbacks(data) => {
                    node::publish(&self.node, &self.fallbacks, UInt32 { data });
                    continue;
                }
                Output::NoTarget(header) => (&self.no_target, header),
                Output::Tick(header) => (&self.tick, header),
                Output::StateAck(header) => (&self.state_ack, header),
            };
            if let Some(publisher) = publisher {
                node::publish(&self.node, publisher, header);
            }
        }
    }

    fn handle_inbox(&mut self) {
        for input in std::mem::take(&mut self.inbox) {
            self.run(|looker, now| match input {
                Input::State(message) => looker.on_target_state(message, now),
                Input::RefSys(message) => looker.on_ref_sys(&message),
                Input::Tracks(message) => looker.on_lidar_tracks(message),
            });
        }
    }
}

struct Running {
    _states: WorkerSubscription<TargetState, PointToCvTarget>,
    _ref_sys: WorkerSubscription<RefSysStatus, PointToCvTarget>,
    _tracks: Option<WorkerSubscription<LidarTrackArray, PointToCvTarget>>,
    _inbox: ActivityListener<PointToCvTarget>,
    _timers: Timers<PointToCvTarget>,
}

fn start(node: &Node) -> Result<Running> {
    let topic = |name, default| node::string_param(node, name, default);
    let params = Params::read(node)?;
    let output_topic = topic("output_topic", "/cv/target")?;
    let rate_hz = node::param(node, "cv_target_publish_rate_hz", 40.0)?;
    let period_ns = 1.0 / rate_hz * 1e9;
    if !(0.0..i64::MAX as f64).contains(&period_ns) {
        return Err("cv_target_publish_rate_hz must be positive".into());
    }
    let publish_period = Duration::from_nanos(period_ns as u64);

    let fallbacks: Publisher<UInt32> = node.create_publisher(
        "~/latest_tf_fallbacks"
            .keep_last(1)
            .reliable()
            .transient_local(),
    )?;
    fallbacks.publish(UInt32::default())?;
    let tf = TfListener::new(node)?;
    let lookup: Lookup = Box::new(move |target, source, at| {
        tf.lookup(target, source, at)
            .map(|(transform, _)| transform)
            .map_err(|error| error.to_string())
    });
    // Empty topics are off.
    let header = |name, depth| -> Result<Option<Publisher<Header>>> {
        let topic = topic(name, "")?;
        Ok(match topic.as_str() {
            "" => None,
            topic => Some(node.create_publisher(topic.keep_last(depth))?),
        })
    };
    let state_topic = params.target_state_topic.clone();
    let idle = if params.hold { "hold" } else { "zone" };

    let clock = node.get_clock();
    let log = node.logger().name().to_string();
    let worker = node.create_worker(PointToCvTarget {
        node: Arc::clone(node),
        clock: clock.clone(),
        looker: Looker::new(params, lookup, log, clock),
        inbox: Vec::new(),
        target: node.create_publisher(output_topic.sensor_data_qos())?,
        fallbacks,
        no_target: header("cv_target_none_topic", 10)?,
        tick: header("tick_topic", 10)?,
        state_ack: header("state_ack_topic", 100)?,
    });
    // rclrs runs what one wake finds ready in no fixed order, and rclcpp its timers first.
    // Messages therefore wait for the listener, which runs last.
    let inbox = worker.listen(PointToCvTarget::handle_inbox);
    let states = worker.create_subscription(
        state_topic.keep_last(10),
        |node: &mut PointToCvTarget, message: TargetState| {
            node.inbox.push(Input::State(message));
        },
    )?;
    let ref_sys = worker.create_subscription(
        topic("ref_sys_topic", "/dji_serial_bridge/ref_sys")?.sensor_data_qos(),
        |node: &mut PointToCvTarget, message: RefSysStatus| {
            node.inbox.push(Input::RefSys(message));
        },
    )?;
    let tracks = if node::param(node, "lidar_looks", false)? {
        Some(worker.create_subscription(
            topic("lidar_tracks_topic", "/lidar/tracks")?.keep_last(10),
            |node: &mut PointToCvTarget, message: LidarTrackArray| {
                node.inbox.push(Input::Tracks(message));
            },
        )?)
    } else {
        None
    };
    let timers = epoch_zero::start_timers(node, &worker, move |worker| {
        let watchdog = worker
            .create_timer_repeating(WATCHDOG_PERIOD.node_time(), |node: &mut PointToCvTarget| {
                node.run(Looker::check_timeout)
            })?;
        let publish = worker
            .create_timer_repeating(publish_period.node_time(), |node: &mut PointToCvTarget| {
                node.run(Looker::on_publish_tick)
            })?;
        Ok(vec![watchdog, publish])
    })?;
    log_info!(
        &**node,
        "point_to_cv_target ready: idle={idle}, assignment link timeout {LINK_TIMEOUT_S:.3}s"
    );
    Ok(Running {
        _states: states,
        _ref_sys: ref_sys,
        _tracks: tracks,
        _inbox: inbox,
        _timers: timers,
    })
}

fn main() -> Result {
    let executor = Context::default_from_env()?.create_basic_executor();
    let node = node::create(&executor, "point_to_cv_target")?;
    let _running = start(&node)?;
    node::spin(executor)
}

#[cfg(test)]
mod tests;

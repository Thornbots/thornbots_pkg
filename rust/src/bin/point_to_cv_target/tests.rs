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
use std::collections::BTreeSet;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use super::*;
use ros_env::geometry_msgs::msg::TransformStamped;
use ros_env::rcl_interfaces::srv::{
    ListParameters, ListParameters_Request, ListParameters_Response,
};
use ros_test::Ros;
use thornbots_ros::tf::TfTree;

#[path = "../../ros_test.rs"]
mod ros_test;

const MS: i64 = 1_000_000;
const S: i64 = 1_000 * MS;
const SENTINEL: f32 = 123.0;

fn params() -> Params {
    Params {
        target_state_topic: "/cv/target_state".into(),
        odom_frame: "odom".into(),
        navigation_frame: "nav_odom".into(),
        muzzle_frame: "muzzle".into(),
        hold: false,
        idle_zone: None,
        red_start: [-2.7, 0.6],
        blue_start: [4.1, -1.2],
        explicit_team: None,
        idle_height_m: 0.15,
        idle_rate_rad_s: 0.5,
        idle_switch_rad: PI / 6.0,
        allow_latest_tf: true,
        tf_lookup_lag_s: 0.0,
        nav_tf_lookup_lag_s: 0.0,
    }
}

fn header_at(ns: i64, frame_id: &str) -> Header {
    Header {
        stamp: node::stamp(ns),
        frame_id: frame_id.into(),
    }
}

fn transform(ns: i64, parent: &str, child: &str, x: f64, y: f64) -> TransformStamped {
    let mut out = TransformStamped {
        header: header_at(ns, parent),
        child_frame_id: child.into(),
        ..TransformStamped::default()
    };
    out.transform.translation.x = x;
    out.transform.translation.y = y;
    out.transform.rotation.w = 1.0;
    out
}

fn map_to_odom(ns: i64, x: f64) -> TransformStamped {
    transform(ns, "map", "odom", x, 0.0)
}

fn state(ns: i64, valid: bool) -> TargetState {
    TargetState {
        header: header_at(ns, "odom"),
        detection_stamp: node::stamp(ns),
        valid,
        ..TargetState::default()
    }
}

fn state_at(ns: i64, x: f64, y: f64, z: f64) -> TargetState {
    let mut out = state(ns, true);
    [out.center.x, out.center.y, out.center.z] = [x, y, z];
    out
}

fn clear(ns: i64) -> TargetState {
    TargetState {
        clear: true,
        ..state(ns, false)
    }
}

fn tracks(ns: i64, x: f64, y: f64, label: u8) -> LidarTrackArray {
    let mut track = LidarTrack {
        header: header_at(ns, "map"),
        id: 7,
        hits: 3,
        label,
        ..LidarTrack::default()
    };
    track.position.x = x;
    track.position.y = y;
    LidarTrackArray {
        header: header_at(ns, "map"),
        tracks: vec![track],
    }
}

fn no_hit() -> RefSysStatus {
    RefSysStatus {
        delta_angle_got_hit_in: SENTINEL,
        ..RefSysStatus::default()
    }
}

struct Probe {
    looker: Looker,
    tree: Arc<Mutex<TfTree>>,
    now: i64,
}

impl Probe {
    fn with(params: Params) -> Self {
        let tree = Arc::new(Mutex::new(TfTree::default()));
        let lookup = Arc::clone(&tree);
        let lookup: Lookup = Box::new(move |target, source, at| {
            let tree = lookup.lock().unwrap();
            let found = tree.lookup(target, source, at);
            found.map(|(t, _)| t).map_err(|e| e.to_string())
        });
        Self {
            looker: Looker::new(params, lookup, "test".into(), Clock::system()),
            tree,
            now: 123 * MS,
        }
    }

    fn zone() -> Self {
        Self::with(params())
    }

    fn hold() -> Self {
        Self::with(Params {
            hold: true,
            ..params()
        })
    }

    fn with_gun(self) -> Self {
        self.fixed(&transform(0, "odom", "muzzle", 0.0, 0.0));
        self
    }

    fn fixed(&self, transform: &TransformStamped) {
        self.tree.lock().unwrap().insert(transform, true);
    }

    fn moving(&self, transform: &TransformStamped) {
        self.tree.lock().unwrap().insert(transform, false);
    }

    fn clear_transforms(&self) {
        *self.tree.lock().unwrap() = TfTree::default();
    }

    fn target(&mut self, message: TargetState) {
        self.looker.on_target_state(message, self.now);
    }

    fn tick(&mut self) {
        self.looker.on_publish_tick(self.now);
    }

    fn tick_at(&mut self, now: i64) {
        self.now = now;
        self.tick();
    }

    fn idle_point(&mut self) -> Vector3 {
        self.looker.idle_point(self.now).unwrap()
    }

    fn idle_point_at(&mut self, now: i64) -> Vector3 {
        self.now = now;
        self.idle_point()
    }

    fn source(&self) -> Source {
        self.looker
            .idle
            .source(seconds(self.now), 0.0, false, false)
    }

    fn active(&self) -> bool {
        self.looker.assigned_at.is_some()
    }

    fn points(&self) -> Vec<&CVTarget> {
        let points = self.looker.out.iter().filter_map(|output| match output {
            Output::Target(target) => Some(target),
            _ => None,
        });
        points.collect()
    }

    fn ticks(&self) -> Vec<&Header> {
        let ticks = self.looker.out.iter().filter_map(|output| match output {
            Output::Tick(header) => Some(header),
            _ => None,
        });
        ticks.collect()
    }

    /// Ticks spent looking at a track, at 10 Hz.
    fn ticks_looking(&mut self, from: f64, to: f64) -> usize {
        (0..)
            .map(|i| from + f64::from(i) * 0.1)
            .take_while(|&t| t < to)
            .filter(|t| {
                let now = (t * 1e9) as i64;
                self.looker
                    .on_lidar_tracks(tracks(now, 0.0, 2.0, LidarTrack::UNCHECKED));
                self.idle_point_at(now)[1] > 0.01
            })
            .count()
    }
}

#[track_caller]
fn near(a: f64, b: f64, tolerance: f64) {
    assert!((a - b).abs() <= tolerance, "{a} is not {b}");
}

fn bearing(p: Vector3) -> f64 {
    p[1].atan2(p[0])
}

#[test]
fn no_target_tick_publishes_an_idle_look_with_hit_turn_permission() {
    let mut probe = Probe::hold().with_gun();
    probe.tick();
    let points = probe.points();
    assert_eq!(points.len(), 1);
    assert!(points[0].turn_to_hit);
    assert!(!points[0].type_c_based_patrol);
    assert_eq!(points[0].header, header_at(123 * MS, "odom"));
    assert_eq!(probe.ticks(), [&points[0].header]);
}

#[test]
fn active_target_tick_sends_no_point_but_still_ticks() {
    let mut probe = Probe::hold();
    probe.target(state(100 * MS, true));
    for i in 0..3 {
        probe.tick_at((123 + i * 25) * MS);
    }
    assert!(probe.points().is_empty());
    let expected = [123, 148, 173].map(|ms| header_at(ms * MS, ""));
    assert_eq!(probe.ticks(), expected.iter().collect::<Vec<_>>());
}

#[test]
fn idle_resumes_at_receipt_based_link_expiry() {
    let mut probe = Probe::hold().with_gun();
    let mut model = state(300 * MS, true);
    model.detection_stamp = node::stamp(100 * MS);
    probe.now = 325 * MS;
    probe.target(model);
    probe.tick();
    assert!(probe.points().is_empty());
    probe.tick_at(924_999_999);
    assert!(probe.points().is_empty());
    probe.tick_at(925 * MS);
    assert_eq!(probe.points().len(), 1);
    assert!(probe.points()[0].turn_to_hit);
    assert!(!probe.active());
    probe.now = 950 * MS;
    probe.target(state(950 * MS, true));
    probe.tick();
    assert_eq!(probe.points().len(), 1);
}

#[test]
fn nonassigned_frames_do_not_hold_off_idle_looks() {
    let mut probe = Probe::hold().with_gun();
    probe.target(state(100 * MS, false));
    probe.tick();
    assert_eq!(probe.points().len(), 1);
}

#[test]
fn last_enemy_is_the_assigned_center_and_ignores_nonassigned_frames() {
    let mut probe = Probe::hold();
    for (x, valid) in [(3.0, true), (9.0, false)] {
        let mut model = state_at(100 * MS, x, -2.0, 0.0);
        model.valid = valid;
        model.panel.x = 3.5;
        model.panel.y = -1.5;
        probe.target(model);
        probe.tick();
        assert_eq!(probe.looker.idle.last_enemy()[..2], [3.0, -2.0]);
    }
}

#[test]
fn idle_looks_follow_the_enemy_just_lost_then_return_to_the_zone() {
    let mut probe = Probe::hold().with_gun();
    assert_eq!(probe.source(), Source::Zone);
    probe.now = 100 * MS;
    probe.target(state_at(100 * MS, 3.0, 0.0, 0.45));
    probe.tick();
    probe.now = 700 * MS;
    assert_eq!(probe.source(), Source::LastEnemy);
    probe.tick();
    assert_eq!(probe.points().len(), 1);
    near(probe.points()[0].z.into(), 0.45, 1e-6);
}

#[test]
fn model_ack_is_sent_after_consumption_with_the_input_stamp() {
    let mut probe = Probe::hold();
    let model = state_at(100 * MS, 1.0, 2.0, 3.0);
    probe.target(model.clone());
    assert!(probe.active());
    assert_eq!(probe.looker.target, [1.0, 2.0, 3.0]);
    assert_eq!(probe.looker.out, [Output::StateAck(model.header)]);
}

#[test]
fn clear_immediately_releases_and_keeps_last_assigned_enemy() {
    let mut probe = Probe::hold().with_gun();
    probe.target(state_at(100 * MS, 4.0, 0.0, 0.0));
    probe.target(clear(120 * MS));
    assert!(!probe.active());
    assert_eq!(probe.looker.idle.last_enemy()[0], 4.0);
    probe.tick();
    assert_eq!(probe.points().len(), 1);
    assert!(probe.points()[0].turn_to_hit);
}

#[test]
fn idle_zone_uses_field_navigation_to_raw_transform_for_both_teams() {
    for blue in [false, true] {
        let mut probe = Probe::zone().with_gun();
        let (x, y) = if blue { (4.1, -1.2) } else { (-2.7, 0.6) };
        probe.fixed(&transform(0, "nav_odom", "odom", x, y));
        probe.looker.on_ref_sys(&RefSysStatus {
            robot_id: if blue { 107 } else { 7 },
            is_on_blue_team: blue,
            ..no_hit()
        });
        probe.idle_point();
        let point = probe.idle_point_at(20 * S);
        near(point[0], if blue { -6.8 } else { 6.8 }, 1e-6);
        near(point[1], if blue { 1.8 } else { -1.8 }, 1e-6);
    }
}

#[test]
fn explicit_team_holds_until_the_referee_assigns_one() {
    for blue in [false, true] {
        let mut probe = Probe::with(Params {
            explicit_team: Some(blue),
            ..params()
        })
        .with_gun();
        probe.fixed(&transform(0, "nav_odom", "odom", 0.0, 0.0));
        let mut look = |referee: Option<RefSysStatus>, at: i64| {
            if let Some(referee) = referee {
                probe.looker.on_ref_sys(&referee);
            }
            probe.idle_point_at(at);
            probe.idle_point_at(at + 20 * S)[0]
        };
        let (enemy, own) = if blue { (-2.7, 4.1) } else { (4.1, -2.7) };
        near(look(None, S), enemy, 1e-6);
        near(look(Some(no_hit()), 30 * S), enemy, 1e-6);
        let assigned = RefSysStatus {
            robot_id: if blue { 7 } else { 107 },
            is_on_blue_team: !blue,
            ..no_hit()
        };
        near(look(Some(assigned), 60 * S), own, 1e-6);
        near(look(Some(no_hit()), 90 * S), own, 1e-6);
    }
}

#[test]
fn explicit_idle_zone_uses_field_coordinates_for_either_team() {
    for blue in [false, true] {
        let mut probe = Probe::with(Params {
            idle_zone: Some([0.0, -4.625, 0.0]),
            ..params()
        })
        .with_gun();
        probe.fixed(&transform(0, "nav_odom", "odom", 4.625, 0.0));
        probe.looker.on_ref_sys(&RefSysStatus {
            is_on_blue_team: blue,
            ..no_hit()
        });
        probe.idle_point();
        let point = probe.idle_point_at(20 * S);
        near(point[0], -4.625, 1e-6);
        near(point[1], -4.625, 1e-6);
    }
}

#[test]
fn hit_turn_permission_follows_idle_versus_target_frames() {
    let mut probe = Probe::zone().with_gun();
    probe.tick();
    assert_eq!(probe.points().len(), 1);
    probe.target(state(100 * MS, true));
    probe.tick();
    assert_eq!(probe.points().len(), 1);
    probe.tick_at(800 * MS);
    assert_eq!(probe.points().len(), 2);
    assert!(probe.points().iter().all(|point| point.turn_to_hit));
}

#[test]
fn no_idle_point_is_sent_until_the_muzzle_pose_is_known() {
    let mut probe = Probe::zone();
    probe.tick();
    probe.looker.on_ref_sys(&RefSysStatus {
        is_on_blue_team: true,
        ..no_hit()
    });
    probe.tick();
    assert!(probe.points().is_empty());
    let tick = header_at(123 * MS, "");
    assert_eq!(probe.ticks(), [&tick, &tick]);

    let mut muzzle = transform(0, "odom", "muzzle", 3.0, 2.0);
    muzzle.transform.rotation.z = 0.5f64.sqrt();
    muzzle.transform.rotation.w = 0.5f64.sqrt();
    probe.fixed(&muzzle);
    probe.tick();
    assert_eq!(probe.points().len(), 1);
    near(probe.points()[0].x.into(), 3.0, 1e-5);
    near(probe.points()[0].y.into(), 5.0, 1e-5);
}

#[test]
fn team_change_without_muzzle_pose_sends_no_point() {
    let mut probe = Probe::zone().with_gun();
    probe.tick();
    assert_eq!(probe.points().len(), 1);
    probe.clear_transforms();
    probe.tick();
    assert_eq!(probe.points().len(), 2);
    assert_eq!(probe.points()[1].x, probe.points()[0].x);
    probe.looker.on_ref_sys(&RefSysStatus {
        is_on_blue_team: true,
        ..no_hit()
    });
    probe.tick();
    assert_eq!(probe.points().len(), 2);
}

#[test]
fn strict_tf_reads_the_stamped_pose_and_counts_misses_only_once_the_tree_is_up() {
    let mut probe = Probe::with(Params {
        allow_latest_tf: false,
        tf_lookup_lag_s: 0.02,
        nav_tf_lookup_lag_s: 0.02,
        ..params()
    });
    probe.tick_at(140 * MS);
    assert_eq!(probe.looker.fallbacks, 0);
    probe.fixed(&transform(0, "nav_odom", "odom", 0.0, 0.0));
    probe.moving(&transform(100 * MS, "odom", "muzzle", 1.0, 0.0));
    probe.moving(&transform(130 * MS, "odom", "muzzle", 4.0, 0.0));
    probe.tick();
    assert_eq!(probe.looker.fallbacks, 0);
    assert_eq!(probe.points().len(), 1);
    probe.tick_at(300 * MS);
    assert!(probe.looker.fallbacks >= 1);
}

#[test]
fn default_tf_stays_on_the_newest_transform_and_counts_nothing() {
    let mut probe = Probe::zone();
    probe.moving(&transform(100 * MS, "odom", "muzzle", 1.0, 0.0));
    probe.tick_at(900 * MS);
    assert_eq!(probe.looker.fallbacks, 0);
    assert_eq!(probe.points().len(), 1);
}

#[test]
fn float_rear_hits_hold_but_sentinel_does_not() {
    use std::f32::consts::PI;
    for angle in [PI, -PI, SENTINEL] {
        let mut probe = Probe::hold();
        probe.looker.on_ref_sys(&RefSysStatus {
            header: header_at(123 * MS, ""),
            delta_angle_got_hit_in: angle,
            ..RefSysStatus::default()
        });
        assert_eq!(probe.source() == Source::Hit, angle != SENTINEL);
        probe.now = 2_123_000_001;
        assert_ne!(probe.source(), Source::Hit);
    }
}

#[test]
fn lidar_looks_turn_to_a_track_at_the_idle_rate() {
    let mut probe = Probe::hold().with_gun();
    probe.fixed(&map_to_odom(0, 1.0));
    let seen = |ns| tracks(ns, 1.0, 2.0, LidarTrack::UNCHECKED);
    probe.looker.on_lidar_tracks(seen(123 * MS));
    near(bearing(probe.idle_point()), 0.0, 1e-6);
    let point = probe.idle_point_at(223 * MS);
    near(bearing(point), 0.05, 1e-6);
    near(point[2], 0.15, 1e-6);
    let mut point = point;
    for i in 0..40 {
        let now = (323 + i * 100) * MS;
        probe.looker.on_lidar_tracks(seen(now));
        point = probe.idle_point_at(now);
    }
    near(point[0], 0.0, 1e-6);
    near(point[1], 2.0, 1e-6);
}

#[test]
fn lidar_looks_drop_checked_and_stale_tracks() {
    let mut probe = Probe::hold().with_gun();
    probe.fixed(&map_to_odom(0, 0.0));
    let mut see = |ns, label, later| {
        probe.looker.on_lidar_tracks(tracks(ns, 0.0, 2.0, label));
        probe.idle_point();
        near(probe.idle_point_at(later)[1], 0.0, 1e-6);
    };
    see(123 * MS, LidarTrack::UNCHECKED, 700 * MS);
    see(700 * MS, LidarTrack::CHECKED_EMPTY, 800 * MS);
}

#[test]
fn lidar_tracks_wait_for_their_capture_time_tf_without_counting_a_fallback() {
    let mut probe = Probe::hold().with_gun();
    for ms in [1, 100] {
        probe.moving(&map_to_odom(ms * MS, 0.0));
    }
    probe
        .looker
        .on_lidar_tracks(tracks(150 * MS, 0.0, 2.0, LidarTrack::UNCHECKED));
    probe.idle_point();
    near(probe.idle_point_at(250 * MS)[1], 0.0, 1e-6);
    assert_eq!(probe.looker.fallbacks, 0);
    probe.moving(&map_to_odom(200 * MS, 0.0));
    probe.idle_point();
    near(bearing(probe.idle_point_at(350 * MS)), 0.05, 1e-6);
    assert_eq!(probe.looker.fallbacks, 0);
}

#[test]
fn a_lidar_look_ends_without_camera_frames_and_hits_do_not_restart_it() {
    let mut probe = Probe::hold().with_gun();
    probe.fixed(&map_to_odom(0, 0.0));
    assert!(probe.ticks_looking(1.0, 9.0) > 75);
    // Limit: pi / 0.5 + 2 = 8.3 s, then 10 s off.
    assert_eq!(probe.ticks_looking(9.5, 19.0), 0);
    assert!(probe.ticks_looking(19.5, 21.0) > 11);
    probe.looker.on_ref_sys(&RefSysStatus {
        header: header_at(21 * S, ""),
        ..RefSysStatus::default()
    });
    assert_eq!(probe.ticks_looking(21.0, 22.95), 0);
    assert!(probe.ticks_looking(23.1, 29.5) > 60);
    assert_eq!(probe.ticks_looking(30.5, 39.0), 0);
}

#[test]
fn a_new_target_makes_skipped_tracks_worth_a_look_again() {
    let mut probe = Probe::hold().with_gun();
    probe.fixed(&map_to_odom(0, 0.0));
    probe.ticks_looking(1.0, 9.6);
    assert_eq!(probe.ticks_looking(9.6, 10.0), 0);
    probe.now = 10 * S;
    probe.target(state(10 * S, true));
    probe.tick();
    probe.now = 10_100 * MS;
    probe.target(clear(10_100 * MS));
    assert_eq!(probe.ticks_looking(10.2, 13.0), 0);
    assert!(probe.ticks_looking(13.2, 16.0) > 24);
}

#[test]
fn a_missing_gun_pose_does_not_use_up_a_look() {
    let mut probe = Probe::hold().with_gun();
    probe.fixed(&map_to_odom(0, 0.0));
    assert!(probe.ticks_looking(1.0, 3.0) > 17);
    probe.tick();
    probe.clear_transforms();
    probe.ticks_looking(3.0, 9.0);
    let mut probe = probe.with_gun();
    probe.fixed(&map_to_odom(0, 0.0));
    assert!(probe.ticks_looking(9.0, 14.5) > 50);
}

const STARTS: [&str; 4] = [
    "red_start_x:=-2.7",
    "red_start_y:=0.6",
    "blue_start_x:=4.1",
    "blue_start_y:=-1.2",
];

fn ros(namespace: &'static str, parameters: &[&str]) -> Ros {
    let parameters: Vec<&str> = STARTS.iter().chain(parameters).copied().collect();
    Ros::new("point_to_cv_target", namespace, &parameters)
}

fn subscriptions(ros: &mut Ros) -> TopicNamesAndTypes {
    let node = Arc::clone(&ros.node);
    let topics = || {
        node.get_subscription_names_and_types_by_node(&node.name(), &node.namespace())
            .unwrap()
    };
    assert!(ros.spin_until(|| topics().contains_key("/dji_serial_bridge/ref_sys")));
    topics()
}

#[test]
fn subscribes_to_target_state_and_referee() {
    let mut ros = ros("subscribes", &[]);
    let _running = start(&ros.node).unwrap();
    let types: BTreeSet<String> = subscriptions(&mut ros)
        .into_values()
        .flatten()
        .filter(|t| t != "tf2_msgs/msg/TFMessage" && t != "rcl_interfaces/msg/ParameterEvent")
        .collect();
    let expected = [
        "dji_serial_bridge/msg/RefSysStatus",
        "dji_serial_bridge/msg/TargetState",
    ];
    assert_eq!(types, expected.map(String::from).into());
}

#[test]
fn only_lidar_looks_subscribes_to_tracks() {
    for (namespace, parameters, expected) in [
        ("looks_off", &[][..], false),
        ("looks_on", &["lidar_looks:=true"][..], true),
    ] {
        let mut ros = ros(namespace, parameters);
        let _running = start(&ros.node).unwrap();
        assert_eq!(
            subscriptions(&mut ros).contains_key("/lidar/tracks"),
            expected
        );
    }
}

#[test]
fn removed_planner_parameters_are_not_declared() {
    let mut ros = ros("parameters", &[]);
    let _running = start(&ros.node).unwrap();
    let client = ros
        .peer
        .create_client::<ListParameters>(&*ros.topic("point_to_cv_target/list_parameters"))
        .unwrap();
    assert!(ros.spin_until(|| client.service_is_ready().unwrap()));
    let mut response: Promise<ListParameters_Response> =
        client.call(ListParameters_Request::default()).unwrap();
    let mut names = Vec::new();
    assert!(ros.spin_until(|| {
        if let Ok(Some(response)) = response.try_recv() {
            names = response.result.names;
        }
        !names.is_empty()
    }));
    assert!(names.iter().any(|name| name == "idle_rate_rad_s"));
    for removed in [
        "lead_enabled",
        "firmware_latency_s",
        "min_fire_delay_s",
        "gimbal_lag_s",
        "v_muzzle",
        "tof_iterations",
        "spin_enter_rad_s",
        "spin_exit_rad_s",
        "chase_settle_s",
        "chase_margin_s",
        "panel_switch_margin_rad",
        "fire_lock_s",
        "fire_lock_grace_s",
        "fire_stationary_speed_mps",
        "fire_max_state_age_s",
        "fire_confidence_threshold",
        "type_c_based_patrol",
        "robot_pose_topic",
        "root_frame",
        "target_timeout_s",
    ] {
        assert!(!names.iter().any(|name| name == removed), "{removed}");
    }
}

#[test]
fn rejects_invalid_parameters() {
    for (parameter, reason) in [
        ("idle_zone:=[0.0]", "idle_zone must be"),
        ("idle_zone:=[0.0, 1.0, 2.0]", "idle_zone must be"),
        ("idle_zone:=[0.0, .nan]", "idle_zone must be"),
        ("explicit_team:=green", "explicit_team must be"),
        ("deterministic_epoch_zero:=true", "requires use_sim_time"),
    ] {
        let ros = ros("invalid", &[parameter]);
        let error = start(&ros.node).err().unwrap().to_string();
        assert!(error.contains(reason), "{parameter}: {error}");
    }
}

/// Counts headers; keep the subscription.
fn count(ros: &Ros, topic: &str, transient: bool) -> (Arc<AtomicUsize>, Subscription<Header>) {
    let counter = Arc::new(AtomicUsize::new(0));
    let counted = Arc::clone(&counter);
    let options = if transient {
        topic.keep_last(1).reliable().transient_local()
    } else {
        topic.keep_last(10)
    };
    let subscription = ros
        .peer
        .create_subscription(options, move |header: Header| {
            if transient {
                assert_eq!(header, Header::default());
            }
            counted.fetch_add(1, Ordering::SeqCst);
        })
        .unwrap();
    (counter, subscription)
}

#[test]
fn epoch_zero_starts_timers_only_after_clock_and_acknowledges() {
    let mut ros = ros(
        "look_epoch",
        &[
            "use_sim_time:=true",
            "deterministic_epoch_zero:=true",
            "tick_topic:=/look_epoch/tick",
            "idle_direction:=hold",
        ],
    );
    let _running = start(&ros.node).unwrap();
    let clock = ros.clock();
    let (ready, _ready) = count(
        &ros,
        &ros.topic("point_to_cv_target/epoch_zero_ready"),
        true,
    );
    let (ticks, _ticks) = count(&ros, &ros.topic("tick"), false);
    assert!(ros.spin_until(|| {
        clock(0);
        ready.load(Ordering::SeqCst) > 0
    }));
    assert_eq!(ready.load(Ordering::SeqCst), 1);
    assert_eq!(ticks.load(Ordering::SeqCst), 0);
    assert!(ros.spin_until(|| {
        clock(25 * MS);
        ticks.load(Ordering::SeqCst) > 0
    }));
    ros.spin(Duration::from_millis(50));
    assert_eq!(ticks.load(Ordering::SeqCst), 1);
}

#[test]
fn epoch_zero_rejects_an_advanced_clock() {
    let mut ros = ros(
        "look_late",
        &[
            "use_sim_time:=true",
            "deterministic_epoch_zero:=true",
            "idle_direction:=hold",
        ],
    );
    let _running = start(&ros.node).unwrap();
    let clock = ros.clock();
    let (ready, _ready) = count(
        &ros,
        &ros.topic("point_to_cv_target/epoch_zero_ready"),
        true,
    );
    for _ in 0..100 {
        clock(MS);
        ros.spin(Duration::from_millis(10));
    }
    assert_eq!(ros.node.get_clock().now().nsec, MS);
    assert_eq!(ready.load(Ordering::SeqCst), 0);
}

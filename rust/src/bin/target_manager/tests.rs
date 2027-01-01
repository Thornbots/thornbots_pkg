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
use std::sync::{Arc, Mutex};
use std::time::Duration;

use super::*;
use ros_test::Ros;

#[path = "../../ros_test.rs"]
mod ros_test;

const MS: i64 = 1_000_000;
const START: i64 = 1_100 * MS;

fn header_at(ns: i64) -> Header {
    Header {
        stamp: node::stamp(ns),
        frame_id: "odom".into(),
    }
}

fn model_at(state: i64, detection: i64) -> TargetState {
    TargetState {
        header: header_at(state),
        detection_stamp: node::stamp(detection),
        input_stamp: node::stamp(detection),
        robot_track_id: 7,
        confidence: 0.8,
        valid: true,
        radius: [0.2, 0.3],
        update_count: 1,
        ..TargetState::default()
    }
}

fn model() -> TargetState {
    model_at(START, 1_050 * MS)
}

struct Probe {
    gate: Gate,
    now: i64,
}

impl Probe {
    fn with(odom_frame: &str, await_consumer: bool) -> Self {
        let manager = TargetManager::new(ManagerParams {
            tau_s: 0.60,
            assign_confidence: 0.60f32.into(),
            clear_confidence: 0.40f32.into(),
            drift_m: 0.020,
            horizon_s: 0.200,
            refresh_s: 0.200,
        })
        .unwrap();
        Self {
            gate: Gate::new(manager, odom_frame.into(), await_consumer),
            now: START,
        }
    }

    fn new() -> Self {
        Self::with("odom", false)
    }

    fn holding() -> Self {
        let mut probe = Self::new();
        probe.consume(&model());
        probe
    }

    fn consume(&mut self, message: &TargetState) {
        self.gate.consume(message.clone(), self.now);
    }

    fn consume_at(&mut self, now: i64, message: &TargetState) {
        self.now = now;
        self.consume(message);
    }

    fn tick_at(&mut self, now: i64) {
        self.now = now;
        self.gate.tick(now);
    }

    fn sent(&self) -> Vec<&TargetState> {
        let states = self.gate.out.iter().filter_map(|output| match output {
            Output::State(state) => Some(state),
            _ => None,
        });
        states.collect()
    }

    fn last(&self) -> &TargetState {
        self.sent().last().unwrap()
    }

    fn headers(&self, pick: fn(&Output) -> Option<&Header>) -> Vec<Header> {
        self.gate.out.iter().filter_map(pick).cloned().collect()
    }

    fn acks(&self) -> Vec<Header> {
        self.headers(|output| match output {
            Output::InputAck(header) => Some(header),
            _ => None,
        })
    }

    fn skipped(&self) -> Vec<Header> {
        self.headers(|output| match output {
            Output::Skipped(header) => Some(header),
            _ => None,
        })
    }

    fn ticks(&self) -> Vec<i64> {
        self.headers(|output| match output {
            Output::TickAck(header) => Some(header),
            _ => None,
        })
        .iter()
        .map(|header| node::nanoseconds(&header.stamp))
        .collect()
    }
}

#[test]
fn forward_preserves_both_stamps_covariance_and_first_update() {
    let mut probe = Probe::new();
    let mut m = model();
    m.variance[0] = 12.0;
    probe.consume(&m);
    assert_eq!(probe.sent(), [&m]);
    assert_eq!(probe.acks(), [header_at(1_050 * MS)]);
}

#[test]
fn every_suppressed_estimate_is_acknowledged_without_restamping() {
    let mut probe = Probe::holding();
    let mut expected = Vec::new();
    for i in 1..=5 {
        let mut m = model();
        m.input_stamp = node::stamp((1_050 + 10 * i) * MS);
        probe.consume_at(START + 10 * i * MS, &m);
        expected.push(header_at((1_050 + 10 * i) * MS));
    }
    assert_eq!(probe.sent().len(), 1);
    assert_eq!(probe.skipped(), expected);
    assert_eq!(probe.acks().len(), 6);
    assert_eq!(probe.acks()[1..], expected);
}

#[test]
fn each_suppressed_input_is_skipped_at_its_capture_stamp() {
    let mut probe = Probe::holding();
    let mut m = model();
    let mut expected = Vec::new();
    for i in 1..=3 {
        m.input_stamp = node::stamp((1_050 + 10 * i) * MS);
        probe.consume(&m);
        expected.push(header_at((1_050 + 10 * i) * MS));
    }
    m.selected_track = false;
    probe.consume(&m);
    assert_eq!(probe.sent().len(), 2);
    assert!(probe.last().clear);
    probe.tick_at(START);
    probe.consume(&m);
    expected.push(header_at(1_080 * MS));
    m.input_stamp = Stamp::default();
    probe.consume(&m);
    expected.push(header_at(1_050 * MS));
    assert_eq!(probe.skipped(), expected);
}

#[test]
fn input_ack_covers_every_input_including_empty_frame_held_model_refresh() {
    let mut probe = Probe::holding();
    let mut expected = vec![header_at(1_050 * MS)];

    let mut measured = model_at(1_150 * MS, 1_140 * MS);
    measured.confidence = 0.95;
    measured.variance[0] = 12.0;
    probe.consume_at(1_150 * MS, &measured);
    expected.push(header_at(1_140 * MS));
    assert_eq!(probe.sent().len(), 1);

    let mut empty = measured.clone();
    empty.input_stamp = node::stamp(1_300 * MS);
    probe.consume_at(1_305 * MS, &empty);
    expected.push(header_at(1_300 * MS));
    assert_eq!(probe.sent().len(), 2);
    assert_eq!(probe.last().header, measured.header);
    assert_eq!(probe.last().detection_stamp, measured.detection_stamp);
    assert_eq!(probe.last().variance, measured.variance);

    let mut update = model_at(1_310 * MS, 1_305 * MS);
    update.center.x += 0.2;
    probe.consume_at(1_310 * MS, &update);
    expected.push(header_at(1_305 * MS));
    assert_eq!(probe.sent().len(), 3);

    let mut clear = model();
    clear.selected_track = false;
    for (now, input) in [(1_320, 1_320), (1_320, 1_330)] {
        clear.input_stamp = node::stamp(input * MS);
        probe.consume_at(now * MS, &clear);
        expected.push(header_at(input * MS));
        assert_eq!(probe.sent().len(), 4);
        assert!(probe.last().clear);
        probe.tick_at(now * MS);
    }
    assert_eq!(probe.acks(), expected);
}

#[test]
fn held_refresh_ack_waits_for_consumer_despite_old_model_stamp() {
    let mut probe = Probe::with("odom", true);
    probe.consume(&model());
    assert!(probe.acks().is_empty());
    probe.gate.consumer_ack();
    assert_eq!(probe.acks().len(), 1);

    let mut measured = model_at(1_150 * MS, 1_140 * MS);
    measured.confidence = 0.95;
    probe.consume_at(1_150 * MS, &measured);
    assert_eq!(probe.acks().len(), 2);

    let mut empty = measured.clone();
    empty.input_stamp = node::stamp(1_300 * MS);
    probe.consume_at(1_305 * MS, &empty);
    assert_eq!(probe.sent().len(), 2);
    assert_eq!(probe.acks().len(), 2);
    assert_eq!(probe.last().header, measured.header);
    probe.gate.consumer_ack();
    assert_eq!(probe.acks().len(), 3);
    assert_eq!(probe.acks()[2].stamp, empty.input_stamp);
    assert_ne!(probe.acks()[2].stamp, probe.last().header.stamp);
}

#[test]
fn refresh_forwards_new_evidence_at_its_carried_true_time() {
    let mut probe = Probe::holding();
    let mut next = model_at(1_300 * MS, 1_290 * MS);
    next.variance[2] = 45.0;
    probe.consume_at(1_308 * MS, &next);
    assert_eq!(probe.sent().len(), 2);
    assert_eq!(probe.last(), &next);
}

#[test]
fn stamp_equal_to_the_decision_time_keeps_the_target() {
    // 1.128 s is one ulp apart as sec + nanosec * 1e-9 and as nanoseconds / 1e9.
    let mut probe = Probe::holding();
    let mut next = model_at(1_128 * MS, 1_050 * MS);
    next.center.x += 0.2;
    probe.consume_at(1_128 * MS, &next);
    assert_eq!(probe.sent().len(), 2);
    assert!(!probe.last().clear);
    assert_eq!(probe.last().header, next.header);
}

#[test]
fn timer_clear_is_fresh_zero_model_with_released_identity() {
    let mut probe = Probe::holding();
    probe.tick_at(1_520 * MS);
    assert_eq!(probe.sent().len(), 2);
    let expected = TargetState {
        header: header_at(1_520 * MS),
        robot_track_id: 7,
        clear: true,
        selected_track: false,
        ..TargetState::default()
    };
    assert_eq!(probe.last(), &expected);
    assert!(!expected.valid && expected.confidence == 0.0 && expected.center.x == 0.0);
    probe.tick_at(1_520 * MS);
    assert_eq!(probe.sent().len(), 2);
}

#[test]
fn decisions_follow_the_tick_grid_not_callback_timing() {
    // A's timer keeps up; B's callback runs late, after a later input.
    let (mut a, mut b) = (Probe::holding(), Probe::holding());
    for t in (1_105..=1_600).step_by(5) {
        a.tick_at(t * MS);
    }
    let next = model_at(1_600 * MS, 1_590 * MS);
    a.consume_at(1_600 * MS, &next);
    b.consume_at(1_600 * MS, &next);
    b.tick_at(1_600 * MS);
    assert!(a.sent().len() >= 2);
    assert_eq!(a.sent(), b.sent());
    assert!(a.sent()[1].clear);
    let cleared = node::nanoseconds(&a.sent()[1].header.stamp);
    assert_eq!(cleared % TICK_PERIOD, 0);
    assert!(cleared < 1_600 * MS);
}

#[test]
fn refresh_due_at_an_input_forwards_the_previous_model_whichever_runs_first() {
    // A's timer runs first; B's input arrives while its clock still reads 1.300 s.
    let second = model_at(1_200 * MS, 1_190 * MS);
    let third = model_at(1_305 * MS, 1_295 * MS);
    let (mut a, mut b) = (Probe::holding(), Probe::holding());
    for t in (1_105..=1_305).step_by(5) {
        a.tick_at(t * MS);
        if t == 1_200 {
            a.consume(&second);
        }
    }
    a.consume(&third);
    b.consume_at(1_200 * MS, &second);
    b.consume_at(1_300 * MS, &third);
    assert_eq!(a.sent().len(), 2);
    assert_eq!(a.sent()[1].header, second.header);
    assert_eq!(a.sent(), b.sent());
}

#[test]
fn float_message_confidence_honors_both_equality_boundaries() {
    let mut probe = Probe::new();
    let mut m = model();
    m.confidence = 0.60;
    probe.consume(&m);
    assert_eq!(probe.sent().len(), 1);
    assert!(probe.last().valid);
    m.confidence = 0.40;
    probe.consume(&m);
    assert_eq!(probe.sent().len(), 2);
    assert!(probe.last().clear);
}

#[test]
fn explicit_retirement_and_weak_reset_clear_immediately() {
    for retired in [true, false] {
        let mut probe = Probe::holding();
        let status = TargetState {
            selected_track: !retired,
            reset: !retired,
            confidence: 0.5,
            ..model()
        };
        probe.consume(&status);
        assert_eq!(probe.sent().len(), 2);
        assert!(probe.last().clear);
    }
}

#[test]
fn wrong_frame_fails_closed_and_clear_acknowledges_input() {
    let mut probe = Probe::holding();
    let mut bad = model();
    bad.header.frame_id = "map".into();
    probe.consume(&bad);
    assert!(probe.last().clear);
    let ack = probe.acks().pop().unwrap();
    assert_eq!(ack.stamp, bad.input_stamp);
    assert_eq!(ack.frame_id, "map");
}

#[test]
fn configured_aim_frame_assigns_and_clears_in_that_frame() {
    let mut probe = Probe::with("test_odom", false);
    let mut m = model();
    m.header.frame_id = "test_odom".into();
    probe.consume(&m);
    assert_eq!(probe.sent().len(), 1);
    assert!(probe.last().valid);
    probe.tick_at(1_520 * MS);
    assert_eq!(probe.sent().len(), 2);
    assert!(probe.last().clear);
    assert_eq!(probe.last().header.frame_id, "test_odom");
}

#[test]
fn confident_same_identity_reset_releases_planner_before_reassigning() {
    let mut probe = Probe::holding();
    let reset = TargetState {
        reset: true,
        ..model()
    };
    probe.consume(&reset);
    assert_eq!(probe.sent().len(), 3);
    assert!(probe.sent()[1].clear);
    assert!(probe.last().valid && !probe.last().clear);
    probe.tick_at(START);
    assert_eq!(probe.sent().len(), 3);
}

#[test]
fn input_ack_waits_for_every_emitted_state_to_be_consumed() {
    let mut probe = Probe::with("odom", true);
    probe.consume(&model());
    let reset = TargetState {
        reset: true,
        ..model()
    };
    probe.consume(&reset);
    assert_eq!(probe.sent().len(), 3);
    assert!(probe.acks().is_empty());
    for acked in [1, 1, 2] {
        probe.gate.consumer_ack();
        assert_eq!(probe.acks().len(), acked);
    }
}

#[test]
fn tick_ack_stamps_each_grid_tick_once_its_sends_are_consumed() {
    let mut probe = Probe::with("odom", true);
    probe.consume(&model());
    assert_eq!(probe.sent().len(), 1);
    assert_eq!(probe.ticks(), [START]);
    probe.tick_at(1_110 * MS);
    assert_eq!(probe.ticks().len(), 1);
    probe.gate.consumer_ack();
    assert_eq!(probe.ticks(), [START, 1_105 * MS, 1_110 * MS]);
}

fn header_publishers(ros: &mut Ros) -> Vec<String> {
    let node = Arc::clone(&ros.node);
    let topics = || {
        node.get_publisher_names_and_types_by_node(&node.name(), &node.namespace())
            .unwrap()
    };
    assert!(ros.spin_until(|| topics().contains_key("/cv/target_state")));
    let headers = topics()
        .into_iter()
        .filter(|(_, types)| types.iter().any(|t| t == "std_msgs/msg/Header"));
    headers.map(|(topic, _)| topic).collect()
}

#[test]
fn acks_are_off_by_default() {
    let mut ros = Ros::new("target_manager", "acks_off", &["use_sim_time:=true"]);
    let _running = start(&ros.node).unwrap();
    assert!(header_publishers(&mut ros).is_empty());
}

#[test]
fn epoch_zero_requires_simulated_clock() {
    let ros = Ros::new(
        "target_manager",
        "epoch_wall",
        &["deterministic_epoch_zero:=true"],
    );
    assert!(start(&ros.node).is_err());
}

fn collect(
    ros: &Ros,
    topic: &str,
    transient: bool,
) -> (Arc<Mutex<Vec<Header>>>, Subscription<Header>) {
    let got = Arc::new(Mutex::new(Vec::new()));
    let sink = Arc::clone(&got);
    let options = if transient {
        topic.keep_last(1).reliable().transient_local()
    } else {
        topic.keep_last(100)
    };
    let subscription = ros
        .peer
        .create_subscription(options, move |header: Header| {
            sink.lock().unwrap().push(header)
        })
        .unwrap();
    (got, subscription)
}

#[test]
fn ticks_start_at_epoch_zero_and_follow_the_simulated_clock_through_jumps() {
    let mut ros = Ros::new(
        "target_manager",
        "epoch_sim",
        &[
            "use_sim_time:=true",
            "deterministic_epoch_zero:=true",
            "tick_ack_topic:=/epoch_sim/tick_ack",
        ],
    );
    let _running = start(&ros.node).unwrap();
    let clock = ros.clock();
    let (ready, _ready) = collect(&ros, &ros.topic("target_manager/epoch_zero_ready"), true);
    let (ticks, _ticks) = collect(&ros, &ros.topic("tick_ack"), false);
    assert!(ros.spin_until(|| {
        clock(0);
        !ready.lock().unwrap().is_empty()
    }));
    assert_eq!(*ready.lock().unwrap(), [Header::default()]);
    assert!(ticks.lock().unwrap().is_empty());

    // The clock reads the first of each pair; the second are the ticks it makes due, in ms.
    let steps: [(i64, &[i64]); 7] = [
        (5, &[5]),
        (10, &[10]),
        (12, &[]),
        (30, &[15, 20, 25, 30]),
        (10_000, &[10_000]),
        (50, &[]),
        (55, &[55]),
    ];
    for (now, due) in steps {
        ticks.lock().unwrap().clear();
        clock(now * MS);
        if due.is_empty() {
            ros.spin(Duration::from_millis(50));
        } else {
            assert!(ros.spin_until(|| ticks.lock().unwrap().len() >= due.len()));
        }
        let got: Vec<i64> = ticks
            .lock()
            .unwrap()
            .iter()
            .map(|header| node::nanoseconds(&header.stamp) / MS)
            .collect();
        assert_eq!(got, due, "at {now} ms");
    }
}

#[test]
fn a_missed_epoch_zero_never_starts_the_timer() {
    let mut ros = Ros::new(
        "target_manager",
        "epoch_late",
        &[
            "use_sim_time:=true",
            "deterministic_epoch_zero:=true",
            "tick_ack_topic:=/epoch_late/tick_ack",
        ],
    );
    let _running = start(&ros.node).unwrap();
    let clock = ros.clock();
    let (ready, _ready) = collect(&ros, &ros.topic("target_manager/epoch_zero_ready"), true);
    let (ticks, _ticks) = collect(&ros, &ros.topic("tick_ack"), false);
    for i in 1..=50 {
        clock(i * 5 * MS);
        ros.spin(Duration::from_millis(5));
    }
    assert_eq!(ros.node.get_clock().now().nsec, 250 * MS);
    assert!(ready.lock().unwrap().is_empty());
    assert!(ticks.lock().unwrap().is_empty());
}

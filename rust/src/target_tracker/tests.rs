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

use std::f64::consts::PI;

use crate::target_manager::{ManagedModel, ManagerParams, TargetEvent, TargetManager};
use ros_env::geometry_msgs::msg::TransformStamped;
use thornbots_ros::tf::TfTree;

use super::*;
use crate::cpp_random::{Mt19937, Normal};

const MS: i64 = 1_000_000;
const START: i64 = 10_000 * MS;

/// The node's surroundings, with a clock the test sets.
struct Bench {
    now: i64,
    tree: TfTree,
    use_measured_normal: bool,
    states: Vec<TargetState>,
    measurements: Vec<Header>,
    no_state: Vec<Header>,
}

impl Io for Bench {
    fn now(&self) -> i64 {
        self.now
    }

    fn lookup(&self, target: &str, source: &str, at: At) -> Result<(Transform, i64), TfError> {
        self.tree.lookup(target, source, at)
    }

    fn use_measured_normal(&self) -> bool {
        self.use_measured_normal
    }

    fn state(&mut self, message: TargetState) {
        self.states.push(message);
    }

    fn measurement(&mut self, header: Header) {
        self.measurements.push(header);
    }

    fn no_state(&mut self, header: Header) {
        self.no_state.push(header);
    }

    fn info(&self, _: &str) {}
    fn dropped(&self, _: &str) {}
    fn reseeded(&self, _: &str) {}
}

struct Rig {
    tracker: TargetTracker,
    io: Bench,
}

impl Rig {
    fn new(change: impl FnOnce(&mut Params)) -> Self {
        let mut params = Params {
            pose_latency_s: 0.0,
            ..Params::default()
        };
        change(&mut params);
        Self {
            tracker: TargetTracker::new(params).unwrap(),
            io: Bench {
                now: START,
                tree: TfTree::default(),
                use_measured_normal: true,
                states: Vec::new(),
                measurements: Vec::new(),
                no_state: Vec::new(),
            },
        }
    }

    fn push(&mut self, panels: &PanelDetectionArray) {
        self.tracker.on_panels(panels.clone(), &mut self.io);
    }

    /// Sends input that must be answered at once.
    fn send(&mut self, panels: &PanelDetectionArray) -> TargetState {
        let count = self.io.states.len();
        self.push(panels);
        assert_eq!(self.io.states.len(), count + 1);
        self.last()
    }

    fn last(&self) -> TargetState {
        self.io.states.last().unwrap().clone()
    }

    fn send_without_transform(&mut self, capture_ns: i64) {
        self.io.now = capture_ns;
        let mut p = capture(capture_ns, 1.0);
        p.header.frame_id = "missing_camera".into();
        self.push(&p);
        self.io.now = capture_ns + 260 * MS;
        self.tracker.drain(&mut self.io);
    }
}

fn capture(ns: i64, confidence: f32) -> PanelDetectionArray {
    let mut panels = empty(ns);
    let mut d = PanelDetection::default();
    d.center.x = 3.0;
    d.center.z = 0.2;
    d.robot_track_id = 7;
    d.confidence = confidence;
    panels.detections.push(d);
    panels
}

fn empty(ns: i64) -> PanelDetectionArray {
    let mut panels = PanelDetectionArray::default();
    panels.header.frame_id = "odom".into();
    panels.header.stamp = node::stamp(ns);
    panels
}

#[track_caller]
fn near(a: f64, b: f64, tolerance: f64) {
    assert!((a - b).abs() <= tolerance, "{a} is not {b}");
}

fn confidence(state: &TargetState) -> f64 {
    f64::from(state.confidence)
}

/// The same model at the same time, whatever input it answers.
fn assert_same_model(a: &TargetState, b: &TargetState) {
    assert_eq!(a.header, b.header);
    assert_eq!(a.detection_stamp, b.detection_stamp);
    assert_eq!(a.update_count, b.update_count);
}

#[test]
fn first_capture_assigns_without_convergence_and_keeps_true_stamps() {
    let mut rig = Rig::new(|_| {});
    let p = capture(START, 0.8);
    let out = rig.send(&p);
    assert!(out.reset && out.selected_track && out.valid);
    assert_eq!(out.update_count, 1);
    assert_eq!(out.detection_stamp, p.header.stamp);
    assert_eq!(rig.io.measurements, [p.header]);
}

/// A robot spinning at 1 Hz 3 m ahead, seen at 30 Hz for 3 s: the panel facing the camera most,
/// with its true normal. Returns the tracker's last yaw.
fn spin_track(rig: &mut Rig, track_id: u32, start_ns: i64) -> f64 {
    for k in 0..90 {
        let ns = start_ns + k * 33_333_333;
        let spin = 2.0 * PI * k as f64 / 30.0;
        let (mut best, mut yaw) = (-1.0, 0.0);
        for i in 0..4 {
            let y = spin + f64::from(i) * PI / 2.0;
            let (px, py) = (3.0 + 0.25 * y.cos(), 0.25 * y.sin());
            let facing = (y - (-py).atan2(-px)).cos();
            if facing > best {
                (best, yaw) = (facing, y);
            }
        }
        let mut p = capture(ns, 0.9);
        let d = &mut p.detections[0];
        d.robot_track_id = track_id;
        d.center.x = (3.0 + 0.25 * yaw.cos()) as f32;
        d.center.y = (0.25 * yaw.sin()) as f32;
        d.normal.x = yaw.cos();
        d.normal.y = yaw.sin();
        d.has_normal = true;
        d.normal_yaw_std = 0.05;
        rig.io.now = ns;
        rig.send(&p);
    }
    f64::from(rig.last().yaw)
}

#[test]
fn measured_normal_switch_changes_the_track_while_running() {
    let mut rig = Rig::new(|_| {});
    let on = spin_track(&mut rig, 7, 11_000 * MS);
    rig.io.use_measured_normal = false;
    let off = spin_track(&mut rig, 8, 15_000 * MS);
    rig.io.use_measured_normal = true;
    let again = spin_track(&mut rig, 9, 19_000 * MS);
    let apart = |a: f64, b: f64| {
        let d = a - b;
        (d - 2.0 * PI * (d / (2.0 * PI)).round()).abs()
    };
    assert!(apart(on, off) > 1e-3);
    assert!(apart(again, on) <= 1e-5);
}

#[test]
fn accepted_panel_maximum_decays_from_capture_and_outlier_cannot_refresh() {
    let mut rig = Rig::new(|_| {});
    rig.io.now = START + 100 * MS;
    let mut p = capture(START, 0.7);
    p.detections.push(p.detections[0].clone());
    p.detections[1].confidence = 0.9;
    let out = rig.send(&p);
    near(confidence(&out), 0.9 * (-0.1f64 / 0.6).exp(), 1e-6);
    assert_eq!(out.update_count, 1);
    let mut outlier = capture(START + 100 * MS, 1.0);
    outlier.detections[0].center.y = 2.0;
    let out = rig.send(&outlier);
    assert_eq!(out.detection_stamp, p.header.stamp);
    assert_eq!(out.update_count, 1);
}

#[test]
fn empty_input_preserves_evidence_then_retires_with_explicit_status() {
    let mut rig = Rig::new(|_| {});
    let out = rig.send(&empty(START));
    assert!(!out.selected_track && !out.valid);
    assert_eq!(out.update_count, 0);

    let original = rig.send(&capture(START, 0.8));
    assert!(original.valid);

    rig.io.now = START + 50 * MS;
    let input = empty(rig.io.now);
    let out = rig.send(&input);
    assert!(out.selected_track && !out.reset);
    assert_same_model(&out, &original);
    assert_eq!(out.input_stamp, input.header.stamp);

    rig.io.now = START + 525 * MS;
    let out = rig.send(&empty(rig.io.now));
    assert!(!out.selected_track && !out.valid && out.reset);
}

const CAMERA_LATENCY: i64 = 30 * MS;
const POSE_LATENCY: i64 = 10 * MS;

/// Detections stamped 30 ms late, poses stamped 10 ms late.
fn latency_rig() -> Rig {
    Rig::new(|p| {
        p.camera_latency_s = CAMERA_LATENCY as f64 * 1e-9;
        p.pose_latency_s = POSE_LATENCY as f64 * 1e-9;
    })
}

#[test]
fn each_latency_applies_once_and_in_its_own_direction() {
    let mut rig = latency_rig();
    for at in [START - 100 * MS, START + 100 * MS] {
        let mut t = TransformStamped::default();
        t.header.frame_id = "odom".into();
        t.child_frame_id = "moving_camera".into();
        t.header.stamp = node::stamp(at);
        t.transform.translation.y = (at - START) as f64 * 1e-8;
        t.transform.rotation.w = 1.0;
        rig.io.tree.insert(&t, false);
    }
    rig.io.now = START + 50 * MS;
    let mut p = capture(START, 1.0);
    p.header.frame_id = "moving_camera".into();
    let out = rig.send(&p);
    assert!(out.valid);
    assert_eq!(node::nanoseconds(&out.input_stamp), START);
    assert_eq!(
        node::nanoseconds(&out.detection_stamp),
        START - CAMERA_LATENCY
    );
    assert_eq!(node::nanoseconds(&out.header.stamp), rig.io.now);
    near(
        out.panel.y,
        (POSE_LATENCY - CAMERA_LATENCY) as f64 * 1e-8,
        1e-6,
    );
    let age = (rig.io.now - START + CAMERA_LATENCY) as f64 * 1e-9;
    near(confidence(&out), (-age / 0.6).exp(), 1e-6);
}

#[test]
fn empty_input_status_carries_the_corrected_capture_time() {
    let mut rig = latency_rig();
    let out = rig.send(&empty(START));
    assert!(!out.selected_track);
    assert_eq!(node::nanoseconds(&out.input_stamp), START);
    assert_eq!(
        node::nanoseconds(&out.detection_stamp),
        START - CAMERA_LATENCY
    );

    assert!(rig.send(&capture(START, 0.8)).valid);
    rig.io.now = START + 525 * MS;
    let out = rig.send(&empty(rig.io.now));
    assert!(out.reset);
    assert_eq!(node::nanoseconds(&out.input_stamp), rig.io.now);
    assert_eq!(
        node::nanoseconds(&out.detection_stamp),
        rig.io.now - CAMERA_LATENCY
    );
}

#[test]
fn missing_transform_cannot_seed_or_refresh_evidence() {
    let mut rig = Rig::new(|_| {});
    rig.send_without_transform(START);
    assert_eq!(rig.io.states.len(), 1);
    let out = rig.last();
    assert!(!out.valid && out.reset && out.selected_track);
    assert_eq!(out.update_count, 0);

    rig.io.now = START + 300 * MS;
    let original = rig.send(&capture(rig.io.now, 0.8));
    assert!(original.valid);

    let dropped = START + 350 * MS;
    rig.send_without_transform(dropped);
    assert_eq!(rig.io.no_state.len(), 1);
    assert_eq!(node::nanoseconds(&rig.io.no_state[0].stamp), dropped);
    assert_eq!(rig.io.states.len(), 2);

    let out = rig.send(&empty(rig.io.now));
    assert!(out.selected_track);
    assert_same_model(&out, &original);

    // This capture is past the original timeout, but within it of the dropped capture.
    rig.send_without_transform(START + 825 * MS);
    assert_eq!(rig.io.states.len(), 4);
    let out = rig.last();
    assert!(!out.valid && out.reset);
    assert_eq!(out.update_count, 0);

    let out = rig.send(&empty(rig.io.now));
    assert!(!out.selected_track && !out.valid);
}

#[test]
fn identity_and_backward_capture_reset_the_confidence_anchor() {
    let mut rig = Rig::new(|_| {});
    rig.send(&capture(START, 0.8));
    rig.io.now = START + 10 * MS;
    let mut p = capture(rig.io.now, 0.3);
    p.detections[0].robot_track_id = 99;
    let out = rig.send(&p);
    assert!(out.reset);
    assert_eq!(out.update_count, 1);
    near(confidence(&out), 0.3, 1e-6);
    let mut p = capture(START, 0.2);
    p.detections[0].robot_track_id = 99;
    let out = rig.send(&p);
    assert!(out.reset);
    assert_eq!(out.update_count, 1);
    near(confidence(&out), 0.2 * (-0.01f64 / 0.6).exp(), 1e-6);
}

#[test]
fn position_reacquisition_exposes_reset_and_starts_a_new_confidence_anchor() {
    let mut rig = Rig::new(|p| {
        p.gate = Gate {
            nis: 1e-6,
            max_outliers: 1,
        };
    });
    rig.send(&capture(START, 0.8));
    let mut resets = 0;
    for i in 1..=3 {
        rig.io.now = START + i * 10 * MS;
        let mut p = capture(rig.io.now, 0.3);
        p.detections[0].center.y = 2.0;
        let out = rig.send(&p);
        if out.reset {
            resets += 1;
            assert_eq!(out.update_count, 1);
            near(confidence(&out), 0.3, 1e-6);
        }
    }
    assert!(resets > 0);
}

#[test]
fn processing_delay_sets_the_time_of_every_answer_in_order() {
    let mut rig = Rig::new(|p| p.process_delay_s = 0.02);
    rig.push(&capture(START + 1, 0.8));
    rig.push(&empty(START + MS));
    rig.io.now = START + 20 * MS;
    rig.tracker.drain(&mut rig.io);
    assert!(rig.io.states.is_empty());
    rig.io.now = START + 30 * MS;
    rig.tracker.drain(&mut rig.io);
    let stamps: Vec<_> = rig
        .io
        .states
        .iter()
        .map(|s| {
            (
                node::nanoseconds(&s.input_stamp),
                node::nanoseconds(&s.header.stamp),
            )
        })
        .collect();
    // The second is the held model, at its own time.
    let held = START + 21 * MS;
    assert_eq!(stamps, [(START + 1, held), (START + MS, held)]);
}

#[test]
fn rejects_a_confidence_time_constant_that_cannot_decay() {
    let params = Params {
        confidence_decay_tau_s: 0.0,
        ..Params::default()
    };
    assert!(TargetTracker::new(params).is_err());
}

fn managed(m: &TargetState) -> ManagedModel {
    let time = |t| seconds(node::nanoseconds(t));
    let (c, v, a, p) = (&m.center, &m.velocity, &m.acceleration, &m.panel);
    ManagedModel {
        state_s: time(&m.header.stamp),
        detection_s: time(&m.detection_stamp),
        confidence: m.confidence.into(),
        track_id: m.robot_track_id,
        center: [c.x, c.y, c.z],
        velocity: [v.x, v.y, v.z],
        acceleration: [a.x, a.y, a.z],
        panel: [p.x, p.y, p.z],
        yaw: m.yaw.into(),
        yaw_rate: m.yaw_rate.into(),
        yaw_rate_variance: m.yaw_rate_variance.into(),
        radius: m.radius.map(f64::from),
        z_offset: m.z_offset.map(f64::from),
        variance: m.variance.map(f64::from),
        selected: m.selected_track,
        reset: m.reset,
        usable: m.valid && !m.clear && m.header.frame_id == "odom",
    }
}

#[test]
fn sim_detection_stream_is_assigned_once_and_cleared_once() {
    let mut rig = Rig::new(|_| {});
    let mut manager = TargetManager::new(ManagerParams {
        tau_s: 0.60,
        assign_confidence: f64::from(0.60f32),
        clear_confidence: f64::from(0.40f32),
        drift_m: 0.020,
        horizon_s: 0.200,
        refresh_s: 0.200,
    })
    .unwrap();
    let mut events = Vec::new();
    let mut rng = Mt19937::new(76);
    let mut noise = Normal::new(0.005);
    let (mut frame, mut last_delivery, mut last_capture) = (0, 10.0, 10.0);
    for ms in (0..=10_500).step_by(5) {
        rig.io.now = START + ms * MS;
        let now = seconds(rig.io.now);
        rig.tracker.drain(&mut rig.io);
        events.push((manager.tick(now), now));
        if ms >= 10_000 || ms * 60 / 1000 < frame {
            continue;
        }
        let capture_ns = rig.io.now - 40 * MS;
        let mut p = capture(capture_ns, 0.85);
        let t = ms as f64 * 0.001;
        let y = ((t - 3.0) * 0.5).clamp(0.0, 1.5);
        let yaw = PI + (t - 6.0).max(0.0) * 6.0;
        let k = (((-y).atan2(-3.0) - yaw) / (PI / 2.0)).round();
        let facing = yaw + k * PI / 2.0;
        let c = &mut p.detections[0].center;
        c.x = (3.0 + 0.2 * facing.cos() + noise.sample(&mut rng)) as f32;
        c.y = (y + 0.2 * facing.sin() + noise.sample(&mut rng)) as f32;
        c.z = (0.2 + noise.sample(&mut rng)) as f32;
        let out = rig.send(&p);
        events.push((manager.consume(managed(&out), now), now));
        frame += 1;
        last_delivery = now;
        last_capture = capture_ns as f64 * 1e-9;
    }
    let at = |wanted| -> Vec<f64> {
        let matching = events.iter().filter(|(event, _)| *event == wanted);
        matching.map(|(_, at)| *at).collect()
    };
    let (assigned, cleared) = (at(TargetEvent::Assign), at(TargetEvent::Clear));
    assert_eq!((assigned.len(), cleared.len()), (1, 1));
    let sent = 1 + at(TargetEvent::Update).len() + at(TargetEvent::Refresh).len();
    assert!(sent < rig.io.states.len());
    assert!(assigned[0] >= 10.0);
    assert!(cleared[0] >= last_delivery);
    assert!(cleared[0] - last_capture <= 0.60 * (0.85f64 / 0.4).ln() + 0.006);
}

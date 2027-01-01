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

use std::collections::VecDeque;

use nalgebra::{Matrix3, Quaternion, UnitQuaternion, Vector3};
use ros_env::dji_serial_bridge::msg::{PanelDetection, PanelDetectionArray, TargetState};
use ros_env::std_msgs::msg::Header;
use thornbots_ros::node;
use thornbots_ros::tf::{At, TfError, Transform};

use crate::armor_tracker::{
    ray_covariance, ArmorTracker, Gate, NormalResult, Sighting, StepResult, TrackerParams,
    YawMeasurement, ACC, DZ, POS, R, VEL, W, YAW,
};
use crate::target_confidence::{valid_tau, TargetConfidence};

#[cfg(test)]
mod tests;

#[derive(Clone, Debug)]
pub struct Params {
    pub odom_frame: String,
    pub pose_latency_s: f64,
    pub camera_latency_s: f64,
    pub track_max_gap_s: f64,
    pub confidence_decay_tau_s: f64,
    pub tf_max_wait_s: f64,
    /// Lockstep simulation only; 0 is off.
    pub tf_lookahead_s: f64,
    /// Lockstep simulation only; negative keeps arrival-driven updates.
    pub process_delay_s: f64,
    pub process_align_s: f64,
    pub meas_noise_base_m: f64,
    /// Times range^2.
    pub meas_noise_range_coeff: f64,
    /// Across the ray.
    pub meas_noise_lateral_m: f64,
    /// rad
    pub single_panel_yaw_std: f64,
    /// rad
    pub normal_yaw_std_floor: f64,
    /// chi-square(1), 99.9% by default.
    pub normal_gate_nis: f64,
    pub log_innovations: bool,
    /// chi-square(3), 99.9% by default.
    pub gate: Gate,
    pub tracker: TrackerParams,
}

impl Default for Params {
    fn default() -> Self {
        let mut tracker = TrackerParams::default();
        // m/s^3. Do not loosen: panel swing would then read as a jinking centre.
        tracker.ekf.q_jerk = 3.0;
        tracker.ekf.accel_tau_s = 1.0;
        Self {
            odom_frame: "odom".into(),
            pose_latency_s: 0.0,
            camera_latency_s: 0.0,
            track_max_gap_s: 0.5,
            confidence_decay_tau_s: 0.60,
            tf_max_wait_s: 0.25,
            tf_lookahead_s: 0.0,
            process_delay_s: -1.0,
            process_align_s: 0.001,
            meas_noise_base_m: 0.03,
            meas_noise_range_coeff: 0.01,
            meas_noise_lateral_m: 0.04,
            single_panel_yaw_std: 0.3,
            normal_yaw_std_floor: 0.05,
            normal_gate_nis: 10.83,
            log_innovations: false,
            gate: Gate::default(),
            tracker,
        }
    }
}

/// What the tracker needs from its node.
pub trait Io {
    /// ns
    fn now(&self) -> i64;
    fn lookup(&self, target: &str, source: &str, at: At) -> Result<(Transform, i64), TfError>;
    /// Read per detection, so it can be switched while running.
    fn use_measured_normal(&self) -> bool;
    fn state(&mut self, message: TargetState);
    fn measurement(&mut self, header: Header);
    /// This input will get no `TargetState`.
    fn no_state(&mut self, header: Header);
    fn info(&self, text: &str);
    fn dropped(&self, text: &str);
    fn reseeded(&self, text: &str);
}

/// As rclcpp converts; multiplying by 1e-9 rounds differently.
fn seconds(ns: i64) -> f64 {
    ns as f64 / 1e9
}

fn from_seconds(s: f64) -> i64 {
    (s * 1e9) as i64
}

enum Step {
    Wait,
    Empty(i64),
    Lost { query: i64, error: TfError },
    Use(Transform),
}

pub struct TargetTracker {
    p: Params,
    /// Detections and their arrival, ns.
    waiting: VecDeque<(PanelDetectionArray, i64)>,
    tracker: Option<ArmorTracker>,
    track_id: Option<u32>,
    last_stamp: Option<i64>,
    detection_stamp: Option<i64>,
    confidence: TargetConfidence,
    last_panel: Vector3<f64>,
    last_output: Option<TargetState>,
    n_updates: u32,
    /// s
    tf_waits: Vec<f64>,
    /// s
    lags: Vec<f64>,
    tf_drops: u32,
    normals_accepted: u32,
    normals_rejected: u32,
    normals_ambiguous: u32,
}

impl TargetTracker {
    pub fn new(p: Params) -> Result<Self, String> {
        valid_tau(p.confidence_decay_tau_s)?;
        Ok(Self {
            confidence: TargetConfidence::default(),
            p,
            waiting: VecDeque::new(),
            tracker: None,
            track_id: None,
            last_stamp: None,
            detection_stamp: None,
            last_panel: Vector3::zeros(),
            last_output: None,
            n_updates: 0,
            tf_waits: Vec::new(),
            lags: Vec::new(),
            tf_drops: 0,
            normals_accepted: 0,
            normals_rejected: 0,
            normals_ambiguous: 0,
        })
    }

    pub fn on_panels(&mut self, message: PanelDetectionArray, io: &mut impl Io) {
        let now = io.now();
        if message.detections.is_empty() && self.p.process_delay_s < 0.0 && self.tracker.is_none() {
            self.publish_empty(&message, now, io);
            return;
        }
        // With a processing delay an empty frame waits too, so its mark cannot overtake an
        // earlier TargetState.
        self.waiting.push_back((message, now));
        self.drain(io);
    }

    /// Whether a detection is held until TF reaches it.
    pub fn is_waiting(&self) -> bool {
        !self.waiting.is_empty()
    }

    pub fn drain(&mut self, io: &mut impl Io) {
        while let Some((message, arrival)) = self.waiting.front() {
            let due = self.due(message);
            if due.is_some_and(|due| io.now() < due) {
                return;
            }
            let waited_s = seconds(io.now() - arrival);
            let step = self.examine(message, due, waited_s, io);
            if matches!(step, Step::Wait) {
                return;
            }
            let Some((message, _)) = self.waiting.pop_front() else {
                return;
            };
            match step {
                Step::Wait => {}
                Step::Empty(at) => self.publish_empty(&message, at, io),
                Step::Lost { query, error } => {
                    self.lose(&message, due, query, waited_s, &error, io);
                }
                Step::Use(camera) => {
                    self.tf_waits.push(waited_s);
                    self.update(&message, &camera, due, io);
                }
            }
        }
    }

    fn capture_time(&self, message: &PanelDetectionArray) -> i64 {
        node::nanoseconds(&message.header.stamp) - from_seconds(self.p.camera_latency_s)
    }

    /// When to process this input, ns; `None` is on arrival.
    fn due(&self, message: &PanelDetectionArray) -> Option<i64> {
        if self.p.process_delay_s < 0.0 {
            return None;
        }
        let align = from_seconds(self.p.process_align_s).max(1);
        let at = self.capture_time(message) + from_seconds(self.p.process_delay_s);
        Some((at + align - 1) / align * align)
    }

    fn examine(
        &self,
        message: &PanelDetectionArray,
        due: Option<i64>,
        waited_s: f64,
        io: &impl Io,
    ) -> Step {
        if message.detections.is_empty() {
            return Step::Empty(due.unwrap_or_else(|| io.now()));
        }
        let camera = camera_frame(message);
        let query = self.capture_time(message) + from_seconds(self.p.pose_latency_s);
        let may_wait = waited_s <= self.p.tf_max_wait_s;
        // Interpolating towards a newer sample can differ by an ulp from the sample itself.
        if self.p.tf_lookahead_s > 0.0
            && may_wait
            && self.tf_behind(camera, query + from_seconds(self.p.tf_lookahead_s), io)
        {
            return Step::Wait;
        }
        if let Ok(pose) = self.camera_pose(camera, query, io) {
            return Step::Use(pose);
        }
        if may_wait && self.tf_behind(camera, query, io) {
            return Step::Wait;
        }
        // The listener may have caught up since the first lookup.
        match self.camera_pose(camera, query, io) {
            Ok(pose) => Step::Use(pose),
            Err(error) => Step::Lost { query, error },
        }
    }

    fn camera_pose(&self, camera: &str, query: i64, io: &impl Io) -> Result<Transform, TfError> {
        if camera == self.p.odom_frame {
            return Ok(Transform::IDENTITY); // as tf2, even before any TF
        }
        // tf2 reads time 0 as the latest.
        let at = if query == 0 {
            At::Latest
        } else {
            At::Time(query)
        };
        Ok(io.lookup(&self.p.odom_frame, camera, at)?.0)
    }

    fn tf_behind(&self, camera: &str, query: i64, io: &impl Io) -> bool {
        io.lookup(&self.p.odom_frame, camera, At::Latest)
            .map_or(true, |(_, newest)| newest < query)
    }

    /// True when this capture cannot extend the current track.
    fn breaks_track(&self, track_id: u32, stamp: i64) -> bool {
        self.track_id != Some(track_id)
            || self
                .last_stamp
                .is_some_and(|last| stamp < last || seconds(stamp - last) > self.p.track_max_gap_s)
    }

    fn forget_model(&mut self) {
        self.tracker = None;
        self.confidence.reset();
        self.detection_stamp = None;
    }

    fn status(&self, message: &PanelDetectionArray, at: i64) -> TargetState {
        let mut status = TargetState::default();
        status.header.stamp = node::stamp(at);
        status.header.frame_id = self.p.odom_frame.clone();
        status.detection_stamp = node::stamp(self.capture_time(message));
        status.input_stamp = message.header.stamp.clone();
        status
    }

    fn lose(
        &mut self,
        message: &PanelDetectionArray,
        due: Option<i64>,
        query: i64,
        waited_s: f64,
        error: &TfError,
        io: &mut impl Io,
    ) {
        self.tf_drops += 1;
        io.dropped(&format!(
            "TF {}<-{} at capture {:.3} unavailable after {waited_s:.3} s (tf_max_wait_s={:.2}) -- \
             dropping: {error}",
            self.p.odom_frame,
            camera_frame(message),
            seconds(query),
            self.p.tf_max_wait_s,
        ));
        let id = message.detections[0].robot_track_id;
        if !self.breaks_track(id, self.capture_time(message)) {
            io.no_state(message.header.clone());
            return;
        }
        let mut status = self.status(message, due.unwrap_or_else(|| io.now()));
        status.robot_track_id = id;
        status.reset = true;
        self.forget_model();
        self.track_id = None;
        self.last_output = None;
        self.n_updates = 0;
        io.state(status);
    }

    fn publish_empty(&mut self, message: &PanelDetectionArray, at: i64, io: &mut impl Io) {
        // Empty input carries the held model's true time; it is not new evidence.
        let mut out = self.last_output.clone().unwrap_or_else(|| {
            let mut status = self.status(message, at);
            status.selected_track = false;
            status
        });
        out.reset = false;
        out.input_stamp = message.header.stamp.clone();
        let expired = self.last_stamp.is_some_and(|last| {
            seconds(at - last) > self.p.track_max_gap_s || at < node::nanoseconds(&out.header.stamp)
        });
        if expired {
            out.selected_track = false;
            out.valid = false;
            out.reset = true;
            out.header.stamp = node::stamp(at);
            out.detection_stamp = node::stamp(self.capture_time(message));
            self.forget_model();
            self.track_id = None;
            self.last_output = None;
        }
        io.state(out);
    }

    fn measured_normal(
        &self,
        detection: &PanelDetection,
        rotation: &Matrix3<f64>,
        io: &impl Io,
    ) -> Option<YawMeasurement> {
        if !io.use_measured_normal()
            || !detection.has_normal
            || !detection.normal_yaw_std.is_finite()
        {
            return None;
        }
        let n = &detection.normal;
        let n = rotation * Vector3::new(n.x, n.y, n.z);
        if !n.iter().all(|v| v.is_finite()) || n.xy().norm() < 0.3 * n.norm() {
            return None;
        }
        Some(YawMeasurement {
            yaw: n.y.atan2(n.x),
            std: f64::from(detection.normal_yaw_std).max(self.p.normal_yaw_std_floor),
            gate_nis: self.p.normal_gate_nis,
        })
    }

    fn update(
        &mut self,
        message: &PanelDetectionArray,
        camera: &Transform,
        due: Option<i64>,
        io: &mut impl Io,
    ) {
        let track_id = message.detections[0].robot_track_id;
        let stamp = self.capture_time(message);
        let mut reset = self.breaks_track(track_id, stamp);
        if reset {
            self.forget_model();
            self.track_id = Some(track_id);
            self.n_updates = 0;
        }
        self.last_stamp = Some(stamp);

        let [x, y, z, w] = camera.rotation;
        let rotation = UnitQuaternion::from_quaternion(Quaternion::new(w, x, y, z))
            .to_rotation_matrix()
            .into_inner();
        let origin = Vector3::from(camera.translation);
        let t_sec = seconds(stamp);
        let n_panels = message.detections.len();
        let facing_std = if n_panels == 1 {
            self.p.single_panel_yaw_std
        } else {
            0.0
        };
        let tau = self.p.confidence_decay_tau_s;
        let mut first_panel = None;
        let mut accepted = false;
        for detection in &message.detections {
            if detection.robot_track_id != track_id || !detection.confidence.is_finite() {
                continue;
            }
            let c = &detection.center;
            let in_camera = Vector3::new(f64::from(c.x), f64::from(c.y), f64::from(c.z));
            if !in_camera.iter().all(|v| v.is_finite()) {
                continue;
            }
            let panel = rotation * in_camera + origin;
            let range = in_camera.norm();
            let depth_std =
                self.p.meas_noise_base_m + self.p.meas_noise_range_coeff * range * range;
            let pos_var = ray_covariance(&panel, &origin, depth_std, self.p.meas_noise_lateral_m);
            let normal = self.measured_normal(detection, &rotation, io);
            let has_normal = normal.is_some();
            let seen = Sighting {
                facing_std,
                normal,
                ..Sighting::new(panel, origin, t_sec, pos_var)
            };
            let confidence = f64::from(detection.confidence);
            let Some(tracker) = &mut self.tracker else {
                self.tracker = Some(ArmorTracker::new(&seen, &self.p.tracker));
                first_panel = Some(panel);
                self.confidence.accept(confidence, t_sec, tau);
                accepted = true;
                continue;
            };
            let result = tracker.step(&seen, &self.p.gate);
            if has_normal {
                match tracker.best().last_normal {
                    NormalResult::Accepted => self.normals_accepted += 1,
                    NormalResult::Rejected => self.normals_rejected += 1,
                    NormalResult::Ambiguous => self.normals_ambiguous += 1,
                    NormalResult::None => {}
                }
            }
            if result == StepResult::Reacquire {
                reset = true;
                self.n_updates = 0;
                self.confidence.reset();
                first_panel = Some(panel);
            }
            if result != StepResult::Outlier {
                self.confidence.accept(confidence, t_sec, tau);
                accepted = true;
                first_panel.get_or_insert(panel);
            }
            if self.p.log_innovations {
                io.info(&innovation_text(t_sec, track_id, n_panels, tracker, result));
            }
            if result == StepResult::Reacquire {
                io.reseeded(&format!(
                    "track {track_id}: {} outliers in a row, re-seeding position (spin estimate \
                     kept)",
                    self.p.gate.max_outliers
                ));
            }
        }
        if accepted {
            self.n_updates += 1;
            self.detection_stamp = Some(stamp);
        }
        let Some(tracker) = &self.tracker else {
            let mut status = self.status(message, due.unwrap_or_else(|| io.now()));
            status.robot_track_id = track_id;
            status.selected_track = true;
            status.reset = reset;
            io.state(status);
            io.measurement(message.header.clone());
            return;
        };

        let now = due.unwrap_or_else(|| io.now()).max(stamp);
        self.lags.push(seconds(now - stamp));
        let (s, p) = tracker.predicted(seconds(now));
        let measured = first_panel.unwrap_or(self.last_panel);
        self.last_panel = measured;

        let mut out = self.status(message, now);
        out.detection_stamp = node::stamp(self.detection_stamp.unwrap_or(stamp));
        out.robot_track_id = track_id;
        out.confidence = self.confidence.at(seconds(now), tau) as f32;
        [out.center.x, out.center.y, out.center.z] = [s[POS], s[POS + 1], s[POS + 2]];
        [out.velocity.x, out.velocity.y, out.velocity.z] = [s[VEL], s[VEL + 1], s[VEL + 2]];
        [out.acceleration.x, out.acceleration.y, out.acceleration.z] =
            [s[ACC], s[ACC + 1], s[ACC + 2]];
        out.variance = [POS, POS + 1, POS + 2, VEL, VEL + 1, VEL + 2].map(|i| p[(i, i)] as f32);
        [out.panel.x, out.panel.y, out.panel.z] = measured.into();
        out.yaw = s[YAW] as f32;
        out.yaw_rate = s[W] as f32;
        out.yaw_rate_variance = p[(W, W)] as f32;
        out.radius = [s[R] as f32, tracker.best().other_r() as f32];
        out.z_offset = [s[DZ] as f32, -s[DZ] as f32];
        out.valid = s.iter().chain(p.iter()).all(|v| v.is_finite());
        out.selected_track = true;
        out.reset = reset;
        out.update_count = self.n_updates;
        self.last_output = Some(out.clone());
        io.state(out);
        io.measurement(message.header.clone());
    }

    /// Reports and clears the counters; quiet when nothing happened.
    pub fn log_tf_waits(&mut self, io: &impl Io) {
        if self.normals_accepted + self.normals_rejected + self.normals_ambiguous > 0 {
            io.info(&format!(
                "measured normals: {} accepted, {} rejected by normal_gate_nis, {} skipped as \
                 mirror-ambiguous",
                self.normals_accepted, self.normals_rejected, self.normals_ambiguous
            ));
            self.normals_accepted = 0;
            self.normals_rejected = 0;
            self.normals_ambiguous = 0;
        }
        if self.tf_waits.is_empty() && self.tf_drops == 0 {
            return;
        }
        io.info(&format!(
            "camera TF wait over {} detections: mean {:.3} s, max {:.3} s; dropped {}; capture to \
             update mean {:.3} s, max {:.3} s",
            self.tf_waits.len(),
            mean(&self.tf_waits),
            max(&self.tf_waits),
            self.tf_drops,
            mean(&self.lags),
            max(&self.lags),
        ));
        self.tf_waits.clear();
        self.lags.clear();
        self.tf_drops = 0;
    }
}

fn camera_frame(message: &PanelDetectionArray) -> &str {
    if message.header.frame_id.is_empty() {
        "camera"
    } else {
        &message.header.frame_id
    }
}

fn innovation_text(
    t_sec: f64,
    track_id: u32,
    n_panels: usize,
    tracker: &ArmorTracker,
    result: StepResult,
) -> String {
    let f = tracker.best();
    format!(
        "innovation t={t_sec:.6} track={track_id} panels={n_panels} lead={} k={} result={} \
         residual=[{:.6},{:.6},{:.6}] nis={:.6} logdet={:.6} w={:.6} radius=[{:.6},{:.6}] \
         radius_var={:.6} score={:.6}",
        tracker.lead(),
        f.last_association.map_or(-1, |k| k as i64),
        result as i32,
        f.last_residual.x,
        f.last_residual.y,
        f.last_residual.z,
        f.last_nis,
        f.last_logdet,
        f.state[W],
        f.state[R],
        f.other_r(),
        f.cov[(R, R)],
        tracker.scores()[tracker.lead()],
    )
}

fn mean(values: &[f64]) -> f64 {
    if values.is_empty() {
        0.0
    } else {
        values.iter().sum::<f64>() / values.len() as f64
    }
}

fn max(values: &[f64]) -> f64 {
    values.iter().copied().reduce(f64::max).unwrap_or(0.0)
}

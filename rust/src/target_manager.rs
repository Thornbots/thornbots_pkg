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
//! Decides when the MCB gets a target, an update of it, or a release.

use std::f64::consts::FRAC_PI_2;

use crate::target_confidence::{decay_confidence, valid_tau};

type Vector3 = [f64; 3];

/// Seconds, metres and radians.
#[derive(Clone, Copy, Debug)]
pub struct ManagedModel {
    pub state_s: f64,
    pub detection_s: f64,
    pub confidence: f64,
    pub track_id: u32,
    pub center: Vector3,
    pub velocity: Vector3,
    pub acceleration: Vector3,
    pub panel: Vector3,
    pub yaw: f64,
    pub yaw_rate: f64,
    pub yaw_rate_variance: f64,
    pub radius: [f64; 2],
    pub z_offset: [f64; 2],
    pub variance: [f64; 6],
    pub selected: bool,
    pub reset: bool,
    pub usable: bool,
}

impl ManagedModel {
    pub fn is_sane(&self) -> bool {
        let finite = |values: &[f64]| values.iter().all(|v| v.is_finite());
        self.usable
            && self.selected
            && [self.center, self.velocity, self.acceleration, self.panel]
                .iter()
                .all(|v| finite(v))
            && finite(&[self.state_s, self.detection_s, self.yaw, self.yaw_rate])
            && finite(&self.radius)
            && finite(&self.z_offset)
            && finite(&self.variance)
            && self.yaw_rate_variance.is_finite()
            && (0.0..=1.0).contains(&self.confidence)
            && self.yaw_rate_variance >= 0.0
            && self.radius.iter().all(|&r| r > 0.0)
            && self.variance.iter().all(|&v| v >= 0.0)
    }

    fn center_at(&self, t: f64) -> Vector3 {
        let dt = (t - self.state_s).max(0.0);
        std::array::from_fn(|i| {
            self.center[i] + self.velocity[i] * dt + 0.5 * self.acceleration[i] * dt * dt
        })
    }

    fn panel_at(&self, k: usize, t: f64) -> Vector3 {
        let yaw = self.yaw + self.yaw_rate * (t - self.state_s).max(0.0) + k as f64 * FRAC_PI_2;
        let [x, y, z] = self.center_at(t);
        let radius = self.radius[k % 2];
        [
            x + radius * yaw.cos(),
            y + radius * yaw.sin(),
            z + self.z_offset[k % 2],
        ]
    }
}

fn distance(a: Vector3, b: Vector3) -> f64 {
    let [x, y, z] = std::array::from_fn(|i| a[i] - b[i]);
    (x * x + y * y + z * z).sqrt()
}

/// The furthest apart two models' centres or panels get now or `horizon_s` from now, m. Uses the
/// MCB's constant acceleration and rigid spin, not the EKF's Singer model.
pub fn model_drift(a: &ManagedModel, b: &ManagedModel, now_s: f64, horizon_s: f64) -> f64 {
    let times = [now_s, now_s + horizon_s];
    // One correspondence for both times, so panels cannot swap identity between them.
    (0..4)
        .map(|shift| {
            times.iter().fold(0.0f64, |worst, &t| {
                let center = distance(a.center_at(t), b.center_at(t));
                (0..4)
                    .map(|k| distance(a.panel_at(k, t), b.panel_at((k + shift) % 4, t)))
                    .fold(worst.max(center), f64::max)
            })
        })
        .fold(f64::INFINITY, f64::min)
}

#[derive(Clone, Copy, Debug)]
pub struct ManagerParams {
    pub tau_s: f64,
    pub assign_confidence: f64,
    pub clear_confidence: f64,
    pub drift_m: f64,
    pub horizon_s: f64,
    pub refresh_s: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TargetEvent {
    None,
    Assign,
    Update,
    Refresh,
    Clear,
}

pub struct TargetManager {
    params: ManagerParams,
    candidate: Option<ManagedModel>,
    held: Option<ManagedModel>,
    last_now: Option<f64>,
    last_sent_s: f64,
    released_track: u32,
    clear_before_assign: bool,
}

impl TargetManager {
    pub fn new(params: ManagerParams) -> Result<Self, String> {
        valid_tau(params.tau_s)?;
        let p = &params;
        if [
            p.assign_confidence,
            p.clear_confidence,
            p.drift_m,
            p.horizon_s,
            p.refresh_s,
        ]
        .iter()
        .any(|v| !v.is_finite())
        {
            return Err("manager parameters must be finite".into());
        }
        if p.clear_confidence < 0.0
            || p.clear_confidence >= p.assign_confidence
            || p.assign_confidence > 1.0
            || p.drift_m <= 0.0
            || p.horizon_s < 0.0
            || p.refresh_s <= 0.0
        {
            return Err("invalid target manager thresholds or periods".into());
        }
        Ok(Self {
            params,
            candidate: None,
            held: None,
            last_now: None,
            last_sent_s: 0.0,
            released_track: 0,
            clear_before_assign: false,
        })
    }

    pub fn assigned(&self) -> bool {
        self.held.is_some()
    }

    pub fn released_track(&self) -> u32 {
        self.released_track
    }

    /// The last assignment replaced a model of the same track, which must be released first.
    pub fn clear_before_assign(&self) -> bool {
        self.clear_before_assign
    }

    pub fn consume(&mut self, model: ManagedModel, now_s: f64) -> TargetEvent {
        self.clear_before_assign = false;
        self.candidate = Some(model);
        self.tick(now_s)
    }

    pub fn tick(&mut self, now_s: f64) -> TargetEvent {
        if !now_s.is_finite() || self.last_now.is_some_and(|last| now_s < last) {
            self.candidate = None;
            self.last_now = now_s.is_finite().then_some(now_s);
            return self.clear();
        }
        self.last_now = Some(now_s);
        self.evaluate(now_s)
    }

    fn clear(&mut self) -> TargetEvent {
        match self.held.take() {
            None => TargetEvent::None,
            Some(held) => {
                self.released_track = held.track_id;
                TargetEvent::Clear
            }
        }
    }

    fn evaluate(&mut self, now_s: f64) -> TargetEvent {
        let Some(mut model) = self.candidate else {
            return TargetEvent::None;
        };
        if !model.is_sane() || model.state_s > now_s || model.detection_s > model.state_s {
            return self.clear();
        }
        let p = self.params;
        let confidence = decay_confidence(model.confidence, now_s - model.state_s, p.tau_s);
        let same_track = self
            .held
            .is_some_and(|held| held.track_id == model.track_id);
        let replacement = self.held.is_some() && (!same_track || model.reset);
        if confidence <= p.clear_confidence || (replacement && confidence < p.assign_confidence) {
            return self.clear();
        }
        // A same-id filter reset must reset the MCB's planner too.
        if same_track && model.reset {
            self.clear();
            self.clear_before_assign = true;
        }
        let event = match self.held.filter(|_| !replacement) {
            None if confidence >= p.assign_confidence => TargetEvent::Assign,
            None => TargetEvent::None,
            Some(held) if model_drift(&held, &model, now_s, p.horizon_s) > p.drift_m => {
                TargetEvent::Update
            }
            Some(held)
                if now_s - self.last_sent_s >= p.refresh_s
                    && model.detection_s > held.detection_s =>
            {
                TargetEvent::Refresh
            }
            Some(_) => TargetEvent::None,
        };
        // Reset is an edge: report it once.
        model.reset = false;
        self.candidate = Some(model);
        if event != TargetEvent::None {
            self.held = Some(model);
            self.last_sent_s = now_s;
        }
        event
    }
}

#[cfg(test)]
mod tests;

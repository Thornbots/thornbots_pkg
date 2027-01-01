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

//! Scoring for the parked-room health check.

use std::f64::consts::TAU;

use crate::number_format::fixed;

#[cfg(test)]
mod tests;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    Pass,
    Fail,
    Skip,
    Info,
}

impl Status {
    pub fn name(self) -> &'static str {
        match self {
            Self::Pass => "PASS",
            Self::Fail => "FAIL",
            Self::Skip => "SKIP",
            Self::Info => "INFO",
        }
    }

    fn missing(required: bool) -> Self {
        if required {
            Self::Fail
        } else {
            Self::Skip
        }
    }
}

#[derive(Clone, Debug)]
pub struct Check {
    pub name: String,
    pub status: Status,
    pub detail: String,
}

impl Check {
    pub fn new(name: impl Into<String>, status: Status, detail: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            status,
            detail: detail.into(),
        }
    }

    pub fn verdict(name: impl Into<String>, pass: bool, detail: impl Into<String>) -> Self {
        let status = if pass { Status::Pass } else { Status::Fail };
        Self::new(name, status, detail)
    }

    /// Reports the verdict without letting it fail the run.
    pub fn diagnostic(self) -> Self {
        let detail = format!("{} (diagnostic only): {}", self.status.name(), self.detail);
        Self::new(self.name, Status::Info, detail)
    }
}

pub fn number(value: f64) -> String {
    fixed(value, 3)
}

// A NaN must stay in the range it is reported in, which f64::min and f64::max would drop.
fn lower(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

fn upper(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}

/// Arrival times and stamps of one topic, s.
#[derive(Clone, Debug, Default)]
pub struct Stream {
    pub count: usize,
    pub future: usize,
    pub stale: usize,
    pub invalid: usize,
    pub backwards: usize,
    pub max_age: f64,
    pub max_source_gap: f64,
    pub max_wall_gap: f64,
    max_gap: f64,
    first: f64,
    last: f64,
    last_wall: f64,
    last_stamp: f64,
    gaps: Vec<f64>,
}

impl Stream {
    pub fn add(
        &mut self,
        receipt: f64,
        wall: f64,
        stamp: f64,
        stale_limit: f64,
        future_limit: f64,
    ) {
        if self.count == 0 {
            self.first = receipt;
        } else {
            let gap = receipt - self.last;
            self.gaps.push(gap);
            self.max_gap = self.max_gap.max(gap);
            self.max_source_gap = self.max_source_gap.max(stamp - self.last_stamp);
            self.max_wall_gap = self.max_wall_gap.max(wall - self.last_wall);
            if stamp < self.last_stamp {
                self.backwards += 1;
            }
        }
        self.count += 1;
        self.last = receipt;
        self.last_wall = wall;
        self.last_stamp = stamp;
        let age = receipt - stamp;
        if !stamp.is_finite() || stamp <= 0.0 {
            self.invalid += 1;
        }
        if age < -future_limit {
            self.future += 1;
        }
        if age > stale_limit {
            self.stale += 1;
        }
        self.max_age = self.max_age.max(age);
    }

    /// The longest silence between `start` and `end`.
    pub fn gap(&self, start: f64, end: f64) -> f64 {
        if self.count == 0 {
            return end - start;
        }
        self.max_gap.max(self.first - start).max(end - self.last)
    }

    pub fn rate(&self, start: f64, end: f64) -> f64 {
        if end > start {
            self.count as f64 / (end - start)
        } else {
            0.0
        }
    }

    pub fn availability(&self, name: &str, required: bool) -> Check {
        if self.count == 0 {
            return Check::new(name, Status::missing(required), "missing (0 messages)");
        }
        Check::new(name, Status::Pass, format!("{} messages", self.count))
    }

    pub fn cadence(&self, name: &str, window: (f64, f64), limits: &Cadence) -> Check {
        if self.count == 0 {
            return self.availability(name, limits.required);
        }
        let (start, end) = window;
        let (hz, silence) = (self.rate(start, end), self.gap(start, end));
        let large_gaps = self
            .gaps
            .iter()
            .chain(&[self.first - start, end - self.last])
            .filter(|gap| **gap > limits.max_gap)
            .count();
        Check::verdict(
            name,
            self.count >= 2
                && (hz / limits.hz - 1.0).abs() <= limits.tolerance
                && silence <= limits.max_gap,
            format!(
                "{} Hz; max gap {} s; gaps={large_gaps}; source max={} s; wall max={} s",
                number(hz),
                number(silence),
                number(self.max_source_gap),
                number(self.max_wall_gap)
            ),
        )
    }

    pub fn stamp_errors(&self) -> usize {
        self.future + self.stale + self.invalid + self.backwards
    }
}

pub struct Cadence {
    pub hz: f64,
    /// Fraction of `hz`.
    pub tolerance: f64,
    /// s
    pub max_gap: f64,
    pub required: bool,
}

impl Cadence {
    pub fn required(hz: f64, tolerance: f64, max_gap: f64) -> Self {
        Self {
            hz,
            tolerance,
            max_gap,
            required: true,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Scan {
    pub bins: usize,
    pub increment: f64,
    pub angle_min: f64,
    pub angle_max: f64,
}

/// Whether every scan covers one turn with the expected, unchanging number of beams.
#[derive(Clone, Debug)]
pub struct Geometry {
    expected_bins: usize,
    first: Option<Scan>,
    bins: (usize, usize),
    increment: (f64, f64),
    bad: usize,
    changed: usize,
}

impl Geometry {
    pub fn new(expected_bins: usize) -> Self {
        Self {
            expected_bins,
            first: None,
            bins: (0, 0),
            increment: (0.0, 0.0),
            bad: 0,
            changed: 0,
        }
    }

    pub fn add(&mut self, scan: Scan) {
        let Scan {
            bins,
            increment,
            angle_min,
            angle_max,
        } = scan;
        let first = *self.first.get_or_insert_with(|| {
            self.bins = (bins, bins);
            self.increment = (increment, increment);
            scan
        });
        self.bins = (self.bins.0.min(bins), self.bins.1.max(bins));
        self.increment = (
            lower(self.increment.0, increment),
            upper(self.increment.1, increment),
        );
        if scan != first {
            self.changed += 1;
        }
        let span = angle_max - angle_min;
        if bins != self.expected_bins
            || bins < 2
            || !increment.is_finite()
            || increment <= 0.0
            || !angle_min.is_finite()
            || !angle_max.is_finite()
            || (span - increment * (bins as f64 - 1.0)).abs() > 1.5 * increment
            || (span - TAU).abs() > 2.0 * increment
        {
            self.bad += 1;
        }
    }

    pub fn score(&self) -> Check {
        if self.first.is_none() {
            return Check::new("scan geometry", Status::Fail, "missing scans");
        }
        Check::verdict(
            "scan geometry",
            self.bad == 0 && self.changed == 0,
            format!(
                "bins {}..{}; increment {}..{}; bad={} changed={}",
                self.bins.0,
                self.bins.1,
                fixed(self.increment.0, 9),
                fixed(self.increment.1, 9),
                self.bad,
                self.changed
            ),
        )
    }
}

#[derive(Clone, Copy, Debug)]
struct Sample {
    time: f64,
    x: f64,
    y: f64,
    yaw: f64,
}

/// How far a parked pose wandered from where it was first seen.
#[derive(Clone, Debug, Default)]
pub struct Drift {
    count: usize,
    first: Option<Sample>,
    last: Option<Sample>,
    max_xy: f64,
    max_yaw: f64,
    path: f64,
    invalid: bool,
}

impl Drift {
    pub fn invalidate(&mut self) {
        self.invalid = true;
    }

    pub fn add(&mut self, time: f64, x: f64, y: f64, yaw: f64) {
        if !x.is_finite() || !y.is_finite() || !yaw.is_finite() {
            self.invalid = true;
            return;
        }
        let sample = Sample { time, x, y, yaw };
        let first = *self.first.get_or_insert(sample);
        if let Some(last) = self.last.replace(sample) {
            self.path += (x - last.x).hypot(y - last.y);
        }
        self.count += 1;
        self.max_xy = self.max_xy.max((x - first.x).hypot(y - first.y));
        let turned = ((yaw - first.yaw) % TAU).abs();
        self.max_yaw = self.max_yaw.max(turned.min(TAU - turned));
    }

    /// `duration` in s, `xy` in m, `yaw` in rad.
    pub fn score(&self, name: &str, duration: f64, xy: f64, yaw: f64, required: bool) -> Check {
        let (Some(first), Some(last)) = (self.first, self.last) else {
            return Check::new(name, Status::missing(required), "missing pose");
        };
        let span = last.time - first.time;
        Check::verdict(
            name,
            !self.invalid
                && self.count >= 2
                && span >= duration * 0.9
                && self.max_xy <= xy
                && self.max_yaw <= yaw,
            format!(
                "excursion {} m / {} rad; path {} m; span {} s",
                number(self.max_xy),
                number(self.max_yaw),
                number(self.path),
                number(span)
            ),
        )
    }
}

/// Whether the target goes inactive soon after detections stop.
#[derive(Clone, Debug)]
pub struct StaleCv {
    /// s
    pub limit: f64,
    detections: usize,
    active_before: usize,
    decisions_after: usize,
    violations: usize,
    last_detection: Option<f64>,
    max_delay: f64,
}

impl Default for StaleCv {
    fn default() -> Self {
        Self {
            limit: 0.6,
            detections: 0,
            active_before: 0,
            decisions_after: 0,
            violations: 0,
            last_detection: None,
            max_delay: 0.0,
        }
    }
}

impl StaleCv {
    pub fn detection(&mut self, wall: f64) {
        self.detections += 1;
        self.last_detection = Some(wall);
    }

    pub fn decision(&mut self, wall: f64, active: bool) {
        let Some(last) = self.last_detection else {
            return;
        };
        let delay = wall - last;
        if delay > self.limit {
            self.decisions_after += 1;
            if active {
                self.violations += 1;
                self.max_delay = self.max_delay.max(delay);
            }
        } else if active {
            self.active_before += 1;
        }
    }

    pub fn score(&self, end: f64) -> Check {
        let exercised = self.detections >= 2
            && self.active_before > 0
            && self.last_detection.is_some_and(|last| end - last >= 1.0)
            && self.decisions_after >= 2;
        Check::verdict(
            format!("stale CV <={}ms", fixed(self.limit * 1000.0, 0)),
            exercised && self.violations == 0,
            format!(
                "post-cutoff active={}; last active delay={} s{}",
                self.violations,
                number(self.max_delay),
                if exercised {
                    ""
                } else {
                    "; NOT EXERCISED (need target, then stop YOLO)"
                }
            ),
        )
    }
}

pub fn detector_cadence(
    boxes: &Stream,
    keypoints: &Stream,
    window: (f64, f64),
    expected_hz: f64,
) -> Check {
    let name = "YOLO delivered fps";
    if boxes.count > 0 && keypoints.count > 0 {
        return Check::new(
            name,
            Status::Fail,
            format!(
                "both decoders delivered: Detection2DArray={} ArmorKeypointsArray={}",
                boxes.count, keypoints.count
            ),
        );
    }
    let live = if keypoints.count > 0 {
        keypoints
    } else {
        boxes
    };
    live.cadence(name, window, &Cadence::required(expected_hz, 0.2, 0.2))
}

pub fn percentile(sorted: &[f64], q: f64) -> f64 {
    let last = sorted.len().saturating_sub(1);
    sorted
        .get((q * last as f64) as usize)
        .copied()
        .unwrap_or(0.0)
}

pub fn latency_score(
    mut samples: Vec<f64>,
    states: usize,
    future_limit: f64,
    latency_limit: f64,
) -> Check {
    samples.sort_by(f64::total_cmp);
    let n = samples.len();
    let p95 = percentile(&samples, 0.95);
    Check::verdict(
        "capture->state latency",
        n >= 10
            && n as f64 >= 0.8 * states as f64
            && samples.first().is_some_and(|first| *first >= -future_limit)
            && p95 <= latency_limit,
        format!(
            "p95 {} s; paired {n}/{states} (tracker output receipt minus its input_stamp)",
            number(p95)
        ),
    )
}

pub fn is_drop_report(text: &str) -> bool {
    let text = text.to_ascii_lowercase();
    ["drop", "skip", "mismatch", "not publishing"]
        .iter()
        .any(|word| text.contains(word))
}

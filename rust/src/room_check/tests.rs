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

use super::*;

/// Messages at `hz` from t=100, each `age` old on arrival.
fn steady(count: usize, hz: f64, age: f64) -> Stream {
    let mut stream = Stream::default();
    for i in 0..count {
        let t = 100.0 + i as f64 / hz;
        stream.add(t, t, t - age, 0.5, 0.05);
    }
    stream
}

#[test]
fn percentiles() {
    let values: Vec<_> = (0..=100).map(f64::from).collect();
    assert_eq!(percentile(&values, 0.50), 50.0);
    assert_eq!(percentile(&values, 0.95), 95.0);
    assert_eq!(percentile(&values, 1.0), 100.0);
    assert_eq!(percentile(&[], 0.95), 0.0);
}

#[test]
fn healthy_cadence_and_missing_referee() {
    let stream = steady(900, 90.0, 0.01);
    let limits = Cadence::required(90.0, 0.2, 0.1);
    let check = stream.cadence("POSE", (100.0, 110.0), &limits);
    assert_eq!(check.status, Status::Pass);
    assert_eq!(stream.stamp_errors(), 0);
    let missing = Stream::default();
    assert_eq!(missing.availability("REF", false).status, Status::Skip);
    assert_eq!(missing.availability("REF", true).status, Status::Fail);
}

#[test]
fn disappearing_and_late_topics_fail() {
    let stream = steady(450, 90.0, 0.0);
    let limits = Cadence::required(90.0, 0.2, 0.1);
    for window in [(100.0, 110.0), (95.0, 105.0)] {
        let check = stream.cadence("POSE", window, &limits);
        assert_eq!(check.status, Status::Fail);
    }
    assert!(stream.gap(100.0, 110.0) > 5.0);
}

#[test]
fn stamp_failures() {
    let mut stream = Stream::default();
    stream.add(100.0, 1.0, 0.0, 0.5, 0.05);
    stream.add(101.0, 2.0, 102.0, 0.5, 0.05);
    stream.add(102.0, 3.0, 100.0, 0.5, 0.05);
    assert_eq!(stream.invalid, 1);
    assert_eq!(stream.future, 1);
    assert_eq!(stream.stale, 2);
    assert_eq!(stream.backwards, 1);
    assert_ne!(stream.stamp_errors(), 0);
}

#[test]
fn geometry_and_bad_beam_injection() {
    let scan = Scan {
        bins: 720,
        increment: 0.008726646,
        angle_min: -PI,
        angle_max: PI,
    };
    let mut geometry = Geometry::new(720);
    for _ in 0..10 {
        geometry.add(scan);
    }
    assert_eq!(geometry.score().status, Status::Pass);
    geometry.add(Scan { bins: 719, ..scan });
    assert_eq!((geometry.bad, geometry.changed), (1, 1));
    assert_eq!(geometry.score().status, Status::Fail);
    geometry.add(Scan {
        increment: f64::NAN,
        ..scan
    });
    assert_eq!(geometry.bad, 2);
}

#[test]
#[allow(clippy::approx_constant)]
fn transient_drift_returning_to_start_still_fails() {
    let mut drift = Drift::default();
    drift.add(1.0, 0.0, 0.0, 3.14);
    drift.add(6.0, 0.2, 0.0, -3.14);
    drift.add(11.0, 0.0, 0.0, 3.14);
    let check = drift.score("drift", 10.0, 0.03, 0.03, true);
    assert_eq!(check.status, Status::Fail);
    assert!((drift.path - 0.4).abs() <= 1e-6);
    assert!(drift.max_yaw < 0.01);
}

#[test]
fn short_and_invalid_drift_cannot_pass() {
    let mut drift = Drift::default();
    let score = |drift: &Drift, required| drift.score("drift", 10.0, 0.03, 0.03, required).status;
    assert_eq!(score(&drift, false), Status::Skip);
    drift.add(1.0, 0.0, 0.0, 0.0);
    drift.add(2.0, 0.0, 0.0, 0.0);
    assert_eq!(score(&drift, true), Status::Fail);
    drift.add(11.0, 0.0, 0.0, 0.0);
    assert_eq!(score(&drift, true), Status::Pass);
    drift.add(12.0, f64::NAN, 0.0, 0.0);
    assert_eq!(score(&drift, true), Status::Fail);
}

#[test]
fn stale_cv_needs_live_target_and_cutoff_evidence() {
    let mut cv = StaleCv::default();
    assert_eq!(cv.score(10.0).status, Status::Fail);
    cv.detection(1.0);
    cv.detection(1.1);
    cv.decision(1.15, true);
    cv.decision(1.8, false);
    cv.decision(1.9, false);
    assert_eq!(cv.score(3.0).status, Status::Pass);
    cv.decision(1.71, true);
    assert_eq!(cv.score(3.0).status, Status::Fail);
    let info = cv.score(3.0).diagnostic();
    assert_eq!(info.status, Status::Info);
    assert!(info.detail.starts_with("FAIL (diagnostic only): "));
}

#[test]
fn stale_cv_allows_the_decay_window_and_its_clear() {
    let mut cv = StaleCv::default();
    cv.detection(1.0);
    cv.detection(2.0);
    cv.decision(2.2, true);
    cv.decision(2.4, true);
    for wall in [2.55, 2.7, 2.725] {
        cv.decision(wall, false);
    }
    assert_eq!(cv.score(4.0).status, Status::Pass);
}

#[test]
fn logged_drop_reports() {
    assert!(is_drop_report("Message Filter dropping message"));
    assert!(is_drop_report("Scan gap 0.3s: a scan was skipped"));
    assert!(is_drop_report("Scan geometry mismatch"));
    assert!(!is_drop_report("SLAM ready"));
}

#[test]
fn latency_requires_coverage_and_meets_budget() {
    let status = |samples, states| latency_score(samples, states, 0.05, 0.2).status;
    assert_eq!(status(vec![], 0), Status::Fail);
    assert_eq!(status(vec![0.08; 20], 20), Status::Pass);
    assert_eq!(status(vec![0.3; 20], 20), Status::Fail);
    assert_eq!(status(vec![-0.1; 20], 20), Status::Fail);
    assert_eq!(status(vec![0.08; 20], 40), Status::Fail);
}

#[test]
fn detector_cadence_never_adds_the_two_decoders() {
    let (none, live) = (Stream::default(), steady(600, 60.0, 0.01));
    let status =
        |boxes, keypoints, end| detector_cadence(boxes, keypoints, (100.0, end), 60.0).status;
    assert_eq!(status(&live, &none, 110.0), Status::Pass);
    assert_eq!(status(&none, &live, 110.0), Status::Pass);
    assert_eq!(status(&live, &live, 110.0), Status::Fail);
    assert_eq!(status(&none, &none, 110.0), Status::Fail);
    assert_eq!(status(&none, &live, 120.0), Status::Fail);
}

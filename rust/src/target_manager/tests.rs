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
use std::f64::consts::FRAC_PI_2;

use super::*;
use TargetEvent::{Assign, Clear, None as Nothing, Refresh, Update};

fn params() -> ManagerParams {
    ManagerParams {
        tau_s: 0.30,
        assign_confidence: 0.60,
        clear_confidence: 0.40,
        drift_m: 0.100,
        horizon_s: 0.200,
        refresh_s: 0.200,
    }
}

fn manager() -> TargetManager {
    TargetManager::new(params()).unwrap()
}

fn model(t: f64, q: f64) -> ManagedModel {
    ManagedModel {
        state_s: t,
        detection_s: t,
        confidence: q,
        track_id: 42,
        center: [3.0, 0.0, 0.2],
        velocity: [0.0; 3],
        acceleration: [0.0; 3],
        panel: [0.0; 3],
        yaw: 0.0,
        yaw_rate: 0.0,
        yaw_rate_variance: 0.0,
        radius: [0.2, 0.3],
        z_offset: [0.05, -0.05],
        variance: [0.0; 6],
        selected: true,
        reset: false,
        usable: true,
    }
}

fn strong() -> ManagedModel {
    model(1.0, 0.8)
}

fn holding() -> TargetManager {
    let mut manager = manager();
    assert_eq!(manager.consume(strong(), 1.0), Assign);
    manager
}

#[test]
fn rejects_invalid_configuration() {
    for tau_s in [0.0, -1.0, f64::INFINITY, f64::NAN] {
        assert!(TargetManager::new(ManagerParams { tau_s, ..params() }).is_err());
    }
    for (assign_confidence, clear_confidence) in [(0.4, 0.4), (0.3, 0.4), (1.1, 0.4), (0.6, -0.1)] {
        assert!(TargetManager::new(ManagerParams {
            assign_confidence,
            clear_confidence,
            ..params()
        })
        .is_err());
    }
}

#[test]
fn hysteresis_boundary_has_no_dwell_or_update_count() {
    let mut manager = manager();
    assert_eq!(manager.consume(model(1.0, 0.59), 1.0), Nothing);
    assert_eq!(manager.consume(model(1.0, 0.60), 1.0), Assign);
    assert_eq!(manager.consume(model(1.0, 0.5), 1.0), Nothing);
    assert!(manager.assigned());
    assert_eq!(manager.consume(model(1.0, 0.4), 1.0), Clear);
    assert!(!manager.assigned());
    assert_eq!(manager.consume(model(1.0, 0.5), 1.0), Nothing);
    assert_eq!(manager.consume(model(1.0, 0.6), 1.0), Assign);
}

#[test]
fn stopped_input_decays_and_never_refreshes() {
    let mut manager = holding();
    assert_eq!(manager.tick(1.2), Nothing);
    assert_eq!(manager.tick(1.205), Nothing);
    assert_eq!(manager.tick(1.210), Clear);
    assert_eq!(manager.released_track(), 42);
    assert_eq!(manager.tick(1.8), Nothing);
}

#[test]
fn repeated_old_evidence_cannot_restore_confidence() {
    let mut manager = holding();
    assert_eq!(manager.consume(strong(), 1.210), Clear);
    assert_eq!(manager.consume(strong(), 1.22), Nothing);
}

#[test]
fn new_evidence_allows_five_hz_refresh_at_original_state_time() {
    let mut manager = holding();
    assert_eq!(manager.consume(model(1.199, 0.8), 1.199), Nothing);
    assert_eq!(manager.consume(model(1.201, 0.8), 1.201), Refresh);
    assert_eq!(manager.tick(1.402), Nothing);
}

#[test]
fn switch_clears_weak_replacement_or_immediately_assigns_strong_one() {
    for strong in [false, true] {
        let mut manager = holding();
        let mut next = model(1.01, if strong { 0.8 } else { 0.5 });
        next.track_id = 99;
        let expected = if strong { Assign } else { Clear };
        assert_eq!(manager.consume(next, 1.01), expected);
        assert_eq!(manager.assigned(), strong);
        assert_eq!(manager.tick(1.015), Nothing);
    }
}

#[test]
fn reset_and_retirement_are_explicit_loss_events() {
    for retired in [false, true] {
        let mut manager = holding();
        let mut next = model(1.01, 0.5);
        next.reset = !retired;
        next.selected = !retired;
        assert_eq!(manager.consume(next, 1.01), Clear);
    }
}

#[test]
fn confident_reset_reassigns_only_once() {
    let mut manager = holding();
    let mut next = model(1.01, 0.8);
    next.reset = true;
    assert_eq!(manager.consume(next, 1.01), Assign);
    assert!(manager.clear_before_assign());
    assert_eq!(manager.tick(1.015), Nothing);
}

#[test]
fn invalid_numbers_clear_but_large_finite_variance_is_allowed() {
    let mut valid = strong();
    valid.variance = [1e12; 6];
    let mut manager = manager();
    assert_eq!(manager.consume(valid, 1.0), Assign);
    let breakages: [fn(&mut ManagedModel); 16] = [
        |m| m.center[0] = f64::NAN,
        |m| m.velocity[1] = f64::INFINITY,
        |m| m.acceleration[2] = f64::NAN,
        |m| m.variance[5] = -1.0,
        |m| m.yaw_rate_variance = f64::NAN,
        |m| m.confidence = f64::NAN,
        |m| m.yaw = f64::INFINITY,
        |m| m.panel[0] = f64::NAN,
        |m| m.yaw_rate = f64::INFINITY,
        |m| m.radius[1] = f64::NAN,
        |m| m.z_offset[0] = f64::INFINITY,
        |m| m.variance[0] = f64::NAN,
        |m| m.yaw_rate_variance = -1.0,
        |m| m.state_s = f64::NAN,
        |m| m.detection_s = f64::INFINITY,
        |m| m.usable = false,
    ];
    for (i, damage) in breakages.iter().enumerate() {
        manager.consume(strong(), 1.0);
        let mut bad = strong();
        damage(&mut bad);
        assert_eq!(manager.consume(bad, 1.0), Clear, "breakage {i}");
    }
}

#[test]
fn common_time_prediction_uses_constant_acceleration_and_rigid_spin() {
    let mut a = strong();
    a.velocity = [1.0, -2.0, 0.0];
    a.acceleration = [2.0, 1.0, 0.0];
    a.yaw_rate = 3.0;
    let mut b = a;
    b.state_s += 0.1;
    b.detection_s = b.state_s;
    for i in 0..3 {
        b.center[i] += a.velocity[i] * 0.1 + 0.5 * a.acceleration[i] * 0.01;
        b.velocity[i] += a.acceleration[i] * 0.1;
    }
    b.yaw += 0.3;
    assert!(model_drift(&a, &b, 1.2, 0.2).abs() <= 1e-12);
}

#[test]
fn relabeled_panels_preserve_identity_and_alternating_geometry() {
    let a = strong();
    let mut b = a;
    b.yaw += FRAC_PI_2;
    b.radius.swap(0, 1);
    b.z_offset.swap(0, 1);
    assert!(model_drift(&a, &b, 1.0, 0.2).abs() <= 1e-12);
    assert_eq!(holding().consume(b, 1.0), Nothing);
}

#[test]
fn drift_threshold_and_emitted_baseline() {
    let mut manager = holding();
    let mut a = strong();
    a.center[2] += 0.08;
    assert_eq!(manager.consume(a, 1.01), Nothing);
    a.center[2] += 0.03;
    assert_eq!(manager.consume(a, 1.02), Update);
    a.center[2] += 0.08;
    assert_eq!(manager.consume(a, 1.03), Nothing);
}

#[test]
fn horizon_catches_velocity_acceleration_and_spin_disagreement() {
    let changes: [fn(&mut ManagedModel); 3] = [
        |m| m.velocity[0] = 0.51,
        |m| m.acceleration[1] = 5.1,
        |m| m.yaw_rate = 2.6,
    ];
    for change in changes {
        let mut b = strong();
        change(&mut b);
        assert_eq!(holding().consume(b, 1.0), Update);
    }
}

#[test]
fn backward_clock_clears_and_future_or_unusable_models_cannot_assign() {
    let mut manager = holding();
    assert_eq!(manager.tick(0.9), Clear);
    assert_eq!(manager.consume(strong(), 0.95), Nothing);
    let mut unusable = strong();
    unusable.usable = false;
    assert_eq!(manager.consume(unusable, 1.0), Nothing);
}

#[test]
fn reset_with_future_model_or_backward_clock_still_delivers_clear() {
    for backward in [false, true] {
        let mut manager = holding();
        let mut next = model(if backward { 0.9 } else { 1.1 }, 0.8);
        next.reset = true;
        assert_eq!(
            manager.consume(next, if backward { 0.9 } else { 1.0 }),
            Clear
        );
        assert!(!manager.assigned());
    }
}

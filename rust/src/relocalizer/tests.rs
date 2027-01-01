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

type Sent = Option<RelocalizeCommand>;

fn decide(rel: &mut Relocalizer, t: f64, x: f64, y: f64, var_xy: f64, now: f64) -> Sent {
    decide_yaw(rel, (t, x, y), var_xy, now, (0.0, 0.0))
}

fn decide_yaw(
    rel: &mut Relocalizer,
    (t, x, y): (f64, f64, f64),
    var_xy: f64,
    now: f64,
    (yaw, yaw_var): (f64, f64),
) -> Sent {
    let fix = Fix {
        t,
        x,
        y,
        var_xy,
        yaw,
        yaw_var,
    };
    rel.decide(&fix, now)
}

/// Drives along x at `vx` from 0 s to `t_end`.
fn drive(rel: &mut Relocalizer, vx: f64, t_end: f64) {
    let mut t = 0.0;
    while t <= t_end + 1e-9 {
        rel.add_odom(t, vx * t, 0.0, vx, 0.0);
        t += 0.01;
    }
}

#[track_caller]
fn near(a: f64, b: f64, tolerance: f64) {
    assert!((a - b).abs() <= tolerance, "{a} is not {b}");
}

#[track_caller]
fn approx(a: f64, b: f64) {
    near(a, b, (1e-6 * b.abs()).max(1e-12));
}

#[test]
fn still_offset_sends_localization_pose() {
    let mut rel = Relocalizer::default();
    drive(&mut rel, 0.0, 0.5);
    let out = decide(&mut rel, 0.4, 0.10, 0.0, 1e-6, 0.5).unwrap();
    approx(out.x, 0.10);
    approx(out.y, 0.0);
    approx(out.error_m, 0.10);
    approx(out.apply_t, 0.5 + 0.005 + 0.002);
}

#[test]
fn moving_offset_lands_where_the_mcb_will_be() {
    let mut rel = Relocalizer::new(Params {
        latency_std_s: 0.001,
        ..Params::default()
    });
    drive(&mut rel, 2.0, 0.5);
    let out = decide(&mut rel, 0.4, 2.0 * 0.4 + 0.1, 0.0, 1e-6, 0.52).unwrap();
    approx(out.x, 2.0 * out.apply_t + 0.1);
}

#[test]
fn small_or_uncertain_offsets_are_not_sent() {
    let mut rel = Relocalizer::default();
    drive(&mut rel, 0.0, 0.5);
    assert!(decide(&mut rel, 0.4, 0.04, 0.0, 1e-6, 0.5).is_none());
    assert!(decide(&mut rel, 0.4, 0.60, 0.0, 0.16 * 0.16, 0.5).is_none());
    assert!(decide(&mut rel, 0.4, 0.055, 0.0, 0.019 * 0.019, 0.5).is_none());
}

#[test]
fn speed_adds_extrapolation_uncertainty() {
    let mut rel = Relocalizer::new(Params {
        latency_std_s: 0.003,
        max_std_m: 0.02,
        ..Params::default()
    });
    drive(&mut rel, 8.0, 0.5);
    assert!(decide(&mut rel, 0.4, 8.0 * 0.4 + 0.2, 0.0, 1e-6, 0.5).is_none());
}

#[test]
fn hold_off_after_a_send() {
    let mut rel = Relocalizer::new(Params {
        hold_off_s: 0.3,
        resend_count: 0,
        ..Params::default()
    });
    drive(&mut rel, 0.0, 1.0);
    assert!(decide(&mut rel, 0.4, 0.1, 0.0, 1e-6, 0.5).is_some());
    assert!(decide(&mut rel, 0.6, 0.1, 0.0, 1e-6, 0.7).is_none());
    assert!(decide(&mut rel, 0.8, 0.1, 0.0, 1e-6, 0.85).is_none());
    assert!(decide(&mut rel, 0.8, 0.2, 0.0, 1e-6, 0.85).is_some());
}

#[test]
fn unchanged_offset_does_not_repeat_while_raw_keeps_moving() {
    let mut rel = Relocalizer::new(Params {
        resend_count: 0,
        ..Params::default()
    });
    rel.add_odom(0.0, 0.0, 0.0, 1.0, 0.0);
    rel.add_odom(0.1, 0.1, 0.0, 1.0, 0.0);
    assert!(decide(&mut rel, 0.1, 0.3, -0.1, 1e-6, 0.1).is_some());
    for i in 2..=100 {
        let t = f64::from(i) * 0.1;
        rel.add_odom(t, t, 0.0, 1.0, 0.0);
        assert!(decide(&mut rel, t, t + 0.2, -0.1, 1e-6, t).is_none());
    }
    let next = decide(&mut rel, 10.0, 10.3, -0.1, 1e-6, 10.0).unwrap();
    near(next.error_m, 0.1, 1e-12);
    near(next.x, 10.307, 1e-12);
    near(next.y, -0.1, 1e-12);
}

#[test]
fn return_to_raw_coordinates_is_a_new_navigation_correction() {
    let mut rel = Relocalizer::default();
    rel.add_odom(0.0, 0.0, 0.0, 0.0, 0.0);
    assert!(decide(&mut rel, 0.0, 0.2, 0.0, 1e-6, 0.0).is_some());
    rel.add_odom(1.0, 0.0, 0.0, 0.0, 0.0);
    let reset = decide(&mut rel, 1.0, 0.0, 0.0, 1e-6, 1.0).unwrap();
    assert_eq!(reset.x, 0.0);
    rel.add_odom(2.0, 0.0, 0.0, 0.0, 0.0);
    assert!(decide(&mut rel, 2.0, 0.0, 0.0, 1e-6, 2.0).is_some());
}

#[test]
fn clock_reset_and_raw_discontinuity_forget_the_sent_offset() {
    let mut rel = Relocalizer::default();
    rel.add_odom(10.0, -3.53, 0.0, 0.0, 0.0);
    assert!(decide(&mut rel, 10.0, -3.33, 0.0, 1e-6, 10.0).is_some());
    rel.add_odom(10.01, 3.53, 0.0, 0.0, 0.0);
    assert!(rel.odom_at(10.005).is_none());
    assert!(decide(&mut rel, 10.01, 3.73, 0.0, 1e-6, 10.01).is_some());
    rel.add_odom(0.0, 3.53, 0.0, 0.0, 0.0);
    assert!(decide(&mut rel, 0.0, 3.73, 0.0, 1e-6, 0.0).is_some());
}

#[test]
fn both_team_starts_recover_after_first_frame_is_lost() {
    for start in [-3.53, 3.53] {
        let mut rel = Relocalizer::default();
        rel.add_odom(1.0, 0.0, 0.0, 0.2, 0.0);
        let lost = decide(&mut rel, 1.0, start, 0.0, 1e-6, 1.0).unwrap();
        near(lost.x, start + 0.0014, 1e-12);
        let mut mcb_nav = 0.0f64;
        let mut received = 0;
        for i in 1..=5 {
            let t = 1.0 + f64::from(i) * 0.4;
            let raw = (t - 1.0) * 0.2;
            rel.add_odom(t, raw, 0.0, 0.2, 0.0);
            if let Some(retry) = decide(&mut rel, t, raw + start, 0.0, 1e-6, t) {
                received += 1;
                mcb_nav = retry.x;
                near(mcb_nav - raw, start + 0.0014, 1e-12);
            }
        }
        assert_eq!(received, 3);
        assert!(mcb_nav.abs() > 3.0);
    }
}

/// m^2: rf2o's variance plus ekf.yaml's process noise since the last scan fix.
fn ekf_variance(since_scan_s: f64) -> f64 {
    0.0004 + 0.08 * since_scan_s
}

#[test]
fn steady_ekf_gets_the_field_start_and_its_retries_to_a_parked_mcb() {
    const SCAN: f64 = 1.0 / 11.2;
    const FILTER: f64 = 1.0 / 30.0;
    for phase in 0..20 {
        let mut rel = Relocalizer::default();
        let mut sent = 0;
        for i in 0..150 {
            let t = 1.0 + f64::from(i) * FILTER;
            rel.add_odom(t, 0.0, 0.0, 0.0, 0.0);
            let since_scan = (t + f64::from(phase) * SCAN / 20.0) % SCAN + FILTER;
            if let Some(out) = decide(&mut rel, t, -5.25, -3.0, ekf_variance(since_scan), t) {
                sent += 1;
                near(out.x, -5.25, 1e-9);
                near(out.y, -3.0, 1e-9);
                assert!(t < 3.0);
            }
        }
        assert_eq!(sent, 4, "phase {phase}");
    }
}

#[test]
fn ekf_without_scan_fixes_is_rejected() {
    let mut rel = Relocalizer::default();
    rel.add_odom(1.0, 0.0, 0.0, 0.0, 0.0);
    assert!(decide(&mut rel, 1.0, -5.25, -3.0, ekf_variance(0.30), 1.0).is_none());
    assert!(decide(&mut rel, 1.0, -5.25, -3.0, ekf_variance(0.21), 1.0).is_some());
}

#[test]
fn retry_still_requires_confident_fresh_localization() {
    let mut rel = Relocalizer::default();
    rel.add_odom(1.0, 0.0, 0.0, 0.0, 0.0);
    assert!(decide(&mut rel, 1.0, -3.53, 0.0, 1e-6, 1.0).is_some());
    rel.add_odom(2.0, 0.0, 0.0, 0.0, 0.0);
    assert!(decide(&mut rel, 2.0, -3.53, 0.0, 0.03, 2.0).is_none());
    assert!(decide(&mut rel, 0.0, -3.53, 0.0, 1e-6, 2.0).is_none());
    assert!(decide(&mut rel, 2.0, -3.53, 0.0, 1e-6, 2.0).is_some());
}

#[test]
fn localization_stamp_outside_odom_history() {
    let mut rel = Relocalizer::default();
    drive(&mut rel, 0.0, 2.0);
    assert!(decide(&mut rel, 0.5, 0.1, 0.0, 1e-6, 2.0).is_none());
    assert!(decide(&mut rel, 2.3, 0.1, 0.0, 1e-6, 2.3).is_none());
    assert!(decide(&mut rel, 2.05, 0.1, 0.0, 1e-6, 2.05).is_some());
}

#[test]
fn interpolates_between_odom_samples() {
    let mut rel = Relocalizer::default();
    rel.add_odom(0.0, 0.0, 0.0, 0.0, 0.0);
    rel.add_odom(0.1, 0.1, 0.2, 0.0, 0.0);
    let at = rel.odom_at(0.025).unwrap();
    approx(at.0, 0.025);
    approx(at.1, 0.05);
    rel.add_odom(0.05, 0.0, 0.0, 0.0, 0.0);
    assert_eq!(rel.odom_at(0.05), Some((0.0, 0.0)));
    assert_eq!(rel.odom.len(), 1);
}

#[test]
fn send_start_stamp_does_not_add_the_inbound_uart_leg_again() {
    let mut rel = Relocalizer::new(Params {
        uart_latency_s: 0.020,
        mcb_read_delay_s: 0.007,
        latency_std_s: 0.001,
        ..Params::default()
    });
    rel.add_odom(0.4, 1.2, -1.6, 3.0, -4.0);
    rel.add_odom(0.5, 1.5, -2.0, 3.0, -4.0);
    let out = decide(&mut rel, 0.4, 1.5, -1.8, 1e-6, 0.53).unwrap();
    near(out.apply_t, 0.557, 1e-12);
    near(out.x, 1.971, 1e-12);
    near(out.y, -2.428, 1e-12);
}

fn absolute_params() -> Params {
    Params {
        absolute_policy: true,
        max_std_m: 0.35,
        n_sigma: 0.5,
        error_threshold_m: 0.1,
        ..Params::default()
    }
}

fn absolute(params: Params, x: f64, y: f64) -> Relocalizer {
    let mut rel = Relocalizer::new(params);
    rel.set_start(x, y);
    rel
}

fn parked(rel: &mut Relocalizer, t: f64) {
    rel.add_odom(t, 0.0, 0.0, 0.0, 0.0);
}

#[test]
fn startup_needs_stable_fresh_samples_and_retries_at_zero_offset() {
    let mut rel = absolute(absolute_params(), 0.0, 0.0);
    parked(&mut rel, 1.0);
    assert!(decide(&mut rel, 1.0, 0.0, 0.0, 0.04, 1.0).is_none());
    parked(&mut rel, 1.11);
    assert!(decide(&mut rel, 1.11, 0.0, 0.0, 0.04, 1.11).is_some());
    assert!(decide(&mut rel, 1.11, 0.0, 0.0, 0.04, 1.5).is_none());
    parked(&mut rel, 1.5);
    assert!(decide(&mut rel, 1.5, 0.0, 0.0, 0.04, 1.5).is_some());
}

#[test]
fn ack_stops_retries_but_not_refresh() {
    let mut rel = absolute(absolute_params(), 0.0, 0.0);
    rel.acknowledge(1.0);
    parked(&mut rel, 1.0);
    assert!(decide(&mut rel, 1.0, 0.0, 0.0, 0.04, 1.0).is_none());
    parked(&mut rel, 1.11);
    assert!(decide(&mut rel, 1.11, 0.0, 0.0, 0.04, 1.11).is_some());
    rel.acknowledge(1.0);
    parked(&mut rel, 1.5);
    assert!(decide(&mut rel, 1.5, 0.0, 0.0, 0.04, 1.5).is_some());
    rel.acknowledge(1.6);
    parked(&mut rel, 1.9);
    assert!(decide(&mut rel, 1.9, 0.0, 0.0, 0.04, 1.9).is_none());
    parked(&mut rel, 2.51);
    assert!(decide(&mut rel, 2.51, 0.0, 0.0, 0.04, 2.51).is_some());
}

#[test]
fn rotation_applies_to_prediction_and_firmware_holds_only_translation() {
    let params = Params {
        startup_span_s: 0.0,
        ..absolute_params()
    };
    let mut rel = absolute(params, 5.0, -3.0);
    let yaw = (FRAC_PI_2, 0.0);
    rel.add_odom(1.0, 0.0, 0.0, 1.0, 0.0);
    assert!(decide_yaw(&mut rel, (1.0, 5.0, -3.0), 0.04, 1.0, yaw).is_none());
    rel.add_odom(1.1, 0.1, 0.0, 1.0, 0.0);
    let out = decide_yaw(&mut rel, (1.01, 5.0, -2.99), 0.04, 1.1, yaw).unwrap();
    near(out.x, 5.0, 1e-9);
    near(out.y, -2.893, 1e-9);
    assert!(rel.navigation_at(1.1).is_none());
    rel.add_odom(1.2, 0.2, 0.0, 1.0, 0.0);
    let held = rel.navigation_at(1.2).unwrap();
    near(held.0, 5.093, 1e-9);
    near(held.1, -2.893, 1e-9);
}

#[test]
fn rejects_invalid_stale_uncertain_and_jumping_poses_and_limits_steps() {
    let mut rel = absolute(absolute_params(), 5.0, -3.0);
    parked(&mut rel, 1.0);
    assert!(decide(&mut rel, 1.0, 5.0, -3.0, 0.04, 1.0).is_none());
    parked(&mut rel, 1.11);
    assert!(decide(&mut rel, 1.11, 5.0, -3.0, 0.04, 1.11).is_some());
    parked(&mut rel, 2.0);
    assert!(decide(&mut rel, 1.5, 5.0, -3.0, 0.04, 2.0).is_none());
    assert!(decide(&mut rel, 2.0, 5.0, -3.0, -0.01, 2.0).is_none());
    assert!(decide(&mut rel, 2.0, 5.0, -3.0, 0.36 * 0.36, 2.0).is_none());
    assert!(decide(&mut rel, 2.0, 7.0, -3.0, 0.04, 2.0).is_none());
    let step = decide(&mut rel, 2.0, 5.8, -3.0, 0.04, 2.0).unwrap();
    near(step.x, 5.3, 1e-9);
    near(step.error_m, 0.8, 1e-9);
}

#[test]
fn bad_covariance_does_not_bootstrap_and_yaw_uncertainty_counts() {
    let mut rel = absolute(absolute_params(), 5.0, -3.0);
    rel.add_odom(1.0, 0.0, 0.0, 4.0, 0.0);
    assert!(decide(&mut rel, 1.0, 5.0, -3.0, f64::NAN, 1.0).is_none());
    assert!(decide(&mut rel, 1.0, 5.0, -3.0, 0.04, 1.0).is_none());
    rel.add_odom(1.11, 0.44, 0.0, 4.0, 0.0);
    assert!(decide_yaw(&mut rel, (1.0, 5.0, -3.0), 0.04, 1.11, (0.0, 4.0)).is_none());
    assert!(decide(&mut rel, 1.11, 5.44, -3.0, 0.04, 1.11).is_none());
    rel.add_odom(1.22, 0.88, 0.0, 4.0, 0.0);
    assert!(decide(&mut rel, 1.22, 5.88, -3.0, 0.04, 1.22).is_some());
}

#[test]
fn refresh_does_not_require_a_changed_offset_and_still_rejects_stale_data() {
    let params = Params {
        resend_count: 0,
        ..absolute_params()
    };
    let mut rel = absolute(params, 5.0, -3.0);
    parked(&mut rel, 1.0);
    assert!(decide(&mut rel, 1.0, 5.0, -3.0, 0.04, 1.0).is_none());
    parked(&mut rel, 1.11);
    assert!(decide(&mut rel, 1.11, 5.0, -3.0, 0.04, 1.11).is_some());
    parked(&mut rel, 1.6);
    assert!(decide(&mut rel, 1.6, 5.0, -3.0, 0.04, 1.6).is_none());
    parked(&mut rel, 2.2);
    assert!(decide(&mut rel, 1.6, 5.0, -3.0, 0.04, 2.2).is_none());
    assert!(decide(&mut rel, 2.2, 5.0, -3.0, 0.04, 2.2).is_some());
}

#[test]
fn startup_rejects_wrong_field_basin_even_with_small_covariance() {
    let mut rel = Relocalizer::new(absolute_params());
    parked(&mut rel, 1.0);
    assert!(decide(&mut rel, 1.0, 3.4, -5.0, 0.04, 1.0).is_none());
    rel.set_start(-5.25, -3.0);
    parked(&mut rel, 1.2);
    assert!(decide(&mut rel, 1.2, 3.4, -5.0, 0.04, 1.2).is_none());
    parked(&mut rel, 1.4);
    assert!(decide(&mut rel, 1.4, -5.25, -3.0, 0.04, 1.4).is_none());
    parked(&mut rel, 1.6);
    assert!(decide(&mut rel, 1.6, -5.25, -3.0, 0.04, 1.6).is_some());
}

fn recovery_params() -> Params {
    Params {
        recover_after_reboot: true,
        ..absolute_params()
    }
}

struct Robot {
    rel: Relocalizer,
    t: f64,
    raw: (f64, f64),
    map: (f64, f64),
    sent: (f64, f64),
}

impl Robot {
    fn new(params: Params) -> Self {
        Self {
            rel: absolute(params, -5.25, -3.0),
            t: 1.0,
            raw: (0.0, 0.0),
            map: (-5.25, -3.0),
            sent: (0.0, 0.0),
        }
    }

    /// Returns how many commands were sent.
    fn run(&mut self, seconds: f64, vx: f64) -> u32 {
        self.run_off(seconds, vx, (0.0, 0.0))
    }

    /// `off` is the error in the localization fixes.
    fn run_off(&mut self, seconds: f64, vx: f64, off: (f64, f64)) -> u32 {
        let mut sent = 0;
        for i in 0..(seconds * 100.0).round() as u32 {
            self.t += 0.01;
            self.raw.0 += vx * 0.01;
            self.map.0 += vx * 0.01;
            self.rel.add_odom(self.t, self.raw.0, self.raw.1, vx, 0.0);
            if i % 4 == 0 {
                let (x, y) = (self.map.0 + off.0, self.map.1 + off.1);
                if let Some(out) = decide(&mut self.rel, self.t, x, y, 0.04, self.t) {
                    sent += 1;
                    self.sent = (out.x, out.y);
                }
            }
        }
        sent
    }

    /// Four seconds without odometry, rolling `coast_x`.
    fn reboot(&mut self, coast_x: f64) {
        self.t += 4.0;
        self.map.0 += coast_x;
        self.raw = (0.0, 0.0);
    }
}

#[test]
fn reboot_away_from_the_start_gets_its_position_back() {
    let mut robot = Robot::new(recovery_params());
    assert!(robot.run(3.7, 1.0) > 0);
    assert!(robot.run(1.0, 0.0) > 0);
    robot.reboot(0.0);
    assert!(robot.run(30.0, 0.0) > 0);
    near(robot.sent.0, robot.map.0, 1e-6);
    near(robot.sent.1, robot.map.1, 1e-6);
    let held = robot.rel.navigation_at(robot.t).unwrap();
    near(held.0, robot.map.0, 1e-6);
}

#[test]
fn reboot_recovery_is_off_by_default() {
    let mut robot = Robot::new(absolute_params());
    assert!(robot.run(3.7, 1.0) > 0);
    robot.reboot(0.0);
    assert_eq!(robot.run(30.0, 0.0), 0);
}

#[test]
fn reboot_recovery_off_leaves_only_the_team_start_gate() {
    let mut robot = Robot::new(absolute_params());
    assert!(robot.run(3.7, 1.0) > 0);
    robot.raw.0 += 3.0;
    robot.map.0 += 3.0;
    robot.rel.set_start(0.0, 0.0);
    assert_eq!(robot.run(5.0, 0.0), 0);
    robot.rel.set_start(-5.25, -3.0);
    robot.reboot(0.0);
    assert_eq!(robot.run(5.0, 0.0), 0);
    robot.map.0 = -5.25;
    assert!(robot.run(1.0, 0.0) > 0);
    near(robot.sent.0, robot.map.0, 1e-6);
}

#[test]
fn wrong_fix_after_the_reboot_is_rejected() {
    let mut robot = Robot::new(recovery_params());
    assert!(robot.run(3.7, 1.0) > 0);
    assert!(robot.run(1.0, 0.0) > 0);
    robot.reboot(0.0);
    assert_eq!(robot.run_off(10.0, 0.0, (2.5, 0.0)), 0);
    assert!(robot.run(1.0, 0.0) > 0);
}

#[test]
fn fix_half_a_metre_off_is_rejected_until_it_improves() {
    for off in [0.91, 0.58] {
        let mut robot = Robot::new(recovery_params());
        assert!(robot.run(3.7, 1.0) > 0);
        assert!(robot.run(1.0, 0.0) > 0);
        robot.reboot(0.0);
        assert_eq!(robot.run_off(10.0, 0.0, (off, 0.0)), 0, "{off}");
        assert!(robot.run_off(1.0, 0.0, (0.3, 0.0)) > 0, "{off}");
        near(robot.sent.0, robot.map.0 + 0.3, 1e-6);
    }
}

#[test]
fn wrong_first_fix_is_still_rejected_whatever_the_odometry_does() {
    let mut robot = Robot::new(recovery_params());
    assert_eq!(robot.run_off(3.7, 1.0, (6.0, -2.0)), 0);
    robot.reboot(0.0);
    assert_eq!(robot.run_off(10.0, 0.0, (6.0, -2.0)), 0);
}

#[test]
fn coasting_widens_the_gate_only_by_the_last_speed() {
    let params = Params {
        max_reboot_error_m: 1.0,
        reboot_coast_s: 0.5,
        ..recovery_params()
    };
    let mut parked = Robot::new(params.clone());
    assert!(parked.run(3.7, 1.0) > 0);
    assert!(parked.run(1.0, 0.0) > 0);
    parked.reboot(1.5);
    assert_eq!(parked.run(5.0, 0.0), 0);
    let mut moving = Robot::new(params);
    assert!(moving.run(2.0, 2.0) > 0);
    moving.reboot(1.5);
    assert!(moving.run(5.0, 0.0) > 0);
    let mut unwidened = Robot::new(recovery_params());
    assert!(unwidened.run(2.0, 2.0) > 0);
    unwidened.reboot(1.5);
    assert_eq!(unwidened.run(5.0, 0.0), 0);
}

#[test]
fn survives_repeated_reboots_and_the_pico_keeping_its_count() {
    let mut robot = Robot::new(recovery_params());
    assert!(robot.run(3.7, 1.0) > 0);
    assert!(robot.run(1.0, 0.0) > 0);
    robot.reboot(0.0);
    assert_eq!(robot.run(0.05, 0.0), 0);
    robot.raw.0 = 3.7;
    assert!(robot.run(2.0, 0.0) > 0);
    assert!(robot.run(3.0, 1.0) > 0);
    robot.reboot(0.0);
    assert_eq!(robot.run_off(2.0, 1.0, (5.0, 0.0)), 0);
    robot.reboot(0.0);
    assert!(robot.run(2.0, 0.0) > 0);
    near(robot.sent.0, robot.map.0, 1e-6);
}

#[test]
fn pods_catching_up_keep_the_old_origin() {
    let mut robot = Robot::new(recovery_params());
    assert!(robot.run(3.7, 1.0) > 0);
    robot.reboot(0.0);
    assert!(robot.run(2.0, 0.0) > 0);
    robot.t += 1.0;
    robot.raw.0 += 3.0;
    robot.map.0 += 3.0;
    assert!(robot.run(2.0, 0.0) > 0);
    near(robot.sent.0, robot.map.0, 1e-6);
}

#[test]
fn robot_carried_back_to_its_start_is_still_accepted() {
    let mut robot = Robot::new(recovery_params());
    assert!(robot.run(3.7, 1.0) > 0);
    robot.reboot(0.0);
    robot.map.0 = -5.25;
    assert!(robot.run(2.0, 0.0) > 0);
}

#[test]
fn clock_reset_forgets_the_last_position() {
    let mut robot = Robot::new(recovery_params());
    assert!(robot.run(3.7, 1.0) > 0);
    robot.t = 0.0;
    robot.raw.0 = 0.0;
    assert_eq!(robot.run(5.0, 0.0), 0);
}

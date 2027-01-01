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

use nalgebra::Vector2;

use super::*;
use crate::cpp_random::{Mt19937, Normal};

const RX: f64 = 0.30;
const RY: f64 = 0.24;
const NOISE_M: f64 = 0.03;
const DT: f64 = 1.0 / 60.0;
const STAGGER_M: f64 = 0.09;

type V3 = Vector3<f64>;

fn v(x: f64, y: f64, z: f64) -> V3 {
    V3::new(x, y, z)
}

fn camera() -> V3 {
    v(0.0, 0.0, 0.4)
}

fn iso(var: f64) -> Matrix3<f64> {
    Matrix3::from_diagonal_element(var)
}

fn steps(seconds: f64) -> usize {
    (seconds / DT) as usize
}

fn sighting(panel: V3, t: f64, var: f64) -> Sighting {
    Sighting::new(panel, camera(), t, iso(var))
}

fn ekf_params(radius: f64) -> EkfParams {
    EkfParams {
        radius,
        q_accel: 2.0,
        q_yaw_accel: 5.0,
        q_radius: 0.02,
        ..EkfParams::default()
    }
}

fn tracker_params() -> TrackerParams {
    TrackerParams {
        ekf: ekf_params(0.27),
        ..TrackerParams::default()
    }
}

fn head_on(radius: f64) -> ArmorEkf {
    ArmorEkf::new(&sighting(v(2.7, 0.0, 0.3), 0.0, 1e-4), &ekf_params(radius))
}

fn true_panels(centre: V3, yaw: f64, stagger: f64) -> [(V3, f64); 4] {
    std::array::from_fn(|k| {
        let yaw = yaw + k as f64 * PI / 2.0;
        let (r, dz) = if k % 2 == 0 {
            (RX, stagger / 2.0)
        } else {
            (RY, -stagger / 2.0)
        };
        let out = v(yaw.cos(), yaw.sin(), 0.0);
        (centre + r * out + v(0.0, 0.0, dz), yaw)
    })
}

fn cos_view(pos: &V3, yaw: f64) -> f64 {
    let to_camera = camera() - pos;
    (yaw.cos() * to_camera.x + yaw.sin() * to_camera.y) / to_camera.xy().norm()
}

fn in_view(pos: &V3, yaw: f64) -> bool {
    cos_view(pos, yaw) > (75.0 * PI / 180.0).cos()
}

fn seen_staggered(centre: V3, yaw: f64, stagger: f64) -> Option<V3> {
    true_panels(centre, yaw, stagger)
        .into_iter()
        .filter(|(pos, yaw)| in_view(pos, *yaw))
        .reduce(|best, next| {
            if cos_view(&next.0, next.1) > cos_view(&best.0, best.1) {
                next
            } else {
                best
            }
        })
        .map(|(pos, _)| pos)
}

fn seen_panel(centre: V3, yaw: f64) -> Option<V3> {
    seen_staggered(centre, yaw, 0.0)
}

fn noise(rng: &mut Mt19937, std: f64) -> V3 {
    let mut n = Normal::new(std);
    let x = n.sample(rng);
    let y = n.sample(rng);
    let z = n.sample(rng);
    v(x, y, z)
}

trait Filter: Sized {
    fn start(seen: &Sighting) -> Self;
    fn advance(&mut self, seen: &Sighting) -> StepResult;
    fn ekf(&self) -> &ArmorEkf;

    fn feed(filter: &mut Option<Self>, seen: &Sighting) {
        match filter {
            Some(filter) => {
                filter.advance(seen);
            }
            None => *filter = Some(Self::start(seen)),
        }
    }
}

impl Filter for ArmorEkf {
    fn start(seen: &Sighting) -> Self {
        Self::new(seen, &ekf_params(0.27))
    }

    fn advance(&mut self, seen: &Sighting) -> StepResult {
        self.step(seen, &Gate::default())
    }

    fn ekf(&self) -> &ArmorEkf {
        self
    }
}

impl Filter for ArmorTracker {
    fn start(seen: &Sighting) -> Self {
        Self::new(seen, &tracker_params())
    }

    fn advance(&mut self, seen: &Sighting) -> StepResult {
        self.step(seen, &Gate::default())
    }

    fn ekf(&self) -> &ArmorEkf {
        self.best()
    }
}

struct RunOpts {
    seed: u32,
    start: V3,
    bad_start_s: f64,
    yaw0: f64,
    stagger: f64,
}

impl Default for RunOpts {
    fn default() -> Self {
        Self {
            seed: 0,
            start: v(3.0, 0.0, 0.3),
            bad_start_s: 0.0,
            yaw0: 0.3,
            stagger: 0.0,
        }
    }
}

/// The filter, and the true centre and yaw it ended on.
fn run_with<F: Filter>(velocity: V3, spin: f64, seconds: f64, o: &RunOpts) -> (F, V3, f64) {
    let mut rng = Mt19937::new(o.seed);
    let mut filter = None;
    let (mut centre, mut yaw) = (o.start, 0.3);
    for i in 0..steps(seconds) {
        let t = i as f64 * DT;
        centre = o.start + velocity * t;
        yaw = o.yaw0 + spin * t;
        let Some(seen) = seen_staggered(centre, yaw, o.stagger) else {
            continue;
        };
        let std = if t >= o.bad_start_s { NOISE_M } else { 0.15 };
        let panel = seen + noise(&mut rng, std);
        F::feed(&mut filter, &sighting(panel, t, 0.05 * 0.05));
    }
    (filter.unwrap(), centre, yaw)
}

fn run<F: Filter>(velocity: V3, spin: f64, seconds: f64) -> (F, V3, f64) {
    run_with(velocity, spin, seconds, &RunOpts::default())
}

#[test]
fn stationary_target_estimates_centre_and_no_spin() {
    let (f, centre, _) = run::<ArmorEkf>(V3::zeros(), 0.0, 3.0);
    let s = f.state;
    // Only the seen panel is observable, so check it rather than the centre.
    let panel = position(&s) + s[R] * v(s[YAW].cos(), s[YAW].sin(), 0.0);
    assert!((panel - seen_panel(centre, 0.3).unwrap()).norm() < 0.03);
    assert!(s[W].abs() < 1.0);
}

#[test]
fn spin_in_place_recovers_rate_centre_and_both_radii() {
    let w = 2.0 * PI * 1.5;
    let (f, centre, _) = run::<ArmorEkf>(V3::zeros(), w, 4.0);
    let s = f.state;
    assert!((s[W] - w).abs() < 0.1 * w);
    assert!((position(&s) - centre).xy().norm() < 0.05);
    assert!((s[R].min(f.other_r()) - RY).abs() < 0.04);
    assert!((s[R].max(f.other_r()) - RX).abs() < 0.04);
}

#[test]
fn spin_direction_is_signed() {
    let (f, ..) = run::<ArmorEkf>(V3::zeros(), -2.0 * PI, 4.0);
    assert!(f.state[W] < -0.9 * 2.0 * PI);
}

#[test]
fn spinning_while_translating_recovers_velocity_and_rate() {
    let w = 2.0 * PI * 1.5;
    let o = RunOpts {
        start: v(3.0, -1.5, 0.3),
        ..RunOpts::default()
    };
    let (f, centre, _) = run_with::<ArmorEkf>(v(0.0, 1.0, 0.0), w, 3.0, &o);
    let s = f.state;
    assert!((s[W] - w).abs() < 0.15 * w);
    assert!((s[VEL + 1] - 1.0).abs() < 0.3);
    assert!((position(&s) - centre).xy().norm() < 0.1);
}

#[test]
fn handoff_steps_yaw_a_quarter_turn_and_swaps_radius() {
    let mut ekf = head_on(0.30);
    ekf.state[OTHER_R] = 0.24;
    ekf.state[YAW] -= 50.0 * PI / 180.0;
    let yaw_before = ekf.state[YAW];
    let k1 = panel_positions(&ekf.state)[1].pos;
    let (k, distance) = ekf.associate(&k1, &camera()).unwrap();
    assert_eq!(k, 1);
    assert!(distance < 1e-9);
    assert!((ekf.state[YAW] - (yaw_before + PI / 2.0)).abs() <= 1e-12);
    assert_eq!(ekf.state[R], 0.24);
    assert_eq!(ekf.other_r(), 0.30);
}

#[test]
fn back_panel_is_never_associated() {
    let mut ekf = head_on(0.30);
    let back = panel_positions(&ekf.state)[2].pos;
    assert_ne!(ekf.associate(&back, &camera()).map(|(k, _)| k), Some(2));
}

#[test]
fn predicted_does_not_mutate() {
    let (ekf, ..) = run::<ArmorEkf>(v(0.0, 1.0, 0.0), 6.0, 1.0);
    let before = ekf.clone();
    let (s, _) = ekf.predicted(ekf.t_sec + 0.2);
    assert!(s[POS + 1] > before.state[POS + 1]);
    assert!(s[YAW] > before.state[YAW]);
    assert_eq!(ekf.state, before.state);
    assert_eq!(ekf.cov, before.cov);
    assert_eq!(ekf.t_sec, before.t_sec);
}

#[test]
fn jink_reacquires_position_and_keeps_spin() {
    let w = 2.0 * PI * 1.5;
    let (mut ekf, ..) = run::<ArmorEkf>(V3::zeros(), w, 3.0);
    let t = ekf.t_sec;
    let jumped = v(3.0, 0.8, 0.3) + v(-RX, 0.0, 0.0);
    let results = [1.0, 2.0, 3.0].map(|i| {
        let seen = sighting(jumped, t + i * DT, 0.05 * 0.05);
        ekf.step(&seen, &Gate::default())
    });
    assert_eq!(
        results,
        [
            StepResult::Outlier,
            StepResult::Outlier,
            StepResult::Reacquire
        ]
    );
    assert!((ekf.state[POS + 1] - 0.8).abs() < 0.1);
    assert!((ekf.state[W] - w).abs() < 0.1 * w);
}

#[test]
fn radius_is_clamped() {
    let mut ekf = head_on(0.27);
    ekf.update(&v(1.0, 0.0, 0.3), &iso(1e-6));
    assert!(ekf.state[R] >= ekf.p.r_min);
    assert!(ekf.state[R] <= ekf.p.r_max);
}

/// As gtest's EXPECT_DOUBLE_EQ: within 4 units in the last place.
fn assert_double_eq(a: f64, b: f64) {
    assert!(
        a == b || a.signum() == b.signum() && a.to_bits().abs_diff(b.to_bits()) <= 4,
        "{a} != {b}"
    );
}

#[test]
fn radius_prior_controls_fresh_and_reacquired_uncertainty() {
    let p = EkfParams {
        radius_prior_std: 0.02,
        ..ekf_params(0.27)
    };
    let at = |t| sighting(v(2.7, 0.0, 0.3), t, 1e-4);
    let mut ekf = ArmorEkf::new(&at(0.0), &p);
    assert_double_eq(ekf.cov[(R, R)], 0.02 * 0.02);
    ekf.cov[(R, R)] = 0.001;
    ekf.reacquire(&at(1.0), true);
    assert_double_eq(ekf.cov[(R, R)], 0.001);
    ekf.reacquire(&at(2.0), false);
    assert_double_eq(ekf.cov[(R, R)], 0.02 * 0.02);
}

#[test]
fn innovation_diagnostics_retain_the_gated_pre_update_residual() {
    let mut ekf = head_on(0.27);
    let measurement = v(2.7, 0.0, 0.3) + v(0.0, 0.0, 1.0);
    let expected = measurement - panel_positions(&ekf.state)[0].pos;
    let nis = ekf.nis(&measurement, &iso(1e-4));
    let gate = Gate {
        nis: 0.0,
        max_outliers: 1,
    };
    let result = ekf.step(&sighting(measurement, 0.0, 1e-4), &gate);
    assert_eq!(result, StepResult::Reacquire);
    let error = (ekf.last_residual - expected).norm();
    assert!(error <= 1e-12 * ekf.last_residual.norm().min(expected.norm()));
    assert_double_eq(ekf.last_nis, nis);
    assert_eq!(ekf.last_association, Some(0));
}

#[test]
fn bank_recovers_the_spin_after_a_bad_first_second() {
    let w = 2.0 * PI * 1.5;
    let (mut single, mut bank) = (0, 0);
    for seed in 0..8 {
        let o = RunOpts {
            seed,
            bad_start_s: 1.0,
            yaw0: f64::from(seed) * 0.37,
            ..RunOpts::default()
        };
        let found = |ekf: &ArmorEkf| i32::from((ekf.state[W] - w).abs() < 0.1 * w);
        single += found(&run_with::<ArmorEkf>(V3::zeros(), w, 6.0, &o).0);
        bank += found(run_with::<ArmorTracker>(V3::zeros(), w, 6.0, &o).0.best());
    }
    assert!(bank >= 7);
    assert!(bank > single);
}

#[test]
fn bank_leads_with_the_right_spin_sign() {
    let (f, ..) = run::<ArmorTracker>(V3::zeros(), -2.0 * PI * 1.5, 4.0);
    assert!(f.state()[W] < -0.9 * 2.0 * PI * 1.5);
}

#[test]
fn ray_covariance_is_depth_along_the_ray_and_lateral_across() {
    let cov = ray_covariance(&v(3.0, 4.0, 0.4), &camera(), 0.1, 0.02);
    let ray = v(3.0, 4.0, 0.0) / 5.0;
    let across = v(-4.0, 3.0, 0.0) / 5.0;
    assert!((ray.dot(&(cov * ray)) - 0.01).abs() <= 1e-11);
    assert!((across.dot(&(cov * across)) - 0.0004).abs() <= 1e-12);
    assert!((cov[(2, 2)] - 0.0004).abs() <= 1e-12);
}

#[test]
fn bank_locks_spin_under_heavy_depth_noise_with_ray_covariance() {
    let w = 2.0 * PI * 2.0;
    let mut locked = 0;
    for seed in 0..8 {
        let mut rng = Mt19937::new(seed);
        let mut depth = Normal::new(0.12);
        let mut tracker: Option<ArmorTracker> = None;
        for i in 0..steps(5.0) {
            let t = i as f64 * DT;
            let yaw = f64::from(seed) * 0.4 + w * t;
            let Some(seen) = seen_panel(v(3.0, 0.0, 0.3), yaw) else {
                continue;
            };
            let u = (seen - camera()).normalize();
            let panel = seen + noise(&mut rng, 0.03) + u * depth.sample(&mut rng);
            let cov = ray_covariance(&panel, &camera(), 0.12, 0.04);
            Filter::feed(&mut tracker, &Sighting::new(panel, camera(), t, cov));
        }
        locked += i32::from((tracker.unwrap().state()[W] - w).abs() < 0.1 * w);
    }
    assert!(locked >= 7);
}

fn panel_error(ekf: &ArmorEkf, centre: V3, yaw: f64, stagger: f64) -> f64 {
    let implied = panel_positions(&ekf.state);
    let nearest = |pos: V3| {
        implied
            .iter()
            .map(|p| (p.pos - pos).norm())
            .fold(1e9, f64::min)
    };
    true_panels(centre, yaw, stagger)
        .into_iter()
        .map(|(pos, _)| nearest(pos))
        .fold(0.0, f64::max)
}

fn staggered_seeds_ok<F: Filter>() -> usize {
    let w = 2.0 * PI * 1.5;
    (0..8)
        .filter(|&seed| {
            let o = RunOpts {
                seed,
                stagger: STAGGER_M,
                ..RunOpts::default()
            };
            let (f, centre, yaw) = run_with::<F>(V3::zeros(), w, 4.0, &o);
            let s = f.ekf().state;
            (s[DZ].abs() - STAGGER_M / 2.0).abs() < 0.015
                && (s[POS + 2] - centre.z).abs() < 0.015
                && panel_error(f.ekf(), centre, yaw, STAGGER_M) < 0.08
        })
        .count()
}

#[test]
fn staggered_spin_recovers_both_pair_heights() {
    // 7 of 8 seeds: noise alone fails some.
    assert!(staggered_seeds_ok::<ArmorEkf>() >= 7);
    assert!(staggered_seeds_ok::<ArmorTracker>() >= 7);
}

#[test]
fn flat_spin_keeps_dz_near_zero() {
    let (f, ..) = run::<ArmorTracker>(V3::zeros(), 2.0 * PI * 1.5, 4.0);
    assert!(f.state()[DZ].abs() < 0.01);
}

#[test]
fn odd_handoff_flips_dz_and_its_covariance() {
    let mut ekf = head_on(0.30);
    ekf.state[DZ] = 0.04;
    ekf.cov[(2, DZ)] = -1e-4;
    ekf.cov[(DZ, 2)] = -1e-4;
    ekf.state[YAW] -= 50.0 * PI / 180.0;
    let k1 = panel_positions(&ekf.state)[1].pos;
    assert!((k1.z - (0.3 - 0.04)).abs() <= 1e-12);
    assert_eq!(ekf.associate(&k1, &camera()).map(|(k, _)| k), Some(1));
    assert!((ekf.state[DZ] + 0.04).abs() <= 1e-15);
    assert_eq!(ekf.cov[(2, DZ)], 1e-4);
    assert_eq!(ekf.cov[(DZ, 2)], 1e-4);
    assert!(ekf.cov.symmetric_eigenvalues().min() >= -1e-12);
}

#[test]
fn single_panel_facing_update_holds_a_still_targets_yaw() {
    let seen = seen_panel(v(3.0, 0.0, 0.3), PI).unwrap();
    let mut rng = Mt19937::new(0);
    let mut tracker: Option<ArmorTracker> = None;
    for i in 0..steps(30.0) {
        let panel = seen + noise(&mut rng, 0.01);
        let seen = Sighting {
            facing_std: 0.3,
            ..sighting(panel, i as f64 * DT, 0.05 * 0.05)
        };
        Filter::feed(&mut tracker, &seen);
    }
    let s = *tracker.unwrap().state();
    assert!(wrap(s[YAW] - PI).abs() < 0.15);
    assert!((position(&s).xy() - Vector2::new(3.0, 0.0)).norm() < 0.06);
}

#[test]
fn head_on_normal_is_mirror_ambiguous_and_leaves_the_facing_update() {
    let run = |with_normal: bool| {
        let seen = seen_panel(v(3.0, 0.0, 0.3), PI).unwrap();
        let (mut rng, mut yaw_rng) = (Mt19937::new(0), Mt19937::new(1));
        let mut yaw_n = Normal::new(0.5);
        let mut tracker: Option<ArmorTracker> = None;
        let mut yaw_err = 0.0f64;
        let n = steps(30.0);
        for i in 0..n {
            let panel = seen + noise(&mut rng, 0.01);
            let normal = with_normal.then(|| YawMeasurement {
                yaw: PI + yaw_n.sample(&mut yaw_rng),
                std: PI,
                gate_nis: 10.83,
            });
            let seen = Sighting {
                facing_std: 0.3,
                normal,
                ..sighting(panel, i as f64 * DT, 0.05 * 0.05)
            };
            Filter::feed(&mut tracker, &seen);
            if i == 0 {
                continue;
            }
            let best = tracker.as_ref().unwrap().best();
            let expected = if with_normal {
                NormalResult::Ambiguous
            } else {
                NormalResult::None
            };
            assert_eq!(best.last_normal, expected);
            if i > n / 2 {
                yaw_err = yaw_err.max(wrap(best.state[YAW] - PI).abs());
            }
        }
        (*tracker.unwrap().state(), yaw_err)
    };
    let ((with, err), (without, _)) = (run(true), run(false));
    assert_eq!(with, without);
    assert!(err < 0.15);
}

fn turned_panel(yaw: f64) -> V3 {
    true_panels(v(3.0, 0.0, 0.3), yaw, 0.0)[0].0
}

/// One panel of a still target turned by `turn`; normals carry its true yaw plus noise.
fn lone_turned_panel(
    turn: f64,
    facing_std: f64,
    normals: bool,
    yaw_known: bool,
) -> (f64, NormalResult) {
    let yaw = PI + turn;
    let start = yaw_known.then_some(yaw);
    lone_panel(yaw, start, facing_std, |_, yaw_noise| {
        normals.then(|| yaw + yaw_noise())
    })
}

/// Each reading is the true normal or, where `mirrored(step)`, its mirror about the line of sight.
fn lone_panel_with_mirrors(
    turn: f64,
    start_yaw_offset: f64,
    mut mirrored: impl FnMut(usize) -> bool,
) -> (f64, NormalResult) {
    let yaw = PI + turn;
    let mirror = 2.0 * bearing(&turned_panel(yaw), &camera()) - yaw;
    lone_panel(yaw, Some(yaw + start_yaw_offset), 0.3, |i, yaw_noise| {
        Some(if mirrored(i) { mirror } else { yaw } + yaw_noise())
    })
}

/// Final yaw error, rad, and what became of the last normal.
fn lone_panel(
    yaw: f64,
    start: Option<f64>,
    facing_std: f64,
    mut read: impl FnMut(usize, &mut dyn FnMut() -> f64) -> Option<f64>,
) -> (f64, NormalResult) {
    let panel = turned_panel(yaw);
    let (mut rng, mut yaw_rng) = (Mt19937::new(0), Mt19937::new(1));
    let mut yaw_n = Normal::new(0.05);
    let mut ekf = ArmorEkf::new(&sighting(panel, 0.0, 0.05 * 0.05), &ekf_params(RX));
    if let Some(start) = start {
        ekf.state[YAW] = start;
        let centre = panel - RX * v(start.cos(), start.sin(), 0.0);
        ekf.state.fixed_rows_mut::<3>(POS).copy_from(&centre);
        ekf.cov[(YAW, YAW)] = 0.05 * 0.05;
    }
    for i in 1..steps(10.0) {
        let normal = read(i, &mut || yaw_n.sample(&mut yaw_rng)).map(|yaw| YawMeasurement {
            yaw,
            std: 0.05,
            gate_nis: 10.83,
        });
        let seen = Sighting {
            facing_std,
            normal,
            ..sighting(panel + noise(&mut rng, 0.01), i as f64 * DT, 0.05 * 0.05)
        };
        ekf.step(&seen, &Gate::default());
    }
    (wrap(ekf.state[YAW] - yaw).abs(), ekf.last_normal)
}

const TURN: f64 = 40.0 * PI / 180.0;

#[test]
fn lone_panel_fuses_an_unambiguous_normal_with_the_facing_prior() {
    let (facing_only, _) = lone_turned_panel(TURN, 0.3, false, true);
    let (normal_only, normal_last) = lone_turned_panel(TURN, 0.0, true, true);
    let (fused, fused_last) = lone_turned_panel(TURN, 0.3, true, true);
    assert!(facing_only > 0.5);
    assert_eq!(normal_last, NormalResult::Accepted);
    assert_eq!(fused_last, NormalResult::Accepted);
    assert!(normal_only < 0.03);
    assert!(fused < 0.05);
    assert!(fused > normal_only);
}

#[test]
fn fresh_lone_panel_cannot_tell_a_turn_from_its_mirror() {
    let (yaw_err, last) = lone_turned_panel(TURN, 0.3, true, false);
    assert_ne!(last, NormalResult::Accepted);
    assert!(yaw_err > 0.5);
}

#[test]
fn locked_lone_panel_rejects_a_mirrored_reading() {
    let last_step = steps(10.0) - 1;
    let (yaw_err, last) = lone_panel_with_mirrors(TURN, 0.0, |i| i == last_step);
    assert_eq!(last, NormalResult::Rejected);
    assert!(yaw_err < 0.05);
}

// Known gaps, as IPPE picks the mirror about half the time: one excursion past the gate
// rejects both readings and the facing prior then holds the lone panel head-on, and a track
// that starts on the mirror is never pulled back.
#[test]
fn lone_panel_loses_its_turn_when_half_the_readings_are_mirrored() {
    let coin = || {
        let mut rng = Mt19937::new(2);
        move |_| rng.uniform() < 0.5
    };
    assert!(lone_panel_with_mirrors(TURN, 0.0, coin()).0 > 0.5);
    let yaw = PI + TURN;
    let to_mirror = wrap(2.0 * bearing(&turned_panel(yaw), &camera()) - 2.0 * yaw);
    assert!(lone_panel_with_mirrors(TURN, to_mirror, coin()).0 > 0.5);
}

#[test]
fn normal_is_used_only_when_its_line_of_sight_mirror_fails_the_gate() {
    let panel = v(2.7, 0.0, 0.3);
    let bearing = bearing(&panel, &camera());
    let fresh = |yaw: Option<f64>| {
        let mut ekf = head_on(0.30);
        ekf.cov[(YAW, YAW)] = 0.05 * 0.05;
        if let Some(yaw) = yaw {
            ekf.state[YAW] = yaw;
        }
        ekf
    };
    let normal = |yaw, std| YawMeasurement {
        yaw,
        std,
        gate_nis: 10.83,
    };
    let mut near = fresh(None);
    let before = near.state;
    assert_eq!(
        near.update_normal(&normal(bearing + 0.05, 0.1), &panel, &camera()),
        NormalResult::Ambiguous
    );
    assert_eq!(near.state, before);
    let mut turned = fresh(Some(bearing + 1.2));
    assert_eq!(
        turned.update_normal(&normal(bearing + 1.25, 0.05), &panel, &camera()),
        NormalResult::Accepted
    );
    assert!(turned.state[YAW] > bearing + 1.2);
    let mut mirrored = fresh(Some(bearing + 1.2));
    assert_eq!(
        mirrored.update_normal(&normal(bearing - 1.2, 0.05), &panel, &camera()),
        NormalResult::Rejected
    );
}

#[test]
fn acceleration_tracks_braking_under_spin() {
    let (w, a) = (2.0 * PI, -6.0);
    let mut rng = Mt19937::new(1);
    let mut ekf: Option<ArmorEkf> = None;
    let mut vy = 4.0;
    for i in 0..steps(1.2) {
        let t = i as f64 * DT;
        let pre = (t - 0.6).max(0.0);
        vy = 4.0 + a * pre;
        let centre = v(3.0, -2.0 + 4.0 * t + 0.5 * a * pre * pre, 0.3);
        let Some(seen) = seen_panel(centre, 0.3 + w * t) else {
            continue;
        };
        let seen = sighting(seen + noise(&mut rng, 0.01), t, 0.03 * 0.03);
        match &mut ekf {
            Some(ekf) => {
                ekf.step(&seen, &Gate::default());
            }
            None => {
                let p = EkfParams {
                    spin_prior: w,
                    spin_prior_std: 0.5,
                    q_jerk: 3.0,
                    accel_tau_s: 1.0,
                    ..ekf_params(0.27)
                };
                ekf = Some(ArmorEkf::new(&seen, &p));
            }
        }
    }
    let s = ekf.unwrap().state;
    assert!(s[ACC + 1] < 0.5 * a);
    assert!((s[VEL + 1] - vy).abs() < 0.5);
}

#[test]
fn zero_jerk_is_constant_velocity() {
    let mut ekf = head_on(0.30);
    ekf.state.rows_mut(ACC, 3).fill(5.0);
    let (s, _) = ekf.predicted(0.5);
    assert!((position(&s) - position(&ekf.state)).norm() < 1e-12);
    assert!((s.rows(VEL, 3) - ekf.state.rows(VEL, 3)).norm() < 1e-12);
    assert!(ekf.cov.view((ACC, ACC), (3, 3)).iter().all(|v| *v == 0.0));
}

/// Time, whether the still filter leads, and the state, for a target that moves after 3 s.
fn parked_then(motion: impl Fn(f64) -> V3) -> Vec<(f64, bool, State)> {
    let mut rng = Mt19937::new(0);
    let mut tracker: Option<ArmorTracker> = None;
    let mut log = Vec::new();
    for i in 0..steps(4.0) {
        let t = i as f64 * DT;
        let centre = motion((t - 3.0).max(0.0));
        let panel = seen_panel(centre, PI).unwrap() + noise(&mut rng, NOISE_M);
        let seen = Sighting {
            facing_std: 0.3,
            ..sighting(panel, t, NOISE_M * NOISE_M)
        };
        if let Some(tracker) = &mut tracker {
            tracker.step(&seen, &Gate::default());
        } else {
            let mut p = tracker_params();
            p.ekf.q_jerk = 3.0;
            p.ekf.accel_tau_s = 1.0;
            tracker = Some(ArmorTracker::new(&seen, &p));
        }
        let tracker = tracker.as_ref().unwrap();
        log.push((t, tracker.best().p.still, *tracker.state()));
    }
    log
}

#[test]
fn parked_target_is_led_by_the_still_hypothesis() {
    for (t, still, s) in parked_then(|_| v(3.0, 0.0, 0.3)) {
        if t > 1.0 && t < 3.0 {
            assert!(still, "t={t}");
            assert!(s.rows(VEL, 6).iter().all(|v| *v == 0.0) && s[W] == 0.0);
        }
    }
}

#[test]
fn parked_target_that_drives_off_leaves_the_still_hypothesis_fast() {
    let log = parked_then(|t| v(3.0, 3.0 * t * t, 0.3));
    let left = log.iter().find(|(t, still, _)| *t >= 3.0 && !still);
    assert!(left.unwrap().0 - 3.0 < 0.3);
}

#[test]
fn spinning_in_place_is_never_led_by_the_still_hypothesis() {
    let (f, ..) = run::<ArmorTracker>(V3::zeros(), 2.0 * PI * 1.5, 4.0);
    assert!(!f.best().p.still);
}

#[test]
fn odd_handoff_transforms_full_pair_covariance_and_geometry() {
    let mut ekf = head_on(0.30);
    ekf.state[OTHER_R] = 0.24;
    ekf.state[DZ] = 0.04;
    ekf.state[YAW] -= 50.0 * PI / 180.0;
    let mut a = Cov::identity();
    a[(R, POS)] = 0.12;
    a[(OTHER_R, YAW)] = 0.23;
    a[(DZ, R)] = 0.14;
    a[(DZ, OTHER_R)] = -0.17;
    ekf.cov = a * a.transpose();
    let panels = panel_positions(&ekf.state);
    let mut transform = Cov::identity();
    transform.swap_rows(R, OTHER_R);
    transform[(DZ, DZ)] = -1.0;
    let expected = transform * ekf.cov * transform.transpose();
    let (k, _) = ekf.associate(&panels[1].pos, &camera()).unwrap();
    assert_eq!(k, 1);
    let error = (ekf.cov - expected).norm();
    assert!(error <= 1e-12 * ekf.cov.norm().min(expected.norm()));
    for (k, after) in panel_positions(&ekf.state).iter().enumerate() {
        assert!((after.pos - panels[(k + 1) % 4].pos).norm() < 1e-12);
    }
}

#[test]
fn other_radius_prediction_and_reacquisition_keep_uncertainty() {
    let mut ekf = head_on(0.30);
    ekf.state[OTHER_R] = 0.24;
    ekf.cov[(OTHER_R, OTHER_R)] = 0.003;
    ekf.cov[(R, OTHER_R)] = 0.0002;
    ekf.cov[(OTHER_R, R)] = 0.0002;
    let (state, cov) = ekf.predicted(1.0);
    assert_double_eq(state[OTHER_R], 0.24);
    assert!((cov[(OTHER_R, OTHER_R)] - 0.0034).abs() <= 1e-12);
    ekf.reacquire(&sighting(v(2.7, 0.0, 0.3), 1.0, 1e-4), true);
    assert_double_eq(ekf.other_r(), 0.24);
    assert_double_eq(ekf.cov[(OTHER_R, OTHER_R)], 0.003);
    assert_double_eq(ekf.cov[(R, OTHER_R)], 0.0002);
}

#[test]
fn facing_update_constrains_both_correlated_radii() {
    let mut ekf = head_on(0.27);
    ekf.state[YAW] -= 1.0;
    ekf.cov = Cov::identity();
    for (r, cov) in [(R, -0.4), (OTHER_R, 0.4)] {
        ekf.cov[(r, YAW)] = cov;
        ekf.cov[(YAW, r)] = cov;
    }
    ekf.update_facing(&camera(), 0.1);
    for r in [ekf.state[R], ekf.other_r()] {
        assert!(r >= ekf.p.r_min);
        assert!(r <= ekf.p.r_max);
    }
}

#[test]
fn bank_follows_a_match_spin_up() {
    let (omega, accel, start) = (3.0 * PI, 20.0, 1.0);
    let ramp = omega / accel;
    let lag = |q_yaw_accel: f64| {
        let mut error = 0.0;
        for seed in 0..8 {
            let mut p = tracker_params();
            p.ekf.q_yaw_accel = q_yaw_accel;
            let mut rng = Mt19937::new(seed);
            let mut tracker: Option<ArmorTracker> = None;
            for i in 0..steps(start + ramp + 0.5) {
                let t = i as f64 * DT;
                let ts = (t - start).max(0.0);
                let turned = if ts < ramp {
                    accel * ts * ts / 2.0
                } else {
                    omega * (ts - ramp / 2.0)
                };
                let yaw = 0.3 + f64::from(seed) * 0.37 + turned;
                let Some(seen) = seen_panel(v(3.0, 0.0, 0.3), yaw) else {
                    continue;
                };
                let seen = sighting(seen + noise(&mut rng, NOISE_M), t, 0.05 * 0.05);
                match &mut tracker {
                    Some(tracker) => {
                        tracker.step(&seen, &Gate::default());
                    }
                    None => tracker = Some(ArmorTracker::new(&seen, &p)),
                }
            }
            error += (tracker.unwrap().state()[W] - omega).abs() / 8.0;
        }
        error
    };
    let (before, now) = (lag(5.0), lag(EkfParams::default().q_yaw_accel));
    assert!(now < 0.6 * before, "{before} -> {now}");
}

struct NormalRun {
    lock_s: f64,
    yaw_err: f64,
    rejected: i32,
}

/// IEEE remainder: the signed distance to the nearest multiple of `y`.
fn remainder(x: f64, y: f64) -> f64 {
    x - y * (x / y).round_ties_even()
}

/// `yaw_noise` None: no normals. `flip_p`: chance of IPPE's mirrored normal.
fn normal_run(seed: u32, w: f64, yaw_noise: Option<f64>, flip_p: f64) -> NormalRun {
    let mut rng = Mt19937::new(seed);
    let mut yaw_n = Normal::new(yaw_noise.unwrap_or(0.0));
    let seconds = 4.0;
    let mut tracker: Option<ArmorTracker> = None;
    let mut lock_s = None;
    let mut errors = Vec::new();
    for i in 0..steps(seconds) {
        let t = i as f64 * DT;
        let yaw = f64::from(seed) * 0.7 + w * t;
        let seen: Vec<_> = true_panels(v(3.0, 0.0, 0.3), yaw, 0.0)
            .into_iter()
            .filter(|(pos, yaw)| in_view(pos, *yaw))
            .collect();
        for (pos, yaw) in &seen {
            let panel = pos + noise(&mut rng, NOISE_M);
            let normal = yaw_noise.map(|std| {
                let flipped = rng.uniform() < flip_p;
                let measured = if flipped {
                    2.0 * bearing(pos, &camera()) - yaw
                } else {
                    *yaw
                };
                YawMeasurement {
                    yaw: measured + yaw_n.sample(&mut rng),
                    std: std.max(0.05),
                    gate_nis: 10.83,
                }
            });
            let facing_std = if seen.len() == 1 { 0.3 } else { 0.0 };
            let seen = Sighting {
                facing_std,
                normal,
                ..sighting(panel, t, 0.05 * 0.05)
            };
            Filter::feed(&mut tracker, &seen);
        }
        let Some(tracker) = &tracker else {
            continue;
        };
        let locked = (tracker.state()[W] - w).abs() < 0.1 * w.abs();
        lock_s = locked.then(|| lock_s.unwrap_or(t));
        if t >= seconds - 1.0 {
            let e = (tracker.state()[YAW] - yaw) % (PI / 2.0);
            errors.push(remainder(e, PI / 2.0).abs());
        }
    }
    NormalRun {
        lock_s: lock_s.unwrap_or(seconds),
        yaw_err: errors.iter().sum::<f64>() / errors.len() as f64,
        rejected: tracker.unwrap().best().n_normal_rejected,
    }
}

#[test]
fn measured_normals_lock_spin_and_yaw_faster() {
    let (mut lock_without, mut lock_with) = (0.0, 0.0);
    let (mut yaw_without, mut yaw_with) = (0.0, 0.0);
    for seed in 0..8 {
        let a = normal_run(seed, 10.0, None, 0.0);
        let b = normal_run(seed, 10.0, Some(0.1), 0.0);
        lock_without += a.lock_s / 8.0;
        lock_with += b.lock_s / 8.0;
        yaw_without += a.yaw_err / 8.0;
        yaw_with += b.yaw_err / 8.0;
        assert!(b.lock_s < 2.0, "seed {seed}");
    }
    assert!(lock_with < 0.75 * lock_without);
    // Near head-on a normal and its mirror both fit, so those are skipped.
    assert!(yaw_with < 0.85 * yaw_without);
    assert!(yaw_with < 0.06);
}

#[test]
fn flipped_normal_is_gated_out() {
    let mut ekf = head_on(0.30);
    ekf.cov[(YAW, YAW)] = 0.05 * 0.05;
    let before = ekf.state;
    let normal = |offset| YawMeasurement {
        yaw: before[YAW] + offset,
        std: 0.1,
        gate_nis: 10.83,
    };
    assert!(!ekf.update_yaw(&normal(80.0 * PI / 180.0)));
    assert_eq!(ekf.state, before);
    assert!(ekf.last_yaw_nis > 10.83);
    assert!(ekf.update_yaw(&normal(0.1)));
    assert!(ekf.state[YAW] > before[YAW]);
}

#[test]
fn flipped_normals_are_rejected_and_do_not_drag_the_spin() {
    let mut rejected = 0;
    for seed in 0..4 {
        let r = normal_run(seed, 10.0, Some(0.1), 0.2);
        rejected += r.rejected;
        assert!(r.lock_s < 2.5, "seed {seed}");
        assert!(r.yaw_err < 0.08, "seed {seed}");
    }
    assert!(rejected > 20);
}

#[test]
fn no_normal_leaves_no_trace() {
    let run_bank = || {
        let mut rng = Mt19937::new(3);
        let mut tracker: Option<ArmorTracker> = None;
        for i in 0..steps(2.0) {
            let t = i as f64 * DT;
            let Some(seen) = seen_panel(v(3.0, 0.0, 0.3), 9.0 * i as f64 * DT) else {
                continue;
            };
            let seen = Sighting {
                facing_std: 0.3,
                ..sighting(seen + noise(&mut rng, NOISE_M), t, 0.05 * 0.05)
            };
            Filter::feed(&mut tracker, &seen);
        }
        tracker.unwrap()
    };
    let (a, b) = (run_bank(), run_bank());
    assert_eq!(a.state(), b.state());
    assert_eq!(a.scores(), b.scores());
    assert_eq!(a.best().last_normal, NormalResult::None);
    assert_eq!(a.best().n_normal_rejected, 0);
}

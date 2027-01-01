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

use nalgebra::{Matrix3, RowSVector, SMatrix, SVector, Vector3};

#[cfg(test)]
mod tests;

pub const POS: usize = 0;
pub const VEL: usize = 3;
pub const ACC: usize = 6;
pub const YAW: usize = 9;
pub const W: usize = 10;
pub const R: usize = 11;
pub const DZ: usize = 12;
pub const OTHER_R: usize = 13;
pub const N_STATE: usize = 14;
/// m
pub const DZ_MAX: f64 = 0.15;
/// At 0, edge-on panels get mis-assigned.
pub const BACK_FACING_COS: f64 = -0.3;

pub type State = SVector<f64, N_STATE>;
pub type Cov = SMatrix<f64, N_STATE, N_STATE>;

fn offset(yaw: f64, r: f64, dz: f64) -> Vector3<f64> {
    Vector3::new(r * yaw.cos(), r * yaw.sin(), dz)
}

fn position(state: &State) -> Vector3<f64> {
    state.fixed_rows::<3>(POS).into_owned()
}

fn set_block(m: &mut Cov, row: usize, col: usize, block: &Matrix3<f64>) {
    m.fixed_view_mut::<3, 3>(row, col).copy_from(block);
}

fn zero_rows_cols(p: &mut Cov, index: usize, n: usize) {
    p.rows_mut(index, n).fill(0.0);
    p.columns_mut(index, n).fill(0.0);
}

fn wrap(angle: f64) -> f64 {
    angle.sin().atan2(angle.cos())
}

/// Yaw at which a panel at `panel` faces the camera.
fn bearing(panel: &Vector3<f64>, camera: &Vector3<f64>) -> f64 {
    (camera.y - panel.y).atan2(camera.x - panel.x)
}

fn first_min(indices: impl Iterator<Item = usize>, key: impl Fn(usize) -> f64) -> Option<usize> {
    indices.reduce(|best, i| if key(i) < key(best) { i } else { best })
}

pub fn ray_covariance(
    panel: &Vector3<f64>,
    camera: &Vector3<f64>,
    depth_std: f64,
    lateral_std: f64,
) -> Matrix3<f64> {
    let ray = panel - camera;
    let u = ray / (ray.norm() + 1e-9);
    Matrix3::identity() * (lateral_std * lateral_std)
        + u * (depth_std * depth_std - lateral_std * lateral_std) * u.transpose()
}

#[derive(Clone, Copy, Debug)]
pub struct Panel {
    pub k: usize,
    pub yaw: f64,
    pub pos: Vector3<f64>,
}

pub fn panel_positions(state: &State) -> [Panel; 4] {
    std::array::from_fn(|k| {
        let yaw = state[YAW] + k as f64 * FRAC_PI_2;
        let (r, dz) = if k % 2 == 0 {
            (state[R], state[DZ])
        } else {
            (state[OTHER_R], -state[DZ])
        };
        Panel {
            k,
            yaw,
            pos: position(state) + offset(yaw, r, dz),
        }
    })
}

/// q_accel m/s^2, q_jerk m/s^3, q_yaw_accel rad/s^2, q_radius and q_still_pos m/sqrt(s).
#[derive(Clone, Debug)]
pub struct EkfParams {
    pub radius: f64,
    pub q_accel: f64,
    pub q_yaw_accel: f64,
    pub q_radius: f64,
    pub radius_prior_std: f64,
    pub r_min: f64,
    pub r_max: f64,
    pub spin_prior: f64,
    pub spin_prior_std: f64,
    pub q_dz: f64,
    pub dz_prior_std: f64,
    pub q_jerk: f64,
    pub accel_tau_s: f64,
    pub accel_prior_std: f64,
    pub still: bool,
    pub q_still_pos: f64,
    pub q_still_yaw: f64,
}

impl Default for EkfParams {
    fn default() -> Self {
        Self {
            radius: 0.27,
            q_accel: 2.0,
            q_yaw_accel: 10.0,
            q_radius: 0.02,
            radius_prior_std: 0.05,
            r_min: 0.18,
            r_max: 0.45,
            spin_prior: 0.0,
            spin_prior_std: 8.0,
            q_dz: 0.005,
            dz_prior_std: 0.05,
            q_jerk: 0.0,
            accel_tau_s: 0.5,
            accel_prior_std: 6.0,
            still: false,
            q_still_pos: 0.02,
            q_still_yaw: 0.05,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StepResult {
    Update,
    Outlier,
    Reacquire,
}

#[derive(Clone, Copy, Debug)]
pub struct YawMeasurement {
    pub yaw: f64,
    pub std: f64,
    pub gate_nis: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NormalResult {
    None,
    Accepted,
    Rejected,
    Ambiguous,
}

/// One measured panel, in the world frame.
#[derive(Clone, Debug)]
pub struct Sighting {
    pub panel: Vector3<f64>,
    pub camera: Vector3<f64>,
    pub t_sec: f64,
    pub pos_var: Matrix3<f64>,
    /// How well a lone panel is assumed to face the camera, rad; 0 is off.
    pub facing_std: f64,
    pub normal: Option<YawMeasurement>,
}

impl Sighting {
    pub fn new(
        panel: Vector3<f64>,
        camera: Vector3<f64>,
        t_sec: f64,
        pos_var: Matrix3<f64>,
    ) -> Self {
        Self {
            panel,
            camera,
            t_sec,
            pos_var,
            facing_std: 0.0,
            normal: None,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Gate {
    pub nis: f64,
    pub max_outliers: i32,
}

impl Default for Gate {
    fn default() -> Self {
        Self {
            nis: 16.3,
            max_outliers: 3,
        }
    }
}

#[derive(Clone, Debug)]
pub struct ArmorEkf {
    pub p: EkfParams,
    pub state: State,
    pub cov: Cov,
    pub t_sec: f64,
    pub n_outliers: i32,
    pub last_nis: f64,
    pub last_logdet: f64,
    pub last_residual: Vector3<f64>,
    pub last_association: Option<usize>,
    pub last_normal: NormalResult,
    pub last_yaw_nis: f64,
    pub n_normal_rejected: i32,
}

impl ArmorEkf {
    pub fn new(seen: &Sighting, params: &EkfParams) -> Self {
        let mut p = params.clone();
        if p.q_jerk <= 0.0 {
            p.accel_prior_std = 0.0;
        }
        let mut state = State::zeros();
        state[R] = p.radius;
        state[OTHER_R] = p.radius;
        let mut ekf = Self {
            p,
            state,
            cov: Cov::identity(),
            t_sec: seen.t_sec,
            n_outliers: 0,
            last_nis: 0.0,
            last_logdet: 0.0,
            last_residual: Vector3::zeros(),
            last_association: None,
            last_normal: NormalResult::None,
            last_yaw_nis: 0.0,
            n_normal_rejected: 0,
        };
        ekf.reacquire(seen, false);
        ekf
    }

    pub fn other_r(&self) -> f64 {
        self.state[OTHER_R]
    }

    pub fn reacquire(&mut self, seen: &Sighting, keep_spin: bool) {
        let p = &self.p;
        let (r, other_r) = (self.state[R], self.state[OTHER_R]);
        let yaw = bearing(&seen.panel, &seen.camera);
        let prior_r_var = p.radius_prior_std * p.radius_prior_std;
        let (w, dz, w_var, dz_var, r_var, other_var, pair_cov) = if keep_spin {
            (
                self.state[W],
                self.state[DZ],
                self.cov[(W, W)],
                self.cov[(DZ, DZ)],
                self.cov[(R, R)],
                self.cov[(OTHER_R, OTHER_R)],
                self.cov[(R, OTHER_R)],
            )
        } else {
            (
                p.spin_prior,
                0.0,
                p.spin_prior_std * p.spin_prior_std,
                p.dz_prior_std * p.dz_prior_std,
                prior_r_var,
                prior_r_var,
                0.0,
            )
        };
        let accel_var = p.accel_prior_std * p.accel_prior_std;

        self.state.fill(0.0);
        self.state
            .fixed_rows_mut::<3>(POS)
            .copy_from(&(seen.panel - offset(yaw, r, dz)));
        self.state[YAW] = yaw;
        self.state[W] = w;
        self.state[R] = r;
        self.state[OTHER_R] = other_r;
        self.state[DZ] = dz;

        let cov = &mut self.cov;
        cov.fill(0.0);
        let diagonal = |x, y, z| Matrix3::from_diagonal(&Vector3::new(x, y, z));
        set_block(cov, POS, POS, &(seen.pos_var + diagonal(0.01, 0.01, 0.0)));
        set_block(cov, VEL, VEL, &diagonal(4.0, 4.0, 0.25));
        set_block(cov, ACC, ACC, &diagonal(accel_var, accel_var, accel_var));
        cov[(YAW, YAW)] = 0.5 * 0.5;
        cov[(W, W)] = w_var;
        cov[(R, R)] = r_var;
        cov[(OTHER_R, OTHER_R)] = other_var;
        cov[(R, OTHER_R)] = pair_cov;
        cov[(OTHER_R, R)] = pair_cov;
        cov[(DZ, DZ)] = dz_var;
        self.t_sec = seen.t_sec;
        self.n_outliers = 0;
        self.pin_still();
    }

    fn pin_still(&mut self) {
        if !self.p.still {
            return;
        }
        self.state.rows_mut(VEL, 3).fill(0.0);
        self.state.rows_mut(ACC, 3).fill(0.0);
        self.state[W] = 0.0;
        zero_rows_cols(&mut self.cov, VEL, 3);
        zero_rows_cols(&mut self.cov, ACC, 3);
        zero_rows_cols(&mut self.cov, W, 1);
    }

    fn transition(&self, dt: f64) -> (Cov, Cov) {
        let p = &self.p;
        let scaled = |v: f64| Matrix3::from_diagonal_element(v);
        let mut f = Cov::identity();
        set_block(&mut f, POS, VEL, &scaled(dt));
        f[(YAW, W)] = dt;
        let mut q = Cov::zeros();
        let q_radius = dt * p.q_radius * p.q_radius;
        q[(R, R)] = q_radius;
        q[(OTHER_R, OTHER_R)] = q_radius;
        q[(DZ, DZ)] = dt * p.q_dz * p.q_dz;
        if p.still {
            set_block(
                &mut q,
                POS,
                POS,
                &scaled(dt * p.q_still_pos * p.q_still_pos),
            );
            q[(YAW, YAW)] = dt * p.q_still_yaw * p.q_still_yaw;
            return (f, q);
        }
        let (b00, b01, b11) = (dt.powf(4.0) / 4.0, dt.powf(3.0) / 2.0, dt * dt);
        let qa = p.q_accel * p.q_accel;
        let qy = p.q_yaw_accel * p.q_yaw_accel;
        set_block(&mut q, POS, POS, &scaled(b00 * qa));
        set_block(&mut q, POS, VEL, &scaled(b01 * qa));
        set_block(&mut q, VEL, POS, &scaled(b01 * qa));
        set_block(&mut q, VEL, VEL, &scaled(b11 * qa));
        q[(YAW, YAW)] = b00 * qy;
        q[(YAW, W)] = b01 * qy;
        q[(W, YAW)] = b01 * qy;
        q[(W, W)] = b11 * qy;
        if p.q_jerk > 0.0 {
            let alpha = 1.0 / p.accel_tau_s;
            let decay = (-alpha * dt).exp();
            set_block(
                &mut f,
                POS,
                ACC,
                &scaled((alpha * dt - 1.0 + decay) / (alpha * alpha)),
            );
            set_block(&mut f, VEL, ACC, &scaled((1.0 - decay) / alpha));
            set_block(&mut f, ACC, ACC, &scaled(decay));
            let (d2, d3, d4) = (dt * dt / 2.0, dt.powf(3.0), dt.powf(4.0) / 8.0);
            let jerk = Matrix3::new(
                dt.powf(5.0) / 20.0,
                d4,
                d3 / 6.0,
                d4,
                d3 / 3.0,
                d2,
                d3 / 6.0,
                d2,
                dt,
            ) * (p.q_jerk * p.q_jerk);
            for (i, row) in [POS, VEL, ACC].into_iter().enumerate() {
                for (j, col) in [POS, VEL, ACC].into_iter().enumerate() {
                    let mut block = q.fixed_view_mut::<3, 3>(row, col);
                    block += scaled(jerk[(i, j)]);
                }
            }
        }
        (f, q)
    }

    pub fn predicted(&self, t: f64) -> (State, Cov) {
        let dt = t - self.t_sec;
        if dt <= 0.0 {
            return (self.state, self.cov);
        }
        let (f, q) = self.transition(dt);
        (f * self.state, f * self.cov * f.transpose() + q)
    }

    pub fn predict(&mut self, t: f64) {
        (self.state, self.cov) = self.predicted(t);
        self.t_sec = self.t_sec.max(t);
    }

    /// Makes the nearest front-facing panel panel 0. Returns which it was, and its distance, m.
    pub fn associate(
        &mut self,
        panel: &Vector3<f64>,
        camera: &Vector3<f64>,
    ) -> Option<(usize, f64)> {
        let (k, distance) = panel_positions(&self.state)
            .iter()
            .filter(|p| (p.yaw - bearing(&p.pos, camera)).cos() > BACK_FACING_COS)
            .map(|p| (p.k, (p.pos - panel).norm()))
            .reduce(|best, next| if next.1 < best.1 { next } else { best })?;
        if k > 0 {
            self.state[YAW] += k as f64 * FRAC_PI_2;
        }
        if k % 2 == 1 {
            self.state.swap_rows(R, OTHER_R);
            self.cov.swap_rows(R, OTHER_R);
            self.cov.swap_columns(R, OTHER_R);
            self.state[DZ] = -self.state[DZ];
            // cov[(DZ, DZ)] flips twice, staying put.
            self.cov.row_mut(DZ).neg_mut();
            self.cov.column_mut(DZ).neg_mut();
        }
        Some((k, distance))
    }

    pub fn step(&mut self, seen: &Sighting, gate: &Gate) -> StepResult {
        self.last_normal = NormalResult::None;
        self.last_yaw_nis = 0.0;
        self.predict(seen.t_sec);
        self.last_association = self.associate(&seen.panel, &seen.camera).map(|(k, _)| k);
        self.last_residual = seen.panel - panel_positions(&self.state)[0].pos;
        (self.last_nis, self.last_logdet) = self.innovation(&seen.panel, &seen.pos_var);
        if self.last_nis > gate.nis {
            self.n_outliers += 1;
            if self.n_outliers < gate.max_outliers {
                return StepResult::Outlier;
            }
            self.reacquire(seen, true);
            return StepResult::Reacquire;
        }
        self.n_outliers = 0;
        self.update(&seen.panel, &seen.pos_var);
        if let Some(normal) = &seen.normal {
            self.last_normal = self.update_normal(normal, &seen.panel, &seen.camera);
            self.n_normal_rejected += i32::from(self.last_normal == NormalResult::Rejected);
        }
        if seen.facing_std > 0.0 {
            self.update_facing(&seen.camera, seen.facing_std);
        }
        StepResult::Update
    }

    /// Skips the normal while its mirror about the line of sight (IPPE's other pose) also fits.
    pub fn update_normal(
        &mut self,
        m: &YawMeasurement,
        panel: &Vector3<f64>,
        camera: &Vector3<f64>,
    ) -> NormalResult {
        let mirror = YawMeasurement {
            yaw: 2.0 * bearing(panel, camera) - m.yaw,
            ..*m
        };
        self.yaw_innovation(&mirror);
        let mirror_fits = self.last_yaw_nis <= m.gate_nis;
        self.yaw_innovation(m);
        if self.last_yaw_nis > m.gate_nis {
            return NormalResult::Rejected;
        }
        if mirror_fits {
            return NormalResult::Ambiguous;
        }
        self.update_yaw(m);
        NormalResult::Accepted
    }

    fn yaw_innovation(&mut self, m: &YawMeasurement) -> f64 {
        let y = wrap(m.yaw - self.state[YAW]);
        self.last_yaw_nis = y * y / (self.cov[(YAW, YAW)] + m.std * m.std);
        y
    }

    pub fn update_yaw(&mut self, m: &YawMeasurement) -> bool {
        let y = self.yaw_innovation(m);
        if self.last_yaw_nis > m.gate_nis {
            return false; // e.g. IPPE's mirrored solution
        }
        self.correct_yaw(y, m.std);
        true
    }

    pub fn update_facing(&mut self, camera: &Vector3<f64>, std: f64) {
        let yaw = self.state[YAW];
        let panel = position(&self.state) + offset(yaw, self.state[R], 0.0);
        self.correct_yaw(wrap(bearing(&panel, camera) - yaw), std);
    }

    fn correct_yaw(&mut self, y: f64, std: f64) {
        let s = self.cov[(YAW, YAW)] + std * std;
        let k: State = self.cov.column(YAW) / s;
        let row: RowSVector<f64, N_STATE> = self.cov.row(YAW).into_owned();
        self.state += k * y;
        self.cov -= k * row;
        self.cov = (self.cov + self.cov.transpose()) * 0.5;
        self.clamp_geometry();
    }

    fn clamp_geometry(&mut self) {
        for r in [R, OTHER_R] {
            self.state[r] = self.state[r].clamp(self.p.r_min, self.p.r_max);
        }
        self.state[DZ] = self.state[DZ].clamp(-DZ_MAX, DZ_MAX);
    }

    /// The tracked panel's position and its Jacobian.
    fn observe(&self) -> (Vector3<f64>, SMatrix<f64, 3, N_STATE>) {
        let (yaw, r) = (self.state[YAW], self.state[R]);
        let (s, c) = yaw.sin_cos();
        let mut h = SMatrix::<f64, 3, N_STATE>::zeros();
        h.fixed_view_mut::<3, 3>(0, POS).fill_with_identity();
        h[(2, DZ)] = 1.0;
        h[(0, YAW)] = -r * s;
        h[(0, R)] = c;
        h[(1, YAW)] = r * c;
        h[(1, R)] = s;
        (position(&self.state) + offset(yaw, r, self.state[DZ]), h)
    }

    /// Squared Mahalanobis distance and the log determinant of its covariance.
    fn innovation(&self, panel: &Vector3<f64>, pos_var: &Matrix3<f64>) -> (f64, f64) {
        let (predicted, h) = self.observe();
        let y = panel - predicted;
        let s = h * self.cov * h.transpose() + pos_var;
        let nis = s.lu().solve(&y).map_or(f64::NAN, |x| y.dot(&x));
        (nis, s.determinant().abs().ln())
    }

    pub fn nis(&self, panel: &Vector3<f64>, pos_var: &Matrix3<f64>) -> f64 {
        self.innovation(panel, pos_var).0
    }

    pub fn update(&mut self, panel: &Vector3<f64>, pos_var: &Matrix3<f64>) {
        let (predicted, h) = self.observe();
        let s = h * self.cov * h.transpose() + pos_var;
        // A singular covariance must leave an invalid state, not a stale one.
        let inverse = s.try_inverse().unwrap_or_else(|| Matrix3::repeat(f64::NAN));
        let k = self.cov * h.transpose() * inverse;
        self.state += k * (panel - predicted);
        let ikh = Cov::identity() - k * h;
        // Joseph form
        self.cov = ikh * self.cov * ikh.transpose() + k * pos_var * k.transpose();
        self.clamp_geometry();
    }
}

#[derive(Clone, Debug)]
pub struct TrackerParams {
    pub ekf: EkfParams,
    pub spin_priors: Vec<f64>,
    pub prior_std: f64,
    pub alpha: f64,
    pub reseed_margin: f64,
    pub reseed_after_s: f64,
    pub switch_margin: f64,
    pub switch_after_s: f64,
    pub still: bool,
    pub still_margin: f64,
    pub still_exit_llr: f64,
}

impl Default for TrackerParams {
    fn default() -> Self {
        Self {
            ekf: EkfParams::default(),
            spin_priors: vec![0.0, 7.0, -7.0, 13.0, -13.0],
            prior_std: 3.0,
            alpha: 0.03,
            reseed_margin: 3.0,
            reseed_after_s: 1.0,
            switch_margin: 1.0,
            switch_after_s: 0.5,
            still: true,
            still_margin: 0.25,
            still_exit_llr: 15.0,
        }
    }
}

/// A bank of filters that differ in spin prior, plus one that assumes a parked target.
#[derive(Clone, Debug)]
pub struct ArmorTracker {
    p: TrackerParams,
    filters: Vec<ArmorEkf>,
    scores: Vec<f64>,
    worse_since: Vec<Option<f64>>,
    lead: usize,
    still_cusum: f64,
    /// The filter about to take the lead, and since when.
    challenger: Option<(usize, f64)>,
}

impl ArmorTracker {
    pub fn new(seen: &Sighting, params: &TrackerParams) -> Self {
        let moving = params.spin_priors.iter().map(|&w| EkfParams {
            spin_prior: w,
            spin_prior_std: params.prior_std,
            still: false,
            ..params.ekf.clone()
        });
        let still = params.still.then(|| EkfParams {
            spin_prior: 0.0,
            spin_prior_std: 0.0,
            still: true,
            ..params.ekf.clone()
        });
        let filters: Vec<_> = moving
            .chain(still)
            .map(|p| ArmorEkf::new(seen, &p))
            .collect();
        Self {
            p: params.clone(),
            scores: Vec::new(),
            worse_since: vec![None; filters.len()],
            filters,
            lead: 0,
            still_cusum: 0.0,
            challenger: None,
        }
    }

    pub fn best(&self) -> &ArmorEkf {
        &self.filters[self.lead]
    }

    pub fn lead(&self) -> usize {
        self.lead
    }

    pub fn scores(&self) -> &[f64] {
        &self.scores
    }

    pub fn state(&self) -> &State {
        &self.best().state
    }

    pub fn predicted(&self, t: f64) -> (State, Cov) {
        self.best().predicted(t)
    }

    pub fn step(&mut self, seen: &Sighting, gate: &Gate) -> StepResult {
        let n = self.filters.len();
        let mut results = Vec::with_capacity(n);
        let mut nlls = Vec::with_capacity(n);
        for filter in &mut self.filters {
            results.push(filter.step(seen, gate));
            // Clamped: one wild sample must not decide. Not f64::min, which would hide a NaN.
            let nis = if gate.nis < filter.last_nis {
                gate.nis
            } else {
                filter.last_nis
            };
            nlls.push(nis + filter.last_logdet);
        }
        if self.scores.is_empty() {
            self.scores.clone_from(&nlls);
        } else {
            for (score, nll) in self.scores.iter_mut().zip(&nlls) {
                *score += self.p.alpha * (nll - *score);
            }
        }
        self.leave_still(&nlls);
        self.challenge(seen.t_sec);
        self.reseed(seen.t_sec);
        results[self.lead]
    }

    fn leave_still(&mut self, nlls: &[f64]) {
        if !self.best().p.still {
            return;
        }
        let moving = || (0..self.filters.len()).filter(|&i| !self.filters[i].p.still);
        let Some(rival) = first_min(moving(), |i| nlls[i]) else {
            return;
        };
        self.still_cusum = (self.still_cusum + nlls[self.lead] - nlls[rival]).max(0.0);
        if self.still_cusum > self.p.still_exit_llr {
            let next = first_min(moving(), |i| self.scores[i]);
            self.lead = next.unwrap_or(rival);
            self.challenger = None;
            self.still_cusum = 0.0;
        }
    }

    fn challenge(&mut self, t_sec: f64) {
        let Some(best) = first_min(0..self.filters.len(), |i| self.scores[i]) else {
            return;
        };
        let margin = if self.filters[best].p.still {
            self.p.still_margin
        } else {
            self.p.switch_margin
        };
        if best == self.lead || self.scores[best] > self.scores[self.lead] - margin {
            self.challenger = None;
            return;
        }
        match self.challenger {
            Some((i, since)) if i == best => {
                if t_sec - since >= self.p.switch_after_s {
                    self.lead = best;
                    self.challenger = None;
                }
            }
            _ => self.challenger = Some((best, t_sec)),
        }
    }

    /// Restarts filters that stay far behind the leader from the leader's state.
    fn reseed(&mut self, t_sec: f64) {
        let leader = self.best();
        let (state, cov, leader_t) = (leader.state, leader.cov, leader.t_sec);
        let best_score = self.scores[self.lead];
        for (i, f) in self.filters.iter_mut().enumerate() {
            if i == self.lead
                || self
                    .challenger
                    .is_some_and(|(challenger, _)| challenger == i)
                || self.scores[i] < best_score + self.p.reseed_margin
            {
                self.worse_since[i] = None;
                continue;
            }
            let Some(since) = self.worse_since[i] else {
                self.worse_since[i] = Some(t_sec);
                continue;
            };
            if t_sec - since < self.p.reseed_after_s {
                continue;
            }
            f.state = state;
            f.state[W] = f.p.spin_prior;
            f.state[R] = f.p.radius;
            f.state[OTHER_R] = f.p.radius;
            f.cov = cov;
            for index in [W, R, OTHER_R] {
                zero_rows_cols(&mut f.cov, index, 1);
            }
            f.cov[(W, W)] = f.p.spin_prior_std * f.p.spin_prior_std;
            let r_var = f.p.radius_prior_std * f.p.radius_prior_std;
            f.cov[(R, R)] = r_var;
            f.cov[(OTHER_R, OTHER_R)] = r_var;
            f.pin_still();
            f.t_sec = leader_t;
            self.scores[i] = best_score + self.p.reseed_margin / 2.0;
            self.worse_since[i] = None;
        }
    }
}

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
//! Where the gun looks while no target is assigned. Times are seconds; yaws and points are in raw
//! odom.

use std::f64::consts::{PI, TAU};

pub type Vector3 = [f64; 3];

/// Floored modulo, with `b`'s sign.
pub fn py_mod(a: f64, b: f64) -> f64 {
    let r = a % b;
    if r == 0.0 {
        0f64.copysign(b)
    } else if (b < 0.0) != (r < 0.0) {
        r + b
    } else {
        r
    }
}

pub fn wrap_to_pi(a: f64) -> f64 {
    py_mod(a + PI, TAU) - PI
}

#[derive(Clone, Debug, Default)]
pub struct LatencyStat {
    count: u32,
    mean: f64,
}

impl LatencyStat {
    pub fn add(&mut self, sample_s: f64) {
        self.count += 1;
        self.mean += (sample_s - self.mean) / f64::from(self.count);
    }

    pub fn count(&self) -> u32 {
        self.count
    }

    pub fn mean(&self) -> f64 {
        self.mean
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    LastEnemy,
    Hit,
    LidarTrack,
    Zone,
    Hold,
}

#[derive(Clone, Debug, Default)]
pub struct IdleLook {
    last_target_s: Option<f64>,
    last_hit_s: Option<f64>,
    yaw: Option<f64>,
    desired_yaw: Option<f64>,
    last_enemy: Vector3,
    last_step_s: f64,
}

impl IdleLook {
    pub fn source(&self, now_s: f64, timeout_s: f64, hold: bool, lidar_track: bool) -> Source {
        let enemy = self
            .last_target_s
            .filter(|last| now_s - last <= timeout_s + 3.0);
        let hit = self.last_hit_s.filter(|last| now_s - last <= 2.0);
        match (hit, enemy) {
            (Some(_), None) => Source::Hit,
            (Some(hit), Some(enemy)) if hit > enemy => Source::Hit,
            (_, Some(_)) => Source::LastEnemy,
            _ if lidar_track => Source::LidarTrack,
            _ if hold => Source::Hold,
            _ => Source::Zone,
        }
    }

    pub fn target_seen(&mut self, stamp_s: f64, point: Vector3) {
        self.last_target_s = Some(stamp_s);
        self.last_enemy = point;
        self.reset();
    }

    pub fn hit(&mut self, stamp_s: f64) {
        self.last_hit_s = Some(stamp_s);
        self.reset();
    }

    pub fn reset(&mut self) {
        self.yaw = None;
        self.desired_yaw = None;
    }

    pub fn last_enemy(&self) -> Vector3 {
        self.last_enemy
    }

    /// Turns from `gun_yaw` towards `desired` at `rate_rad_s`, ignoring direction changes smaller
    /// than `switch_rad`.
    pub fn point(
        &mut self,
        now_s: f64,
        gun: Vector3,
        gun_yaw: f64,
        desired: Vector3,
        rate_rad_s: f64,
        switch_rad: f64,
    ) -> Vector3 {
        let (dx, dy) = (desired[0] - gun[0], desired[1] - gun[1]);
        let bearing = dy.atan2(dx);
        let goal = match self.desired_yaw {
            Some(held) if wrap_to_pi(bearing - held).abs() < switch_rad => held,
            _ => bearing,
        };
        self.desired_yaw = Some(goal);
        let (from, dt) = match self.yaw {
            None => (gun_yaw, 0.0),
            Some(yaw) => (yaw, (now_s - self.last_step_s).max(0.0)),
        };
        let step = rate_rad_s * dt;
        // Not f64::clamp, which panics on a NaN step.
        let turn = wrap_to_pi(goal - from).min(step).max(-step);
        let yaw = wrap_to_pi(from + turn);
        self.yaw = Some(yaw);
        self.last_step_s = now_s;
        let range = (dx * dx + dy * dy).sqrt().max(1.0);
        [
            gun[0] + range * yaw.cos(),
            gun[1] + range * yaw.sin(),
            desired[2],
        ]
    }
}

pub fn enemy_zone(blue: bool, red: [f64; 2], blue_start: [f64; 2], height: f64) -> Vector3 {
    let [x, y] = if blue { red } else { blue_start };
    [x, y, height]
}

#[cfg(test)]
mod tests;

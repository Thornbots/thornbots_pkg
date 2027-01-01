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

#[derive(Clone, Copy, Debug)]
struct OdomSample {
    t: f64,
    x: f64,
    y: f64,
    vx: f64,
    vy: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct RelocalizeCommand {
    pub x: f64,
    pub y: f64,
    /// On the /odom stamps' clock.
    pub apply_t: f64,
    pub error_m: f64,
    pub std_m: f64,
}

/// One localization fix in the map frame.
#[derive(Clone, Copy, Debug)]
pub struct Fix {
    pub t: f64,
    pub x: f64,
    pub y: f64,
    /// Largest xy eigenvalue, m^2.
    pub var_xy: f64,
    pub yaw: f64,
    pub yaw_var: f64,
}

#[derive(Clone, Debug)]
pub struct Params {
    pub error_threshold_m: f64,
    pub n_sigma: f64,
    pub max_std_m: f64,
    pub uart_latency_s: f64,
    pub mcb_read_delay_s: f64,
    pub latency_std_s: f64,
    pub hold_off_s: f64,
    pub history_s: f64,
    pub max_pose_age_s: f64,
    pub absolute_policy: bool,
    pub max_jump_m: f64,
    pub max_step_m: f64,
    pub max_start_error_m: f64,
    /// Keep off: an MCB reboot also loses the heading, which nothing here checks.
    pub recover_after_reboot: bool,
    pub max_reboot_error_m: f64,
    /// Extra radius: last speed x this.
    pub reboot_coast_s: f64,
    pub startup_span_s: f64,
    pub startup_spread_m: f64,
    pub refresh_s: f64,
    pub resend_count: u32,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            error_threshold_m: 0.05,
            n_sigma: 3.0,
            // The EKF's std reaches about 0.12 m between scan fixes, so a lower limit blocks normal fixes.
            max_std_m: 0.15,
            uart_latency_s: 0.005,
            mcb_read_delay_s: 0.002,
            latency_std_s: 0.003,
            hold_off_s: 0.3,
            history_s: 1.0,
            max_pose_age_s: 0.2,
            absolute_policy: false,
            max_jump_m: 1.0,
            max_step_m: 0.3,
            max_start_error_m: 1.0,
            recover_after_reboot: false,
            max_reboot_error_m: 0.5,
            reboot_coast_s: 0.0,
            startup_span_s: 0.1,
            startup_spread_m: 0.15,
            refresh_s: 1.0,
            resend_count: 3,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Recovery {
    /// Raw kept its origin (pods caught up).
    same: (f64, f64),
    /// Raw restarted where the robot was (MCB reboot).
    new: (f64, f64),
    radius_m: f64,
}

#[derive(Clone, Copy, Debug)]
struct Startup {
    t: f64,
    offset: (f64, f64),
}

#[derive(Default)]
pub struct Relocalizer {
    p: Params,
    odom: VecDeque<OdomSample>,
    start: Option<(f64, f64)>,
    recovery: Option<Recovery>,
    last_sent_t: Option<f64>,
    sent_offset: (f64, f64),
    /// In force until `apply_t`.
    prior_offset: Option<(f64, f64)>,
    apply_t: f64,
    resends_left: u32,
    last_loc_t: Option<f64>,
    startup: Option<Startup>,
}

fn distance(a: (f64, f64), b: (f64, f64)) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

impl Relocalizer {
    pub fn new(params: Params) -> Self {
        Self {
            p: params,
            ..Default::default()
        }
    }

    pub fn set_start(&mut self, x: f64, y: f64) {
        self.start = Some((x, y));
    }

    pub fn acknowledge(&mut self, t: f64) {
        if self.last_sent_t.is_some_and(|sent| t > sent) {
            self.resends_left = 0;
        }
    }

    fn reset_odom(&mut self, last: OdomSample, next: OdomSample) {
        if next.t < last.t || !self.p.recover_after_reboot {
            self.recovery = None;
        } else if self.last_sent_t.is_some() {
            let (x, y) = self.sent_offset;
            self.recovery = Some(Recovery {
                same: (x, y),
                new: (last.x + x - next.x, last.y + y - next.y),
                radius_m: self.p.max_reboot_error_m
                    + self.p.reboot_coast_s * last.vx.hypot(last.vy),
            });
        } else if let Some(recovery) = &mut self.recovery {
            recovery.new.0 += last.x - next.x;
            recovery.new.1 += last.y - next.y;
        }
        self.odom.clear();
        self.last_sent_t = None;
        self.prior_offset = None;
        self.sent_offset = (0.0, 0.0);
        self.resends_left = 0;
        self.last_loc_t = None;
        self.startup = None;
    }

    fn plausible_start(&self, offset: (f64, f64)) -> bool {
        self.start
            .is_some_and(|start| distance(offset, start) <= self.p.max_start_error_m)
            || self.recovery.is_some_and(|recovery| {
                distance(offset, recovery.same) <= self.p.max_reboot_error_m
                    || distance(offset, recovery.new) <= recovery.radius_m
            })
    }

    pub fn add_odom(&mut self, t: f64, x: f64, y: f64, vx: f64, vy: f64) {
        let next = OdomSample { t, x, y, vx, vy };
        if let Some(&last) = self.odom.back() {
            if t < last.t || distance((x, y), (last.x, last.y)) > 1.0 {
                self.reset_odom(last, next);
            }
        }
        self.odom.push_back(next);
        let oldest = t - self.p.history_s;
        while self.odom.front().is_some_and(|first| first.t < oldest) {
            self.odom.pop_front();
        }
    }

    /// Extrapolates up to 0.1 s past the newest sample.
    pub fn odom_at(&self, t: f64) -> Option<(f64, f64)> {
        let (first, last) = (self.odom.front()?, self.odom.back()?);
        if t < first.t || t > last.t + 0.1 {
            return None;
        }
        if t > last.t {
            let ahead = t - last.t;
            return Some((last.x + last.vx * ahead, last.y + last.vy * ahead));
        }
        let i = self.odom.partition_point(|sample| sample.t < t);
        let b = self.odom.get(i)?;
        if i == 0 || b.t == t {
            return Some((b.x, b.y));
        }
        let a = self.odom[i - 1];
        let f = (t - a.t) / (b.t - a.t);
        Some((a.x + f * (b.x - a.x), a.y + f * (b.y - a.y)))
    }

    pub fn navigation_at(&self, t: f64) -> Option<(f64, f64)> {
        let raw = self.odom_at(t)?;
        self.last_sent_t?;
        let offset = if t < self.apply_t {
            self.prior_offset?
        } else {
            self.sent_offset
        };
        Some((raw.0 + offset.0, raw.1 + offset.1))
    }

    /// `now` is the send time on the /odom stamps' clock.
    pub fn decide(&mut self, fix: &Fix, now: f64) -> Option<RelocalizeCommand> {
        let finite = [fix.t, fix.x, fix.y, fix.var_xy, now, fix.yaw, fix.yaw_var]
            .iter()
            .all(|v| v.is_finite());
        let last = self.odom.back().copied().filter(|last| {
            finite
                && fix.var_xy >= 0.0
                && fix.yaw_var >= 0.0
                && now - fix.t <= self.p.max_pose_age_s
                && fix.t - now <= 0.05
                && now - last.t <= self.p.max_pose_age_s
        });
        let Some(last) = last else {
            self.startup = None;
            return None;
        };
        if let Some(sent) = self.last_sent_t {
            if now - sent < self.p.hold_off_s || self.last_loc_t.is_some_and(|t| fix.t <= t) {
                return None;
            }
        }
        let at_fix = self.odom_at(fix.t)?;
        let apply_t = now + self.p.uart_latency_s + self.p.mcb_read_delay_s;
        let horizon = apply_t - last.t;
        let raw = (last.x + last.vx * horizon, last.y + last.vy * horizon);
        let (rx, ry) = (raw.0 - at_fix.0, raw.1 - at_fix.1);
        let std_m = (fix.var_xy + fix.yaw_var * (rx * rx + ry * ry))
            .sqrt()
            .hypot(last.vx.hypot(last.vy) * self.p.latency_std_s);
        if std_m > self.p.max_std_m {
            self.startup = None;
            return None;
        }
        // Rotate displacement into map, not the firmware's held offset or raw aim axes.
        let (s, c) = (fix.yaw.sin(), fix.yaw.cos());
        let mut offset = (
            fix.x + c * rx - s * ry - raw.0,
            fix.y + s * rx + c * ry - raw.1,
        );
        let error = distance(offset, self.sent_offset);
        if self.p.absolute_policy && self.last_sent_t.is_none() {
            if !self.plausible_start((fix.x - at_fix.0, fix.y - at_fix.1)) {
                self.startup = None;
                return None;
            }
            match self.startup {
                Some(startup) if distance(offset, startup.offset) <= self.p.startup_spread_m => {
                    if fix.t - startup.t < self.p.startup_span_s {
                        return None;
                    }
                }
                _ => {
                    self.startup = Some(Startup { t: fix.t, offset });
                    return None;
                }
            }
        }
        let resent = self.p.absolute_policy && self.last_sent_t.is_some();
        if resent && error > self.p.max_jump_m {
            return None;
        }
        let changed = error > self.p.error_threshold_m.max(self.p.n_sigma * std_m);
        let refresh = self.p.absolute_policy
            && self
                .last_sent_t
                .is_some_and(|sent| now - sent >= self.p.refresh_s);
        let first_absolute = self.p.absolute_policy && self.last_sent_t.is_none();
        if !changed && self.resends_left == 0 && !refresh && !first_absolute {
            return None;
        }
        if changed || self.last_sent_t.is_none() {
            self.resends_left = self.p.resend_count;
        } else {
            self.resends_left = self.resends_left.saturating_sub(1);
        }
        if resent && error > self.p.max_step_m {
            let scale = self.p.max_step_m / error;
            let held = self.sent_offset;
            offset = (
                held.0 + scale * (offset.0 - held.0),
                held.1 + scale * (offset.1 - held.1),
            );
        }
        self.recovery = None;
        self.prior_offset = self.last_sent_t.map(|_| self.sent_offset);
        self.last_sent_t = Some(now);
        self.last_loc_t = Some(fix.t);
        self.apply_t = apply_t;
        self.sent_offset = offset;
        Some(RelocalizeCommand {
            x: raw.0 + offset.0,
            y: raw.1 + offset.1,
            apply_t,
            error_m: error,
            std_m,
        })
    }
}

#[cfg(test)]
mod tests;

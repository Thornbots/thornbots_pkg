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

#[track_caller]
fn near(a: f64, b: f64, tolerance: f64) {
    assert!((a - b).abs() <= tolerance, "{a} is not {b}");
}

#[test]
fn latency_running_mean() {
    let mut stat = LatencyStat::default();
    for sample in [0.05, 0.07, 0.06] {
        stat.add(sample);
    }
    assert_eq!(stat.count(), 3);
    near(stat.mean(), 0.06, 1e-6 * 0.06);
}

#[test]
fn priority_uses_newer_enemy_or_hit_and_expires_to_zone_or_hold() {
    let mut look = IdleLook::default();
    assert_eq!(look.source(1.0, 0.5, false, false), Source::Zone);
    assert_eq!(look.source(1.0, 0.5, true, false), Source::Hold);
    look.target_seen(1.0, [2.0, 3.0, 0.15]);
    assert_eq!(look.source(4.4, 0.5, false, false), Source::LastEnemy);
    assert_eq!(look.source(4.6, 0.5, false, false), Source::Zone);
    look.hit(2.0);
    assert_eq!(look.source(2.1, 0.5, false, false), Source::Hit);
    look.target_seen(2.2, [3.0, 4.0, 0.15]);
    assert_eq!(look.source(2.3, 0.5, false, false), Source::LastEnemy);
    assert_eq!(look.last_enemy()[0], 3.0);
    look.hit(5.5);
    assert_eq!(look.source(6.0, 0.5, false, false), Source::Hit);
    assert_eq!(look.source(7.6, 0.5, false, false), Source::Zone);
}

#[test]
fn a_lidar_track_outranks_only_zone_and_hold() {
    let mut look = IdleLook::default();
    assert_eq!(look.source(1.0, 0.0, false, true), Source::LidarTrack);
    assert_eq!(look.source(1.0, 0.0, true, true), Source::LidarTrack);
    look.hit(1.0);
    assert_eq!(look.source(3.0, 0.0, false, true), Source::Hit);
    look.target_seen(2.0, [1.0, 0.0, 0.0]);
    assert_eq!(look.source(5.0, 0.0, false, true), Source::LastEnemy);
    assert_eq!(look.source(5.01, 0.0, false, true), Source::LidarTrack);
}

#[test]
fn rate_caps_wraps_and_ignores_small_direction_changes() {
    let mut look = IdleLook::default();
    let mut step = |now, desired| look.point(now, [0.0, 0.0, 0.3], 0.0, desired, 0.5, PI / 6.0);
    let bearing = |p: Vector3| p[1].atan2(p[0]);
    step(0.0, [0.0, 3.0, 0.15]);
    near(bearing(step(0.2, [0.0, 3.0, 0.15])), 0.1, 1e-9);
    near(bearing(step(4.0, [0.0, 3.0, 0.15])), FRAC_PI_2, 1e-9);
    near(bearing(step(5.0, [-0.3, 3.0, 0.15])), FRAC_PI_2, 1e-9);
    let p = step(6.0, [-3.0, 0.0, 0.15]);
    near(bearing(p), FRAC_PI_2 + 0.5, 1e-9);
    assert_eq!(p[2], 0.15);
}

#[test]
fn enemy_zone_is_the_other_teams_start() {
    let (red, blue) = ([-2.7, 0.6], [4.1, -1.2]);
    assert_eq!(enemy_zone(false, red, blue, 0.15), [4.1, -1.2, 0.15]);
    assert_eq!(enemy_zone(true, red, blue, 0.15), [-2.7, 0.6, 0.15]);
}

#[test]
fn wrap_to_pi_is_half_open() {
    assert_eq!(wrap_to_pi(0.0), 0.0);
    assert_eq!(wrap_to_pi(PI), -PI);
    assert_eq!(wrap_to_pi(-PI), -PI);
    near(wrap_to_pi(3.0 * PI / 2.0), -FRAC_PI_2, 1e-12);
    near(wrap_to_pi(-5.0 * PI / 2.0), -FRAC_PI_2, 1e-12);
}

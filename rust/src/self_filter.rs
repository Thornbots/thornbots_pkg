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

use std::f64::consts::TAU;

use ros_env::sensor_msgs::msg::LaserScan;

/// Blanks the rays from `start` to `end` (rad, counterclockwise), where the robot sees itself.
pub fn blank_sector(scan: &mut LaserScan, start: f64, end: f64) {
    let (start, end) = (start.rem_euclid(TAU), end.rem_euclid(TAU));
    let angle_min = f64::from(scan.angle_min);
    let increment = f64::from(scan.angle_increment);
    for (i, range) in scan.ranges.iter_mut().enumerate() {
        let angle = (angle_min + i as f64 * increment).rem_euclid(TAU);
        let inside = if start <= end {
            start <= angle && angle <= end
        } else {
            start <= angle || angle <= end
        };
        if inside {
            *range = f32::INFINITY;
            if let Some(intensity) = scan.intensities.get_mut(i) {
                *intensity = 0.0;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn blanked(start: f64, end: f64, intensities: usize) -> (Vec<usize>, LaserScan) {
        let mut scan = LaserScan {
            angle_min: -3.0,
            angle_increment: 1.0,
            ranges: vec![1.0; 7],
            intensities: vec![9.0; intensities],
            ..Default::default()
        };
        blank_sector(&mut scan, start, end);
        let hit = (0..7).filter(|&i| scan.ranges[i].is_infinite()).collect();
        (hit, scan)
    }

    #[test]
    fn sector_may_cross_zero_or_not() {
        assert_eq!(blanked(-1.5, 1.5, 7).0, [2, 3, 4]);
        assert_eq!(blanked(0.5, 2.5, 7).0, [4, 5]);
        assert_eq!(blanked(2.5, -2.5, 7).0, [0, 6]);
    }

    #[test]
    fn short_intensities_are_left_alone() {
        let (hit, scan) = blanked(-1.5, 1.5, 3);
        assert_eq!(hit, [2, 3, 4]);
        assert_eq!(scan.intensities, [9.0, 9.0, 0.0]);
        assert_eq!(scan.ranges[0], 1.0);
    }
}

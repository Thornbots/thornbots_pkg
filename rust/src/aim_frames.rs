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

/// Translation only, m: both odometries are heading-fixed, so their frames differ by no rotation.
pub type Position = [f64; 3];

#[derive(Default)]
pub struct AimFrames {
    raw: VecDeque<(f64, Position)>,
    pending: VecDeque<(i64, Position)>,
}

fn zip(a: Position, b: Position, f: impl Fn(f64, f64) -> f64) -> Position {
    std::array::from_fn(|i| f(a[i], b[i]))
}

impl AimFrames {
    pub fn add_raw(&mut self, stamp: f64, position: Position) {
        if let Some(&(last, previous)) = self.raw.back() {
            let step = zip(position, previous, |a, b| (a - b) * (a - b));
            // A >1 m step is a discontinuity: never interpolate across it.
            if stamp < last || step.iter().sum::<f64>().sqrt() > 1.0 {
                self.raw.clear();
                self.pending.clear();
            }
        }
        match self.raw.back_mut() {
            Some(last) if last.0 == stamp => last.1 = position,
            _ => self.raw.push_back((stamp, position)),
        }
        while self.raw.len() > 2 && self.raw[1].0 < stamp - 5.0 {
            self.raw.pop_front();
        }
    }

    pub fn too_old(&self, stamp: f64) -> bool {
        self.raw.front().is_some_and(|first| stamp < first.0)
    }

    pub fn navigation_to_aim(&self, stamp: f64, navigation: Position) -> Option<Position> {
        if self.too_old(stamp) {
            return None;
        }
        let i = self.raw.iter().position(|sample| sample.0 >= stamp)?;
        let (after, position) = self.raw[i];
        let raw = if after == stamp {
            position
        } else {
            let (before, earlier) = self.raw[i - 1];
            let fraction = (stamp - before) / (after - before);
            zip(earlier, position, |a, b| {
                a * (1.0 - fraction) + b * fraction
            })
        };
        Some(zip(navigation, raw, |a, b| a - b))
    }

    pub fn add_navigation(&mut self, stamp_ns: i64, position: Position) {
        // Clock reset: a late old-epoch sample would block the queue.
        if self.pending.back().is_some_and(|last| stamp_ns < last.0) {
            self.pending.clear();
        }
        self.pending.push_back((stamp_ns, position));
        if self.pending.len() > 100 {
            self.pending.pop_front();
        }
    }

    pub fn take_navigation(&mut self) -> Vec<(i64, Position)> {
        let mut out = Vec::new();
        while let Some(&(stamp_ns, position)) = self.pending.front() {
            let stamp = stamp_ns as f64 * 1e-9;
            if !self.too_old(stamp) {
                let Some(correction) = self.navigation_to_aim(stamp, position) else {
                    break;
                };
                out.push((stamp_ns, correction));
            }
            self.pending.pop_front();
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(x: f64, y: f64) -> Position {
        [x, y, 0.0]
    }

    fn assert_near(a: Position, b: Position) {
        assert!(zip(a, b, |a, b| (a - b).abs()).iter().all(|d| *d < 1e-12));
    }

    #[test]
    fn correction_moves_raw_onto_navigation() {
        let mut frames = AimFrames::default();
        let raw = at(4.0, 1.0);
        frames.add_raw(1.0, raw);
        for navigation in [at(-2.0, 3.0), at(8.0, -4.0)] {
            let correction = frames.navigation_to_aim(1.0, navigation).unwrap();
            assert_near(zip(correction, raw, |a, b| a + b), navigation);
        }
    }

    #[test]
    fn uses_interpolated_raw_pose_at_navigation_stamp() {
        let mut frames = AimFrames::default();
        frames.add_raw(1.0, at(1.0, 2.0));
        frames.add_raw(2.0, at(1.2, 2.4));
        let correction = frames.navigation_to_aim(1.5, at(7.0, 8.0)).unwrap();
        assert_near(correction, at(5.9, 5.8));
    }

    #[test]
    fn never_interpolates_across_a_raw_discontinuity() {
        let mut frames = AimFrames::default();
        frames.add_raw(1.0, at(0.0, 0.0));
        frames.add_navigation(1_010_000_000, at(0.0, 0.0));
        frames.add_raw(1.02, at(2.0, 0.0));
        assert!(frames.navigation_to_aim(1.01, at(0.0, 0.0)).is_none());
        assert!(frames.take_navigation().is_empty());
        assert!(frames.navigation_to_aim(1.02, at(2.0, 0.0)).is_some());
    }

    #[test]
    fn clock_reset_drops_pending_navigation_from_the_previous_epoch() {
        let mut frames = AimFrames::default();
        frames.add_raw(10.0, at(0.0, 0.0));
        frames.add_navigation(11_000_000_000, at(0.5, 0.0));
        assert!(frames.take_navigation().is_empty());
        frames.add_raw(0.0, at(0.0, 0.0));
        frames.add_raw(11.0, at(0.0, 0.0));
        assert!(frames.take_navigation().is_empty());
        frames.add_navigation(11_000_000_000, at(0.5, 0.0));
        assert_eq!(frames.take_navigation(), [(11_000_000_000, at(0.5, 0.0))]);
    }

    #[test]
    fn late_old_epoch_navigation_cannot_block_the_new_epoch() {
        let mut frames = AimFrames::default();
        frames.add_raw(10.0, at(0.0, 0.0));
        frames.add_raw(0.5, at(0.0, 0.0));
        frames.add_navigation(11_000_000_000, at(0.5, 0.0));
        frames.add_navigation(1_000_000_000, at(0.2, 0.0));
        frames.add_raw(1.5, at(0.0, 0.0));
        assert_eq!(frames.take_navigation(), [(1_000_000_000, at(0.2, 0.0))]);
        frames.add_raw(11.0, at(0.0, 0.0));
        assert!(frames.take_navigation().is_empty());
    }

    #[test]
    fn rejects_missing_stale_and_future_raw_pose() {
        let origin = at(0.0, 0.0);
        let mut frames = AimFrames::default();
        assert!(frames.navigation_to_aim(1.0, origin).is_none());
        frames.add_raw(1.0, origin);
        assert!(frames.navigation_to_aim(0.9, origin).is_none());
        assert!(frames.navigation_to_aim(1.1, origin).is_none());
        frames.add_raw(2.0, origin);
        frames.add_raw(8.0, origin);
        assert!(frames.too_old(1.0));
        frames.add_raw(0.0, origin);
        assert!(frames.navigation_to_aim(2.0, origin).is_none());
    }
}

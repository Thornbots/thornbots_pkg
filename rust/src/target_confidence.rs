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
/// A confidence `dt` seconds later. `tau` must have passed [`valid_tau`].
pub fn decay_confidence(q: f64, dt: f64, tau: f64) -> f64 {
    if !q.is_finite() || !dt.is_finite() {
        return 0.0;
    }
    q.clamp(0.0, 1.0) * (-dt.max(0.0) / tau).exp()
}

pub fn valid_tau(tau: f64) -> Result<(), String> {
    if tau.is_finite() && tau > 0.0 {
        Ok(())
    } else {
        Err("confidence_decay_tau_s must be finite and positive".into())
    }
}

/// The best confidence seen, decayed from its capture time.
#[derive(Clone, Debug, Default)]
pub struct TargetConfidence {
    anchor: Option<(f64, f64)>,
}

impl TargetConfidence {
    pub fn reset(&mut self) {
        self.anchor = None;
    }

    pub fn accept(&mut self, q: f64, capture_s: f64, tau: f64) {
        if !q.is_finite() || !capture_s.is_finite() {
            return;
        }
        let q = q.clamp(0.0, 1.0);
        let held = match self.anchor {
            Some((held, t)) if capture_s >= t => decay_confidence(held, capture_s - t, tau),
            _ => 0.0,
        };
        self.anchor = Some((held.max(q), capture_s));
    }

    pub fn at(&self, state_s: f64, tau: f64) -> f64 {
        self.anchor
            .map_or(0.0, |(q, t)| decay_confidence(q, state_s - t, tau))
    }

    pub fn capture(&self) -> Option<f64> {
        self.anchor.map(|(_, t)| t)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[track_caller]
    fn near(a: f64, b: f64) {
        assert!((a - b).abs() <= 1e-15, "{a} is not {b}");
    }

    #[test]
    fn holds_decayed_peak_against_lower_score() {
        let mut c = TargetConfidence::default();
        assert_eq!(c.at(1.0, 0.3), 0.0);
        c.accept(0.8, 1.0, 0.3);
        c.accept(0.7, 1.0, 0.3);
        c.accept(0.9, 1.0, 0.3);
        assert_eq!(c.at(1.0, 0.3), 0.9);
        c.accept(0.4, 1.1, 0.3);
        near(c.at(1.1, 0.3), 0.9 * (-0.1f64 / 0.3).exp());
        c.accept(0.95, 1.2, 0.3);
        assert_eq!(c.at(1.2, 0.3), 0.95);
        c.accept(f64::NAN, 1.3, 0.3);
        assert_eq!(c.capture(), Some(1.2));
    }

    #[test]
    fn capture_decay_continues_without_double_counting() {
        let mut c = TargetConfidence::default();
        c.accept(0.8, 1.0, 0.3);
        near(decay_confidence(c.at(1.1, 0.3), 0.1, 0.3), c.at(1.2, 0.3));
        near(c.at(1.0 + 0.3 * 2f64.ln(), 0.3), 0.4);
        assert_eq!(c.at(0.9, 0.3), 0.8);
        c.reset();
        assert_eq!(c.at(1.0, 0.3), 0.0);
    }

    #[test]
    fn bounded_scores_and_backward_capture() {
        let mut c = TargetConfidence::default();
        c.accept(2.0, 2.0, 0.3);
        assert_eq!(c.at(2.0, 0.3), 1.0);
        c.accept(0.7, 1.0, 0.3);
        assert_eq!(c.at(1.0, 0.3), 0.7);
        c.accept(-1.0, 3.0, 0.6);
        near(c.at(3.0, 0.6), (-2.0f64 / 0.6).exp() * 0.7);
        assert_eq!(decay_confidence(0.8, f64::INFINITY, 0.3), 0.0);
    }
}

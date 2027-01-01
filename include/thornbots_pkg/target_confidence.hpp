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

#ifndef THORNBOTS_PKG__TARGET_CONFIDENCE_HPP_
#define THORNBOTS_PKG__TARGET_CONFIDENCE_HPP_

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <utility>

namespace thornbots_pkg
{
inline double decay_confidence(double q, double dt, double tau)
{
  if (!std::isfinite(tau) || tau <= 0.0) {
    throw std::invalid_argument("confidence_decay_tau_s must be finite and positive");
  }
  if (!std::isfinite(q) || !std::isfinite(dt)) {return 0.0;}
  return std::clamp(q, 0.0, 1.0) * std::exp(-std::max(0.0, dt) / tau);
}

class TargetConfidence
{
public:
  void reset() {anchor_.reset();}
  void accept(double q, double capture_s, double tau)
  {
    decay_confidence(0.0, 0.0, tau);  // validates tau
    if (!std::isfinite(q) || !std::isfinite(capture_s)) {return;}
    const double clamped = std::clamp(q, 0.0, 1.0);
    if (!anchor_ || capture_s < anchor_->second) {
      anchor_ = std::make_pair(clamped, capture_s);
    } else {
      const double held = decay_confidence(anchor_->first, capture_s - anchor_->second, tau);
      anchor_ = std::make_pair(std::max(held, clamped), capture_s);
    }
  }
  double at(double state_s, double tau) const
  {return anchor_ ? decay_confidence(anchor_->first, state_s - anchor_->second, tau) : 0.0;}
  std::optional<double> capture() const
  {return anchor_ ? std::optional<double>(anchor_->second) : std::nullopt;}

private:
  std::optional<std::pair<double, double>> anchor_;
};
}
#endif

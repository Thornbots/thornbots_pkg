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

#ifndef THORNBOTS_PKG__TARGET_MANAGER_CORE_HPP_
#define THORNBOTS_PKG__TARGET_MANAGER_CORE_HPP_

#include <array>
#include <cstdint>
#include <optional>

#include "Eigen/Dense"

namespace thornbots_pkg
{
struct ManagedModel
{
  double state_s = 0.0, detection_s = 0.0, confidence = 0.0;
  uint32_t track_id = 0;
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();
  Eigen::Vector3d panel = Eigen::Vector3d::Zero();
  double yaw = 0.0, yaw_rate = 0.0, yaw_rate_variance = 0.0;
  std::array<double, 2> radius{}, z_offset{};
  std::array<double, 6> variance{};
  bool selected = true, reset = false, usable = true;
};

// A zero std limit disables that check.
struct UncertaintyLimits
{
  double position_std_m = 0.0, velocity_std_mps = 0.0, yaw_rate_std_rps = 0.0;
  double clear_ratio = 1.5;
};

struct ManagerParams
{
  double tau_s, assign_confidence, clear_confidence;
  double drift_m, horizon_s, refresh_s;
  UncertaintyLimits uncertainty{};
};

enum class TargetEvent {None, Assign, Update, Refresh, Clear};
bool sane_model(const ManagedModel & model);
double uncertainty_ratio(const ManagedModel & model, const UncertaintyLimits & limits);
double model_drift(const ManagedModel & held, const ManagedModel & current,
  double now_s, double horizon_s);

// Drift uses the MCB's constant acceleration and rigid spin, not the EKF's Singer model.
class TargetManager
{
public:
  explicit TargetManager(const ManagerParams & params);
  TargetEvent consume(const ManagedModel & model, double now_s);
  TargetEvent tick(double now_s);
  bool assigned() const {return held_.has_value();}
  uint32_t released_track() const {return released_track_;}
  bool clear_before_assign() const {return clear_before_assign_;}

private:
  TargetEvent evaluate(double now_s);
  TargetEvent clear();
  ManagerParams params_;
  std::optional<ManagedModel> candidate_, held_;
  std::optional<double> last_now_;
  double last_sent_s_ = 0.0;
  uint32_t released_track_ = 0;
  bool clear_before_assign_ = false;
};
}
#endif

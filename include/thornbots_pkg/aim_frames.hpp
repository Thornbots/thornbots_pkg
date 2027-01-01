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
#ifndef THORNBOTS_PKG__AIM_FRAMES_HPP_
#define THORNBOTS_PKG__AIM_FRAMES_HPP_

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <utility>
#include <vector>

#include <Eigen/Geometry>

namespace thornbots_pkg
{

class AimFrames
{
public:
  void add_raw(double stamp, const Eigen::Isometry3d & pose);
  std::optional<Eigen::Isometry3d> navigation_to_aim(
    double stamp, const Eigen::Isometry3d & navigation_pose) const;
  bool too_old(double stamp) const;
  void add_navigation(int64_t stamp_ns, const Eigen::Isometry3d & pose);
  std::vector<std::pair<int64_t, Eigen::Isometry3d>> take_navigation();

private:
  std::deque<std::pair<double, Eigen::Isometry3d>> raw_;
  std::deque<std::pair<int64_t, Eigen::Isometry3d>> pending_;
};

}
#endif

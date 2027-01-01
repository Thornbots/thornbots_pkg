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

#ifndef THORNBOTS_PKG__POINT_TO_CV_TARGET_CORE_HPP_
#define THORNBOTS_PKG__POINT_TO_CV_TARGET_CORE_HPP_

#include <optional>

#include "Eigen/Dense"

namespace thornbots_pkg
{

using Eigen::Vector3d;

double py_mod(double a, double b);

class LatencyStat
{
public:
  void add(double sample_s);
  int count() const {return count_;}
  double mean() const {return mean_;}

private:
  int count_ = 0;
  double mean_ = 0.0;
};

double wrap_to_pi(double a);

// Times are capture/event seconds; yaw and points are in raw odom.
class IdleLook
{
public:
  enum class Source {LastEnemy, Hit, LidarTrack, Zone, Hold};
  Source source(
    double now_s, double target_timeout_s, bool hold, bool lidar_track = false) const;
  void target_seen(double stamp_s, const Vector3d & point);
  void hit(double stamp_s) {last_hit_s_ = stamp_s; reset();}
  void reset() {yaw_.reset(); desired_yaw_.reset();}
  Vector3d point(double now_s, const Vector3d & gun, double gun_yaw,
    const Vector3d & desired, double rate_rad_s, double switch_rad);
  const Vector3d & last_enemy() const {return last_enemy_;}

private:
  std::optional<double> last_target_s_, last_hit_s_, yaw_, desired_yaw_;
  Vector3d last_enemy_ = Vector3d::Zero();
  double last_step_s_ = 0.0;
};

Vector3d enemy_zone(
  bool blue, double red_x, double red_y, double blue_x, double blue_y, double height);

}

#endif

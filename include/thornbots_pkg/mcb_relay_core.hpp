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

#ifndef THORNBOTS_PKG__MCB_RELAY_CORE_HPP_
#define THORNBOTS_PKG__MCB_RELAY_CORE_HPP_

#include <deque>
#include <optional>
#include <utility>

namespace thornbots_pkg
{

struct OdomSample
{
  double t, x, y, vx, vy;
};

struct RelocalizeCommand
{
  double x, y;
  double apply_t;  // on the /odom stamps' clock
  double error_m, std_m;
};

class Relocalizer
{
public:
  struct Params
  {
    double error_threshold_m = 0.05;
    double n_sigma = 3.0;
    // The EKF's std reaches about 0.12 m between scan fixes, so a lower limit blocks normal fixes.
    double max_std_m = 0.15;
    double uart_latency_s = 0.005;
    double mcb_read_delay_s = 0.002;
    double latency_std_s = 0.003;
    double hold_off_s = 0.3;
    double history_s = 1.0;
    double max_pose_age_s = 0.2;
    bool absolute_policy = false;
    double max_jump_m = 1.0;
    double max_step_m = 0.3;
    double max_start_error_m = 1.0;
    // Keep off: an MCB reboot also loses the heading, which nothing here checks.
    bool recover_after_reboot = false;
    double max_reboot_error_m = 0.5;
    double reboot_coast_s = 0.0;  // extra radius: last speed x this
    double startup_span_s = 0.1;
    double startup_spread_m = 0.15;
    double refresh_s = 1.0;
    unsigned resend_count = 3;
  };

  Relocalizer() = default;
  explicit Relocalizer(const Params & params)
  : p_(params) {}

  void set_start(double x, double y) {start_ = std::make_pair(x, y);}

  void add_odom(double t, double x, double y, double vx, double vy);

  std::optional<std::pair<double, double>> odom_at(double t, double max_ahead_s = 0.1) const;

  // loc_var_xy: largest xy eigenvalue, m^2. now: send time on the /odom stamps' clock.
  std::optional<RelocalizeCommand> decide(
    double loc_t, double loc_x, double loc_y, double loc_var_xy, double now,
    double map_yaw = 0.0, double yaw_var = 0.0);

  void acknowledge(double t) {if (last_sent_t_ && t > *last_sent_t_) {resends_left_ = 0;}}

  std::optional<std::pair<double, double>> navigation_at(double t) const;

  const Params & params() const {return p_;}
  size_t odom_size() const {return odom_.size();}

private:
  struct Recovery
  {
    double same_x, same_y;  // raw kept its origin (pods caught up)
    double new_x, new_y;    // raw restarted where the robot was (MCB reboot)
    double radius_m;
  };
  void reset_odom(const OdomSample & next);
  bool plausible_start(double offset_x, double offset_y) const;

  Params p_;
  std::deque<OdomSample> odom_;
  std::optional<std::pair<double, double>> start_;
  std::optional<Recovery> recovery_;
  std::optional<double> last_sent_t_;
  double sent_offset_x_ = 0.0, sent_offset_y_ = 0.0;
  unsigned resends_left_ = 0;
  bool has_prior_ = false;
  std::optional<double> last_loc_t_, startup_t_;
  double candidate_x_ = 0.0, candidate_y_ = 0.0;
  double prior_offset_x_ = 0.0, prior_offset_y_ = 0.0, apply_t_ = 0.0;
};

}

#endif

// Copyright 2026 Thornbots
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Relocalize decision for mcb_relay (no rclcpp).
//
// Predict an absolute field fix with rotated raw displacement, then hold a
// translation-only offset just as firmware does. See README.md#mcb_relay.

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
  double apply_t;  // when the MCB should adopt (x, y), on the /odom stamps' clock
  double error_m, std_m;
};

// Buffers /odom and decides when and what to relocalize the MCB to.
class Relocalizer
{
public:
  struct Params
  {
    double error_threshold_m = 0.05;
    double n_sigma = 3.0;
    // Fallback input is the EKF, whose std regrows from 0.02 m after each scan fix
    // (0.08 m^2/s): up to 0.12 m between fixes, past 0.15 m 0.28 s after the last one.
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
    // After a raw odometry reset, also accept a fix near the last accepted position.
    // Off: the MCB also restarts its heading, which these gates do not check.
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

  // Referee-selected field start: only a startup plausibility prior.
  void set_start(double x, double y) {start_ = std::make_pair(x, y);}

  // Record one /odom sample. A stamp going backwards or a > 1 m step clears the history
  // and startup state; the step alone keeps where the robot was, for recovery.
  void add_odom(double t, double x, double y, double vx, double vy);

  // (x, y) of /odom at t: interpolated, extrapolated up to max_ahead_s, else nullopt.
  std::optional<std::pair<double, double>> odom_at(double t, double max_ahead_s = 0.1) const;

  // loc_var_xy is localization's largest xy covariance eigenvalue (m^2); now is
  // the send time on the /odom stamps' clock. Returns what to send, or nullopt.
  std::optional<RelocalizeCommand> decide(
    double loc_t, double loc_x, double loc_y, double loc_var_xy, double now,
    double map_yaw = 0.0, double yaw_var = 0.0);

  // Ignore acknowledgements that predate the latest send.
  void acknowledge(double t) {if (last_sent_t_ && t > *last_sent_t_) {resends_left_ = 0;}}

  // Nominal held firmware position after estimated application; absent before startup.
  std::optional<std::pair<double, double>> navigation_at(double t) const;

  const Params & params() const {return p_;}
  size_t odom_size() const {return odom_.size();}

private:
  // Navigation-minus-raw offsets that fit the last accepted fix after a raw reset.
  struct Recovery
  {
    double same_x, same_y;  // raw kept its origin (pods caught up)
    double new_x, new_y;    // raw restarted where the robot was (MCB reboot)
    double radius_m;        // allowed error of the second, widened for coasting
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

}  // namespace thornbots_pkg

#endif  // THORNBOTS_PKG__MCB_RELAY_CORE_HPP_

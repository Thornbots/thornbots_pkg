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

#ifndef THORNBOTS_PKG__POINT_TO_CV_TARGET_NODE_HPP_
#define THORNBOTS_PKG__POINT_TO_CV_TARGET_NODE_HPP_

#include <functional>
#include <memory>
#include <deque>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "dji_serial_bridge/msg/cv_target.hpp"
#include "dji_serial_bridge/msg/ref_sys_status.hpp"
#include "dji_serial_bridge/msg/target_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "std_msgs/msg/header.hpp"
#include "std_msgs/msg/u_int32.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "thornbots_pkg/lidar_tracker_core.hpp"
#include "thornbots_pkg/msg/lidar_track_array.hpp"
#include "thornbots_pkg/point_to_cv_target_core.hpp"

namespace thornbots_pkg
{

class PointToCvTarget : public rclcpp::Node
{
public:
  explicit PointToCvTarget(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

protected:
  void on_target_state(dji_serial_bridge::msg::TargetState::ConstSharedPtr msg);
  void on_ref_sys(const dji_serial_bridge::msg::RefSysStatus & msg);
  void on_lidar_tracks(msg::LidarTrackArray::ConstSharedPtr msg);
  std::optional<lidar::Track> lidar_look(const rclcpp::Time & now, const Vector3d & gun);
  void check_timeout();
  void on_publish_tick();

  std::optional<std::pair<Vector3d, double>> gun_pose();
  geometry_msgs::msg::TransformStamped lookup_tf(
    const std::string & target, const std::string & source, double lag_s);
  void count_latest_tf_fallback();
  std::optional<Vector3d> idle_point_now(const rclcpp::Time & now);
  virtual rclcpp::Time clock_now() const {return get_clock()->now();}

  std::function<void(const dji_serial_bridge::msg::CVTarget &)> send_target_;
  std::function<void(const std_msgs::msg::Header &)> send_tick_, send_ack_;

  std::string target_state_topic_, odom_frame_, navigation_frame_, muzzle_frame_;
  std::optional<rclcpp::Time> last_assignment_receipt_;
  IdleLook idle_;
  std::string idle_direction_;
  bool blue_ = false;
  bool explicit_team_ = false;
  double red_start_x_, red_start_y_, blue_start_x_, blue_start_y_;
  std::optional<Vector3d> idle_zone_;
  double idle_height_m_, idle_rate_rad_s_, idle_switch_rad_;
  std::optional<Vector3d> last_sent_point_;
  std::deque<msg::LidarTrackArray::ConstSharedPtr> pending_tracks_;
  std::vector<lidar::Track> tracks_;
  lidar::LookPicker picker_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  // false only in lockstep simulation: look up by stamp, not by whatever TF arrived last.
  bool allow_latest_tf_ = true;
  double tf_lookup_lag_s_ = 0.0, nav_tf_lookup_lag_s_ = 0.0;
  uint32_t latest_tf_fallbacks_ = 0;
  std::set<std::string> tf_seen_;

  bool target_active_ = false;
  dji_serial_bridge::msg::TargetState::ConstSharedPtr latest_state_;
  LatencyStat latency_stat_;

private:
  rclcpp::Publisher<dji_serial_bridge::msg::CVTarget>::SharedPtr pub_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr tick_pub_, state_ack_pub_, none_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr fallback_pub_;
  rclcpp::Subscription<dji_serial_bridge::msg::TargetState>::SharedPtr target_state_sub_;
  rclcpp::Subscription<dji_serial_bridge::msg::RefSysStatus>::SharedPtr ref_sys_sub_;
  rclcpp::Subscription<msg::LidarTrackArray>::SharedPtr tracks_sub_;
  void start_timers(double publish_rate_hz);
  rclcpp::TimerBase::SharedPtr watchdog_timer_, publish_timer_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr epoch_clock_sub_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr epoch_ready_pub_;
  bool epoch_failed_ = false;
};

}

#endif

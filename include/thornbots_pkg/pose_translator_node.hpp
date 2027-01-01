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

#ifndef THORNBOTS_PKG__POSE_TRANSLATOR_NODE_HPP_
#define THORNBOTS_PKG__POSE_TRANSLATOR_NODE_HPP_

#include <array>

#include "dji_serial_bridge/msg/robot_pose.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace thornbots_pkg
{

class PoseTranslator : public rclcpp::Node
{
public:
  explicit PoseTranslator(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

protected:
  void pose_callback(const dji_serial_bridge::msg::RobotPose & msg);
  virtual void publish_outputs(
    const nav_msgs::msg::Odometry & odom, const sensor_msgs::msg::JointState & joints);

private:
  rclcpp::Subscription<dji_serial_bridge::msg::RobotPose>::SharedPtr sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  std::array<double, 36> pose_covariance_, twist_covariance_;
  double dead_odom_var_{0.0};  // x, y, vx, vy while the pods are dead; 0 keeps the normal variance
};

}

#endif

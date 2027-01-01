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

#include <cmath>
#include <stdexcept>
#include <string>

#include "thornbots_pkg/pose_translator_node.hpp"

namespace thornbots_pkg
{

using dji_serial_bridge::msg::RobotPose;
using nav_msgs::msg::Odometry;
using sensor_msgs::msg::JointState;

PoseTranslator::PoseTranslator(const rclcpp::NodeOptions & options)
: Node("pose_translator", options)
{
  declare_parameter("odom_frame", std::string("odom"));
  declare_parameter("base_frame", std::string("root"));

  const double dead_std = declare_parameter("dead_odom_std", 0.0);
  if (!std::isfinite(dead_std) || dead_std < 0.0) {
    throw std::invalid_argument("dead_odom_std must be finite and nonnegative");
  }
  dead_odom_var_ = dead_std * dead_std;

  sub_ = create_subscription<RobotPose>(
    "/dji_serial_bridge/pose", rclcpp::QoS(10).best_effort(),
    [this](RobotPose::ConstSharedPtr m) {pose_callback(*m);});
  odom_pub_ = create_publisher<Odometry>("/odom", 10);
  joint_pub_ = create_publisher<JointState>("/joint_states", 10);

  // Unmeasured, but must be non-zero for the EKF to weight rf2o against it.
  constexpr double POS_VAR = 0.01 * 0.01;
  constexpr double VEL_VAR = 0.01 * 0.01;
  pose_covariance_.fill(0.0);
  pose_covariance_[0] = POS_VAR;
  pose_covariance_[7] = POS_VAR;
  twist_covariance_.fill(0.0);
  twist_covariance_[0] = VEL_VAR;
  twist_covariance_[7] = VEL_VAR;
}

void PoseTranslator::pose_callback(const RobotPose & msg)
{
  const auto odom_frame = get_parameter("odom_frame").as_string();
  const auto base_frame = get_parameter("base_frame").as_string();

  Odometry odom;
  odom.header.stamp = msg.header.stamp;
  odom.header.frame_id = odom_frame;
  odom.child_frame_id = base_frame;
  odom.pose.pose.position.x = msg.x;
  odom.pose.pose.position.y = msg.y;
  // Heading-fixed: chassis yaw goes out only as a joint, or localization would see it.
  odom.pose.pose.orientation.x = 0.0;
  odom.pose.pose.orientation.y = 0.0;
  odom.pose.pose.orientation.z = 0.0;
  odom.pose.pose.orientation.w = 1.0;
  odom.pose.covariance = pose_covariance_;
  odom.twist.twist.linear.x = msg.vel_x;
  odom.twist.twist.linear.y = msg.vel_y;
  odom.twist.covariance = twist_covariance_;
  // Codes 1 and 3 carry live drivetrain odometry, so they keep the normal covariance.
  if (dead_odom_var_ > 0.0 && msg.odom_status == RobotPose::ODOM_I2C_DEAD) {
    for (auto * covariance : {&odom.pose.covariance, &odom.twist.covariance}) {
      (*covariance)[0] = (*covariance)[7] = dead_odom_var_;
    }
  }

  JointState js;
  js.header.stamp = msg.header.stamp;
  js.name = {"chassis_yaw", "headlink", "headpitch"};
  js.position = {msg.chassis_yaw, msg.head_yaw, msg.head_pitch};
  publish_outputs(odom, js);
}

void PoseTranslator::publish_outputs(const Odometry & odom, const JointState & joints)
{
  odom_pub_->publish(odom);
  joint_pub_->publish(joints);
}

}

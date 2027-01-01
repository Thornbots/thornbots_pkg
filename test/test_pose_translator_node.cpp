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

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rcl/time.h"
#include "thornbots_pkg/pose_translator_node.hpp"

using dji_serial_bridge::msg::RobotPose;
using nav_msgs::msg::Odometry;
using sensor_msgs::msg::JointState;

namespace
{

class Probe : public thornbots_pkg::PoseTranslator
{
public:
  explicit Probe(const rclcpp::NodeOptions & options)
  : PoseTranslator(options) {}

  using PoseTranslator::pose_callback;
  std::optional<Odometry> odom;
  std::optional<JointState> joints;

protected:
  void publish_outputs(const Odometry & output_odom, const JointState & output_joints) override
  {
    odom = output_odom;
    joints = output_joints;
  }
};

class PoseTranslatorTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    rclcpp::NodeOptions options;
    options.append_parameter_override("odom_frame", "test_odom");
    options.append_parameter_override("base_frame", "test_root");
    node = std::make_shared<Probe>(options);
    auto clock = node->get_clock()->get_clock_handle();
    ASSERT_EQ(rcl_enable_ros_time_override(clock), RCL_RET_OK);
    ASSERT_EQ(rcl_set_ros_time_override(clock, 100987654321LL), RCL_RET_OK);
    ASSERT_EQ(node->now().nanoseconds(), 100987654321LL);
  }

  void expect_source_stamp(const RobotPose & pose)
  {
    ASSERT_NO_THROW(node->pose_callback(pose));
    ASSERT_TRUE(node->odom.has_value());
    ASSERT_TRUE(node->joints.has_value());
    EXPECT_EQ(node->odom->header.stamp, pose.header.stamp);
    EXPECT_EQ(node->joints->header.stamp, pose.header.stamp);
  }

  std::shared_ptr<Probe> node;
};

}

TEST_F(PoseTranslatorTest, PreservesOldCaptureTimeWithANewerClock)
{
  RobotPose pose;
  pose.header.stamp.sec = 12;
  pose.header.stamp.nanosec = 345678901;
  expect_source_stamp(pose);
}

TEST_F(PoseTranslatorTest, PreservesSimulationEpochZero)
{
  RobotPose pose;
  pose.header.stamp.sec = 0;
  pose.header.stamp.nanosec = 0;
  expect_source_stamp(pose);
}

TEST_F(PoseTranslatorTest, PreservesNegativeSecondsWithoutConstructingRosTime)
{
  RobotPose pose;
  // builtin_interfaces/Time represents -1.7 seconds as (-2, 300000000).
  pose.header.stamp.sec = -2;
  pose.header.stamp.nanosec = 300000000;
  expect_source_stamp(pose);
}

TEST_F(PoseTranslatorTest, KeepsPoseVelocityJointsFramesAndCovariance)
{
  RobotPose pose;
  pose.x = 1.25;
  pose.y = -2.5;
  pose.vel_x = -0.75;
  pose.vel_y = 0.5;
  pose.chassis_yaw = 0.25;
  pose.head_yaw = -0.5;
  pose.head_pitch = 0.125;
  node->pose_callback(pose);
  ASSERT_TRUE(node->odom.has_value());
  ASSERT_TRUE(node->joints.has_value());
  EXPECT_EQ(node->odom->header.frame_id, "test_odom");
  EXPECT_EQ(node->odom->child_frame_id, "test_root");
  EXPECT_DOUBLE_EQ(node->odom->pose.pose.position.x, pose.x);
  EXPECT_DOUBLE_EQ(node->odom->pose.pose.position.y, pose.y);
  EXPECT_DOUBLE_EQ(node->odom->pose.pose.orientation.x, 0.0);
  EXPECT_DOUBLE_EQ(node->odom->pose.pose.orientation.y, 0.0);
  EXPECT_DOUBLE_EQ(node->odom->pose.pose.orientation.z, 0.0);
  EXPECT_DOUBLE_EQ(node->odom->pose.pose.orientation.w, 1.0);
  EXPECT_DOUBLE_EQ(node->odom->twist.twist.linear.x, pose.vel_x);
  EXPECT_DOUBLE_EQ(node->odom->twist.twist.linear.y, pose.vel_y);
  for (std::size_t i = 0; i < 36; ++i) {
    const double variance = (i == 0 || i == 7) ? 0.0001 : 0.0;
    EXPECT_DOUBLE_EQ(node->odom->pose.covariance[i], variance);
    EXPECT_DOUBLE_EQ(node->odom->twist.covariance[i], variance);
  }
  EXPECT_EQ(node->joints->name, (std::vector<std::string>{"chassis_yaw", "headlink", "headpitch"}));
  EXPECT_EQ(node->joints->position, (std::vector<double>{0.25, -0.5, 0.125}));
}

TEST_F(PoseTranslatorTest, DeadOdometryKeepsTodaysCovarianceByDefault)
{
  RobotPose pose;
  pose.odom_status = RobotPose::ODOM_I2C_DEAD;
  node->pose_callback(pose);
  ASSERT_TRUE(node->odom.has_value());
  EXPECT_DOUBLE_EQ(node->odom->twist.covariance[0], 0.0001);
}

TEST_F(PoseTranslatorTest, DeadOdometryIsInflatedOnlyWhileTheStatusSaysSo)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("dead_odom_std", 10.0);
  Probe probe(options);
  RobotPose pose;
  pose.vel_x = 2.0;
  for (const auto & [status, variance] : std::vector<std::pair<uint8_t, double>>{
      {RobotPose::ODOM_PODS, 0.0001}, {RobotPose::ODOM_I2C_DEAD, 100.0},
      {RobotPose::ODOM_DRIVETRAIN, 0.0001}, {RobotPose::ODOM_I2C_DEAD_DRIVETRAIN, 0.0001},
      {RobotPose::ODOM_I2C_DEAD, 100.0}, {RobotPose::ODOM_PODS, 0.0001}})
  {
    pose.odom_status = status;
    probe.pose_callback(pose);
    ASSERT_TRUE(probe.odom.has_value());
    for (std::size_t i = 0; i < 36; ++i) {
      const double expected = (i == 0 || i == 7) ? variance : 0.0;
      EXPECT_DOUBLE_EQ(probe.odom->pose.covariance[i], expected) << int{status} << " " << i;
      EXPECT_DOUBLE_EQ(probe.odom->twist.covariance[i], expected) << int{status} << " " << i;
    }
    EXPECT_DOUBLE_EQ(probe.odom->twist.twist.linear.x, 2.0);
    EXPECT_EQ(probe.joints->position.size(), 3u);
  }
}

TEST_F(PoseTranslatorTest, RejectsAnUnusableDeadOdometryStd)
{
  for (double bad : {-1.0, static_cast<double>(NAN), static_cast<double>(INFINITY)}) {
    rclcpp::NodeOptions options;
    options.append_parameter_override("dead_odom_std", bad);
    EXPECT_THROW(Probe{options}, std::invalid_argument) << bad;
  }
}

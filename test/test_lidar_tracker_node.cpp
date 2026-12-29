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

// lidar_tracker in process: scan, map, TF and target in, labelled tracks out.

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>

#include "dji_serial_bridge/msg/panel_detection_array.hpp"
#include "dji_serial_bridge/msg/ref_sys_status.hpp"
#include "dji_serial_bridge/msg/target_state.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/static_transform_broadcaster.h"
#include "tf2_ros/transform_broadcaster.h"
#include "thornbots_pkg/lidar_tracker_node.hpp"
#include "thornbots_pkg/msg/lidar_track_array.hpp"

using dji_serial_bridge::msg::PanelDetectionArray;
using dji_serial_bridge::msg::RefSysStatus;
using dji_serial_bridge::msg::TargetState;
using thornbots_pkg::msg::LidarTrack;
using thornbots_pkg::msg::LidarTrackArray;

namespace
{

// The robot sits at (5, 5) in an empty 10 m map with a head-sized return 2 m ahead.
class Rig : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void start(bool saved_map, bool rolling = false, const std::string & odom = "odom")
  {
    tracker = thornbots_pkg::make_lidar_tracker(rclcpp::NodeOptions().parameter_overrides(
        {{"saved_map", saved_map}, {"scan_is_instantaneous", !rolling},
          {"rays_reversed", rolling}, {"odom_frame", odom}}));
    io = std::make_shared<rclcpp::Node>("rig");
    dynamic = std::make_unique<tf2_ros::TransformBroadcaster>(io);
    fixed = std::make_unique<tf2_ros::StaticTransformBroadcaster>(io);
    map = io->create_publisher<nav_msgs::msg::OccupancyGrid>(
      "/map", rclcpp::QoS(1).transient_local());
    scan = io->create_publisher<sensor_msgs::msg::LaserScan>("/scan", rclcpp::SensorDataQoS());
    target = io->create_publisher<TargetState>("/cv/target_state", 10);
    camera = io->create_publisher<PanelDetectionArray>("/cv/panel_detections", 10);
    referee = io->create_publisher<RefSysStatus>(
      "/dji_serial_bridge/ref_sys", rclcpp::SensorDataQoS());
    tracks = io->create_subscription<LidarTrackArray>(
      "/lidar/tracks", 10, [this](LidarTrackArray::ConstSharedPtr m) {latest = m;});
    executor.add_node(tracker);
    executor.add_node(io);

    nav_msgs::msg::OccupancyGrid grid;
    grid.header.frame_id = "map";
    grid.info.width = grid.info.height = 100;
    grid.info.resolution = 0.1F;
    grid.info.origin.orientation.w = 1.0;
    grid.data.assign(10000, 0);
    map->publish(grid);
    fixed->sendTransform({link("odom", "lidar", 5.0), link("odom", "camera", 5.0)});
    dynamic->sendTransform(link("map", "odom"));  // TF history from before the first scan
    while (!scan->get_subscription_count() || !target->get_subscription_count() ||
      !camera->get_subscription_count() || !referee->get_subscription_count() ||
      !tracks->get_publisher_count())
    {
      spin(0.02);
    }
    dynamic->sendTransform(link("map", "odom"));
    spin(0.2);
  }
  geometry_msgs::msg::TransformStamped link(
    const std::string & parent, const std::string & child, double at = 0.0)
  {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = io->now();
    tf.header.frame_id = parent;
    tf.child_frame_id = child;
    tf.transform.translation.x = tf.transform.translation.y = at;
    tf.transform.rotation.w = 1.0;
    return tf;
  }
  void spin(double seconds)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < end) {
      executor.spin_once(std::chrono::milliseconds(5));
    }
  }
  static sensor_msgs::msg::LaserScan head_ahead(const rclcpp::Time & stamp)
  {
    sensor_msgs::msg::LaserScan s;
    s.header.stamp = stamp;
    s.header.frame_id = "lidar";
    s.angle_min = -M_PI;
    s.angle_increment = 2 * M_PI / 360;
    s.range_min = 0.05F;
    s.range_max = 12.0F;
    s.ranges.assign(360, std::numeric_limits<float>::infinity());
    for (int i = 177; i <= 183; ++i) {s.ranges[i] = 2.0F;}
    return s;
  }
  // One scan ending at stamp with the robot turned to yaw, linearly over scan_time.
  void scan_at(const rclcpp::Time & stamp, double yaw = 0.0, double scan_time = 0.0)
  {
    PanelDetectionArray frame;
    frame.header.stamp = stamp;
    camera->publish(frame);
    for (const double back : {scan_time + 0.01, 0.0}) {
      auto pose = link("map", "odom");
      pose.header.stamp = stamp - rclcpp::Duration::from_seconds(back);
      // Turn about the robot at (5, 5), so it stays there.
      const double angle = back > 0.0 && scan_time > 0.0 ? 0.0 : yaw;
      pose.transform.translation.x = 5 - 5 * std::cos(angle) + 5 * std::sin(angle);
      pose.transform.translation.y = 5 - 5 * std::sin(angle) - 5 * std::cos(angle);
      pose.transform.rotation.z = std::sin(angle / 2);
      pose.transform.rotation.w = std::cos(angle / 2);
      dynamic->sendTransform(pose);
    }
    spin(0.03);
    auto s = head_ahead(stamp);
    s.scan_time = static_cast<float>(scan_time);
    scan->publish(s);
    spin(0.07);
  }
  // One scan, a live camera frame and, if asked, a target stamped ahead of all TF.
  void sweep(bool with_target, int panel_class = -1)
  {
    const auto stamp = io->now();
    dynamic->sendTransform(link("map", "odom"));
    PanelDetectionArray frame;
    frame.header.stamp = stamp;
    if (panel_class >= 0) {
      frame.detections.resize(1);
      frame.detections[0].class_id = panel_class;
    }
    camera->publish(frame);
    if (with_target) {
      TargetState state;
      state.header.stamp = stamp + rclcpp::Duration::from_seconds(0.05);
      state.header.frame_id = "odom";
      state.valid = true;
      state.center.x = 7.2;
      state.center.y = 5.0;
      target->publish(state);
    }
    spin(0.03);
    scan->publish(head_ahead(stamp));
    spin(0.07);
  }

  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Node::SharedPtr tracker, io;
  std::unique_ptr<tf2_ros::TransformBroadcaster> dynamic;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> fixed;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan;
  rclcpp::Publisher<TargetState>::SharedPtr target;
  rclcpp::Publisher<PanelDetectionArray>::SharedPtr camera;
  rclcpp::Publisher<RefSysStatus>::SharedPtr referee;
  rclcpp::Subscription<LidarTrackArray>::SharedPtr tracks;
  LidarTrackArray::ConstSharedPtr latest;
};

}  // namespace

TEST_F(Rig, ATargetStampedAheadOfTfStillLabelsItsTrack)
{
  start(true);
  for (int i = 0; i < 4; ++i) {sweep(true);}
  ASSERT_TRUE(latest);
  EXPECT_EQ(latest->header.frame_id, "map");
  ASSERT_EQ(latest->tracks.size(), 1u);
  const auto & track = latest->tracks[0];
  EXPECT_NEAR(track.position.x, 7.0, 0.05);
  EXPECT_NEAR(track.position.y, 5.0, 0.05);
  EXPECT_GE(track.hits, 3u);
  EXPECT_EQ(track.label, LidarTrack::ENEMY);
}

TEST_F(Rig, ALookWithoutATargetChecksTheTrack)
{
  start(true);
  for (int i = 0; i < 12; ++i) {sweep(false);}
  ASSERT_TRUE(latest);
  ASSERT_EQ(latest->tracks.size(), 1u);
  EXPECT_EQ(latest->tracks[0].label, LidarTrack::CHECKED_EMPTY);
}

TEST_F(Rig, AVisibleEnemyWithoutATargetIsNotCheckedEmpty)
{
  start(true);
  RefSysStatus ref;
  ref.robot_id = 107;
  ref.is_on_blue_team = true;
  referee->publish(ref);
  spin(0.1);
  // The target nodes are off: a red panel is in every frame, no target ever comes.
  for (int i = 0; i < 12; ++i) {sweep(false, 6);}
  ASSERT_TRUE(latest);
  ASSERT_EQ(latest->tracks.size(), 1u);
  EXPECT_EQ(latest->tracks[0].label, LidarTrack::UNCHECKED);
  for (int i = 0; i < 14; ++i) {sweep(false, 2);}  // a teammate's panel is no enemy
  ASSERT_EQ(latest->tracks.size(), 1u);
  EXPECT_EQ(latest->tracks[0].label, LidarTrack::CHECKED_EMPTY);
}

TEST_F(Rig, ALookAwayDuringASkippedSweepRestartsTheLook)
{
  start(true, false, "map");  // the lidar is fixed in odom here, so turn that in map
  const auto begin = io->now();
  const auto at = [&](double s) {return begin + rclcpp::Duration::from_seconds(s);};
  for (int i = 0; i < 4; ++i) {scan_at(at(0.1 * i));}
  scan_at(at(0.4), 1.0, 0.08);
  for (int i = 5; i < 9; ++i) {scan_at(at(0.1 * i));}
  ASSERT_TRUE(latest);
  ASSERT_EQ(latest->tracks.size(), 1u);
  EXPECT_EQ(latest->tracks[0].hits, 8u);  // the turning sweep was skipped
  EXPECT_EQ(latest->tracks[0].label, LidarTrack::UNCHECKED);
  EXPECT_EQ(rclcpp::Time(latest->tracks[0].last_return), rclcpp::Time(latest->header.stamp));
  for (int i = 9; i < 13; ++i) {scan_at(at(0.1 * i));}
  EXPECT_EQ(latest->tracks[0].label, LidarTrack::CHECKED_EMPTY);
}

TEST_F(Rig, ARestartedClockDropsTracksWhenItsFirstSweepIsSkipped)
{
  start(true, false, "map");
  const auto begin = io->now();
  for (int i = 0; i < 3; ++i) {scan_at(begin + rclcpp::Duration::from_seconds(0.1 * i));}
  ASSERT_TRUE(latest);
  ASSERT_EQ(latest->tracks.size(), 1u);
  const auto restarted = begin - rclcpp::Duration::from_seconds(5.0);
  scan_at(restarted, 1.0, 0.08);
  EXPECT_EQ(rclcpp::Time(latest->header.stamp), restarted);
  EXPECT_TRUE(latest->tracks.empty());
}

TEST_F(Rig, ReversedRaysAreDeskewedInMeasuredOrder)
{
  start(true, true);
  // We drive at 2 m/s in +x through the 0.1 s sweep. The robot behind is in the first
  // published rays, so sllidar measured it last, 2 m behind where the sweep ended.
  const auto begin = io->now();
  auto pose = link("map", "odom");
  for (const double t : {0.0, 0.15}) {
    pose.header.stamp = begin + rclcpp::Duration::from_seconds(t);
    pose.transform.translation.x = 2 * t;
    dynamic->sendTransform(pose);
  }
  spin(0.05);
  sensor_msgs::msg::LaserScan s;
  s.header.stamp = begin;
  s.header.frame_id = "lidar";
  s.angle_min = -M_PI;
  s.angle_increment = 2 * M_PI / 360;
  s.time_increment = 0.1 / 359;
  s.range_min = 0.05F;
  s.range_max = 12.0F;
  s.ranges.assign(360, std::numeric_limits<float>::infinity());
  for (int i = 0; i <= 6; ++i) {s.ranges[i] = 2.0F;}
  scan->publish(s);
  spin(0.2);
  ASSERT_TRUE(latest);
  ASSERT_EQ(latest->tracks.size(), 1u);
  EXPECT_NEAR(latest->tracks[0].position.x, 3.2, 0.03);
}

TEST_F(Rig, WithoutASavedMapThereAreNoTracks)
{
  start(false);
  for (int i = 0; i < 3; ++i) {sweep(false);}
  ASSERT_TRUE(latest);
  EXPECT_TRUE(latest->tracks.empty());
}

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
#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <memory>
#include <random>
#include <utility>
#include <vector>

#include "dji_serial_bridge/msg/panel_detection_array.hpp"
#include "dji_serial_bridge/msg/target_state.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "thornbots_pkg/target_manager_node.hpp"
#include "thornbots_pkg/target_tracker_node.hpp"

using Message = dji_serial_bridge::msg::TargetState;
using Panels = dji_serial_bridge::msg::PanelDetectionArray;
namespace
{
class ObservedManager : public thornbots_pkg::TargetManagerNode
{
public:
  explicit ObservedManager(const rclcpp::NodeOptions & options) : TargetManagerNode(options)
  {
    observe_ = [this](thornbots_pkg::TargetEvent event, const Message &) {
        events.emplace_back(event, now().seconds());
      };
    ack_ = [this](const std_msgs::msg::Header &) {++consumed;};
  }
  std::vector<std::pair<thornbots_pkg::TargetEvent, double>> events;
  size_t consumed = 0;
};

class TrackerRosTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  virtual void configure_tracker(rclcpp::NodeOptions &) {}
  void SetUp() override
  {
    rclcpp::NodeOptions options;
    options.append_parameter_override("use_sim_time", true);
    options.append_parameter_override("pose_latency_s", 0.0);
    configure_tracker(options);
    rclcpp::NodeOptions peer_options;
    peer_options.use_intra_process_comms(options.use_intra_process_comms());
    peer = std::make_shared<rclcpp::Node>("tracker_test_peer", peer_options);
    tracker = thornbots_pkg::make_target_tracker(options);
    rclcpp::NodeOptions manager_options;
    manager_options.append_parameter_override("use_sim_time", true);
    manager = std::make_shared<ObservedManager>(manager_options);
    clock = peer->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
    panels = peer->create_publisher<Panels>("/cv/robot_panels", 10);
    raw_sub = peer->create_subscription<Message>("/cv/tracker/target_state", 10,
      [this](Message::ConstSharedPtr m) {raw.push_back(*m);});
    managed_sub = peer->create_subscription<Message>("/cv/target_state", 10,
      [this](Message::ConstSharedPtr m) {managed.push_back(*m);});
    executor.add_node(peer); executor.add_node(tracker); executor.add_node(manager);
    ASSERT_TRUE(spin_until([this]() {return panels->get_subscription_count() == 1 &&
      raw_sub->get_publisher_count() == 1 && managed_sub->get_publisher_count() == 1;}));
    set_time(10000000000LL);
  }
  bool spin_until(const std::function<bool()> & done)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!done() && std::chrono::steady_clock::now() < end) {executor.spin_some();}
    return done();
  }
  void set_time(int64_t ns)
  {
    rosgraph_msgs::msg::Clock c; c.clock = rclcpp::Time(ns, RCL_ROS_TIME);
    clock->publish(c);
    ASSERT_TRUE(spin_until([this, ns]() {return tracker->now().nanoseconds() == ns &&
      manager->now().nanoseconds() == ns;}));
  }
  Panels capture(int64_t ns = 10000000000LL, float q = 0.8F)
  {
    Panels p; p.header.frame_id = "odom"; p.header.stamp = rclcpp::Time(ns, RCL_ROS_TIME);
    dji_serial_bridge::msg::PanelDetection d;
    d.center.x = 3.0; d.center.z = 0.2; d.robot_track_id = 7; d.confidence = q;
    p.detections.push_back(d); return p;
  }
  void send(const Panels & p)
  {
    const auto count = raw.size(); panels->publish(p);
    ASSERT_TRUE(spin_until([&]() {return raw.size() > count;}));
    ASSERT_TRUE(spin_until([&]() {return manager->consumed >= raw.size();}));
  }
  // A robot spinning at 1 Hz 3 m ahead, seen at 30 Hz for 3 s: the panel facing the camera most,
  // with its true normal. Returns the tracker's last yaw, wrapped.
  double spin_track(uint32_t track_id, int64_t start_ns)
  {
    constexpr int64_t kFrameNs = 33333333LL;
    for (int k = 0; k < 90; ++k) {
      const int64_t ns = start_ns + k * kFrameNs;
      const double spin = 2.0 * M_PI * k / 30.0;
      double best = -1.0, yaw = 0.0;
      for (int i = 0; i < 4; ++i) {
        const double y = spin + i * M_PI / 2.0;
        const double px = 3.0 + 0.25 * std::cos(y), py = 0.25 * std::sin(y);
        const double facing = std::cos(y - std::atan2(-py, -px));
        if (facing > best) {best = facing; yaw = y;}
      }
      auto p = capture(ns, 0.9F);
      auto & d = p.detections.front();
      d.robot_track_id = track_id;
      d.center.x = 3.0 + 0.25 * std::cos(yaw);
      d.center.y = 0.25 * std::sin(yaw);
      d.normal.x = std::cos(yaw); d.normal.y = std::sin(yaw);
      d.has_normal = true; d.normal_yaw_std = 0.05F;
      set_time(ns);
      send(p);
    }
    return std::remainder(raw.back().yaw, 2.0 * M_PI);
  }
  rclcpp::executors::SingleThreadedExecutor executor;
  std::shared_ptr<rclcpp::Node> peer, tracker;
  std::shared_ptr<ObservedManager> manager;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock;
  rclcpp::Publisher<Panels>::SharedPtr panels;
  rclcpp::Subscription<Message>::SharedPtr raw_sub, managed_sub;
  std::vector<Message> raw, managed;
};

class ReacquireTrackerRosTest : public TrackerRosTest
{
  void configure_tracker(rclcpp::NodeOptions & options) override
  {
    options.append_parameter_override("gate_nis", 1e-6);
    options.append_parameter_override("max_outliers", 1);
  }
};
// Detections stamped 30 ms late, poses stamped 10 ms late.
class LatencyTrackerRosTest : public TrackerRosTest
{
protected:
  static constexpr int64_t kCameraLatencyNs = 30000000LL, kPoseLatencyNs = 10000000LL;
  void configure_tracker(rclcpp::NodeOptions & options) override
  {
    options.append_parameter_override("camera_latency_s", kCameraLatencyNs * 1e-9);
    options.append_parameter_override("pose_latency_s", kPoseLatencyNs * 1e-9);
  }
  static int64_t ns(const builtin_interfaces::msg::Time & t) {return rclcpp::Time(t).nanoseconds();}
};
class MissingTransformTrackerRosTest : public TrackerRosTest
{
protected:
  void configure_tracker(rclcpp::NodeOptions & options) override
  {
    options.use_intra_process_comms(true);
    options.append_parameter_override("target_state_none_topic", "/tracker_test/no_state");
    options.append_parameter_override("tf_max_wait_s", 0.25);
  }

  void SetUp() override
  {
    TrackerRosTest::SetUp();
    no_state_sub = peer->create_subscription<std_msgs::msg::Header>(
      "/tracker_test/no_state", 100,
      [this](std_msgs::msg::Header::ConstSharedPtr header) {no_state.push_back(*header);});
  }

  void send_without_transform(int64_t capture_ns)
  {
    set_time(capture_ns);
    auto p = capture(capture_ns, 1.0F);
    p.header.frame_id = "missing_camera";
    panels->publish(p);
    executor.spin_some();
    set_time(capture_ns + 260000000LL);
  }

  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr no_state_sub;
  std::vector<std_msgs::msg::Header> no_state;
};
}

TEST_F(TrackerRosTest, FirstCaptureAssignsWithoutConvergenceAndKeepsTrueStamps)
{
  const auto p = capture(); send(p);
  ASSERT_TRUE(spin_until([this]() {return !managed.empty();}));
  EXPECT_TRUE(raw.back().reset); EXPECT_TRUE(raw.back().selected_track);
  EXPECT_EQ(raw.back().update_count, 1u); EXPECT_TRUE(raw.back().valid);
  EXPECT_EQ(raw.back().detection_stamp, p.header.stamp);
  EXPECT_EQ(managed.back().header, raw.back().header);
  EXPECT_EQ(managed.back().detection_stamp, raw.back().detection_stamp);
}

TEST_F(TrackerRosTest, MeasuredNormalSwitchChangesTheTrackWhileRunning)
{
  EXPECT_TRUE(tracker->get_parameter("use_measured_normal").as_bool());
  ASSERT_TRUE(tracker->set_parameter({"use_measured_normal", true}).successful);
  const double on = spin_track(7, 11000000000LL);
  ASSERT_TRUE(tracker->set_parameter({"use_measured_normal", false}).successful);
  const double off = spin_track(8, 15000000000LL);
  ASSERT_TRUE(tracker->set_parameter({"use_measured_normal", true}).successful);
  const double again = spin_track(9, 19000000000LL);
  EXPECT_GT(std::abs(std::remainder(on - off, 2.0 * M_PI)), 1e-3);
  EXPECT_NEAR(std::remainder(again - on, 2.0 * M_PI), 0.0, 1e-5);
  EXPECT_FALSE(tracker->set_parameter({"use_measured_normal", 1.0}).successful);
}

TEST_F(TrackerRosTest, AcceptedPanelMaximumDecaysFromCaptureAndOutlierCannotRefresh)
{
  set_time(10100000000LL);
  auto p = capture(); p.detections.push_back(p.detections.front());
  p.detections[0].confidence = 0.7F; p.detections[1].confidence = 0.9F;
  send(p);
  EXPECT_NEAR(raw.back().confidence, 0.9 * std::exp(-0.1 / 0.6), 1e-6);
  EXPECT_EQ(raw.back().update_count, 1u);
  auto outlier = capture(10100000000LL, 1.0F); outlier.detections[0].center.y = 2.0;
  send(outlier);
  EXPECT_EQ(raw.back().detection_stamp, p.header.stamp);
  EXPECT_EQ(raw.back().update_count, 1u);
}

TEST_F(TrackerRosTest, EmptyInputPreservesEvidenceThenRetiresWithExplicitStatus)
{
  auto empty = capture();
  empty.detections.clear();
  send(empty);
  EXPECT_FALSE(raw.back().selected_track);
  EXPECT_FALSE(raw.back().valid);
  EXPECT_EQ(raw.back().update_count, 0u);

  send(capture());
  ASSERT_TRUE(raw.back().valid);
  const auto original = raw.back();

  set_time(10050000000LL);
  empty.header.stamp = tracker->now();
  send(empty);
  EXPECT_TRUE(raw.back().selected_track);
  EXPECT_FALSE(raw.back().reset);
  EXPECT_EQ(raw.back().header, original.header);
  EXPECT_EQ(raw.back().detection_stamp, original.detection_stamp);
  EXPECT_EQ(raw.back().update_count, original.update_count);
  EXPECT_EQ(raw.back().input_stamp, empty.header.stamp);

  set_time(10525000000LL);
  empty.header.stamp = tracker->now();
  send(empty);
  EXPECT_FALSE(raw.back().selected_track);
  EXPECT_FALSE(raw.back().valid);
  EXPECT_TRUE(raw.back().reset);
}

TEST_F(LatencyTrackerRosTest, EachLatencyAppliesOnceAndInItsOwnDirection)
{
  constexpr int64_t input = 10000000000LL, now = 10050000000LL;
  tf2_ros::TransformBroadcaster broadcaster(*peer);
  ASSERT_TRUE(spin_until([this]() {return peer->count_subscribers("/tf") == 1;}));
  for (const int64_t at : {input - 100000000LL, input + 100000000LL}) {
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = "odom"; t.child_frame_id = "moving_camera";
    t.header.stamp = rclcpp::Time(at, RCL_ROS_TIME);
    t.transform.translation.y = (at - input) * 1e-8;
    t.transform.rotation.w = 1.0;
    broadcaster.sendTransform(t);
  }
  set_time(now);
  auto p = capture(input, 1.0F); p.header.frame_id = "moving_camera";
  send(p);
  ASSERT_TRUE(raw.back().valid);
  EXPECT_EQ(ns(raw.back().input_stamp), input);
  EXPECT_EQ(ns(raw.back().detection_stamp), input - kCameraLatencyNs);
  EXPECT_EQ(ns(raw.back().header.stamp), now);
  EXPECT_NEAR(raw.back().panel.y, (kPoseLatencyNs - kCameraLatencyNs) * 1e-8, 1e-6);
  EXPECT_NEAR(
    raw.back().confidence, std::exp(-(now - input + kCameraLatencyNs) * 1e-9 / 0.6), 1e-6);
  ASSERT_TRUE(spin_until([this]() {return !managed.empty();}));
  EXPECT_EQ(managed.back().header, raw.back().header);
  EXPECT_EQ(managed.back().detection_stamp, raw.back().detection_stamp);
}

TEST_F(LatencyTrackerRosTest, EmptyInputStatusCarriesTheCorrectedCaptureTime)
{
  auto empty = capture(); empty.detections.clear();
  send(empty);
  EXPECT_FALSE(raw.back().selected_track);
  EXPECT_EQ(raw.back().input_stamp, empty.header.stamp);
  EXPECT_EQ(ns(raw.back().detection_stamp), ns(empty.header.stamp) - kCameraLatencyNs);

  send(capture());
  ASSERT_TRUE(raw.back().valid);
  set_time(10525000000LL);
  empty.header.stamp = tracker->now();
  send(empty);
  EXPECT_TRUE(raw.back().reset);
  EXPECT_EQ(raw.back().input_stamp, empty.header.stamp);
  EXPECT_EQ(ns(raw.back().detection_stamp), ns(empty.header.stamp) - kCameraLatencyNs);
}

TEST_F(MissingTransformTrackerRosTest, MissingTransformCannotSeedOrRefreshEvidence)
{
  send_without_transform(10000000000LL);
  ASSERT_TRUE(spin_until([this]() {return raw.size() == 1;}));
  EXPECT_FALSE(raw.back().valid);
  EXPECT_EQ(raw.back().update_count, 0u);

  constexpr int64_t valid_capture = 10300000000LL;
  set_time(valid_capture);
  send(capture(valid_capture));
  ASSERT_TRUE(raw.back().valid);
  const auto original = raw.back();
  const auto model_count = raw.size();

  constexpr int64_t dropped_capture = 10350000000LL;
  send_without_transform(dropped_capture);
  ASSERT_TRUE(spin_until([this]() {return !no_state.empty();}));
  EXPECT_EQ(rclcpp::Time(no_state.back().stamp).nanoseconds(), dropped_capture);
  EXPECT_EQ(raw.size(), model_count);

  auto empty = capture(tracker->now().nanoseconds());
  empty.detections.clear();
  send(empty);
  EXPECT_TRUE(raw.back().selected_track);
  EXPECT_EQ(raw.back().header, original.header);
  EXPECT_EQ(raw.back().detection_stamp, original.detection_stamp);
  EXPECT_EQ(raw.back().update_count, original.update_count);

  // This capture is past the original timeout, but within it of the dropped capture.
  constexpr int64_t expired_capture = 10825000000LL;
  const auto held_count = raw.size();
  send_without_transform(expired_capture);
  ASSERT_TRUE(spin_until([this, held_count]() {return raw.size() > held_count;}));
  EXPECT_FALSE(raw.back().valid);
  EXPECT_TRUE(raw.back().reset);
  EXPECT_EQ(raw.back().update_count, 0u);

  empty.header.stamp = tracker->now();
  send(empty);
  EXPECT_FALSE(raw.back().selected_track);
  EXPECT_FALSE(raw.back().valid);
}

TEST_F(TrackerRosTest, IdentityAndBackwardCaptureResetTheConfidenceAnchor)
{
  auto p = capture(); send(p);
  set_time(10010000000LL); p = capture(10010000000LL, 0.3F);
  p.detections[0].robot_track_id = 99; send(p);
  EXPECT_TRUE(raw.back().reset); EXPECT_EQ(raw.back().update_count, 1u);
  EXPECT_NEAR(raw.back().confidence, 0.3, 1e-6);
  p = capture(10000000000LL, 0.2F); p.detections[0].robot_track_id = 99; send(p);
  EXPECT_TRUE(raw.back().reset); EXPECT_EQ(raw.back().update_count, 1u);
  EXPECT_NEAR(raw.back().confidence, 0.2 * std::exp(-0.01 / 0.6), 1e-6);
}

TEST_F(ReacquireTrackerRosTest, PositionReacquisitionExposesResetAndStartsANewConfidenceAnchor)
{
  send(capture());
  bool saw_reset = false;
  for (int i = 1; i <= 3; ++i) {
    const int64_t at = 10000000000LL + static_cast<int64_t>(i) * 10000000LL;
    set_time(at); auto p = capture(at, 0.3F); p.detections[0].center.y = 2.0;
    send(p);
    if (raw.back().reset) {
      saw_reset = true;
      EXPECT_EQ(raw.back().update_count, 1u);
      EXPECT_NEAR(raw.back().confidence, 0.3, 1e-6);
    }
  }
  EXPECT_TRUE(saw_reset);
}

TEST_F(TrackerRosTest, SimDetectionStreamHandoffMeasurements)
{
  using Event = thornbots_pkg::TargetEvent;
  std::mt19937 random(76);
  std::normal_distribution<double> noise(0.0, 0.005);
  int frame = 0;
  double last_delivery = 10.0, last_capture = 10.0;
  for (int ms = 0; ms < 10000; ms += 5) {
    set_time(10000000000LL + static_cast<int64_t>(ms) * 1000000LL);
    if (ms * 60 / 1000 < frame) {continue;}
    const int64_t capture_ns = tracker->now().nanoseconds() - 40000000LL;
    auto p = capture(capture_ns, 0.85F);
    const double t = ms * 0.001;
    const double y = t < 3.0 ? 0.0 : (t < 6.0 ? (t - 3.0) * 0.5 : 1.5);
    const double yaw = t < 6.0 ? M_PI : M_PI + (t - 6.0) * 6.0;
    const double bearing = std::atan2(-y, -3.0);
    const double k = std::round((bearing - yaw) / (M_PI / 2.0));
    const double facing_yaw = yaw + k * M_PI / 2.0;
    p.detections[0].center.x = 3.0 + 0.2 * std::cos(facing_yaw) + noise(random);
    p.detections[0].center.y = y + 0.2 * std::sin(facing_yaw) + noise(random);
    p.detections[0].center.z = 0.2 + noise(random);
    send(p);
    ++frame; last_delivery = tracker->now().seconds(); last_capture = capture_ns * 1e-9;
  }
  for (int ms = 10000; ms <= 10500; ms += 5) {
    set_time(10000000000LL + static_cast<int64_t>(ms) * 1000000LL);
    executor.spin_some();
  }
  size_t assign = 0, update = 0, refresh = 0, clear = 0;
  double first = -1, clear_time = -1;
  for (const auto & [event, at] : manager->events) {
    if (event == Event::Assign) {++assign; if (first < 0) {first = at;}}
    if (event == Event::Update) {++update;}
    if (event == Event::Refresh) {++refresh;}
    if (event == Event::Clear) {++clear; clear_time = at;}
  }
  std::cout << "HANDOFF_MEASUREMENTS frames=" << frame << " raw=" << raw.size()
            << " assign=" << assign << " update=" << update << " refresh=" << refresh
            << " clear=" << clear << " first_from_capture_ms=" << (first - 9.96) * 1000.0
            << " clear_from_delivery_ms=" << (clear_time - last_delivery) * 1000.0
            << " clear_from_capture_ms=" << (clear_time - last_capture) * 1000.0 << std::endl;
  EXPECT_EQ(assign, 1u); EXPECT_EQ(clear, 1u);
  EXPECT_LT(assign + update + refresh, raw.size());
  EXPECT_GE(first, 10.0);
  EXPECT_GE(clear_time, last_delivery);
  EXPECT_LE(clear_time - last_capture, 0.60 * std::log(0.85 / 0.4) + 0.006);
}

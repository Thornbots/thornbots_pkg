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

#include <gtest/gtest.h>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <vector>

#include "thornbots_pkg/target_manager_node.hpp"

using Message = dji_serial_bridge::msg::TargetState;
using Header = std_msgs::msg::Header;
namespace
{
class Probe : public thornbots_pkg::TargetManagerNode
{
public:
  using TargetManagerNode::consume;
  using TargetManagerNode::tick;
  std::vector<Message> sent;
  std::vector<Header> acks, suppressed;
  int64_t time_ns = 1100000000;
  explicit Probe(const rclcpp::NodeOptions & options = rclcpp::NodeOptions(),
    bool intercept_acks = true)
  : TargetManagerNode(options)
  {
    send_ = [this](const Message & m) {sent.push_back(m);};
    if (intercept_acks) {
      ack_ = [this](const Header & h) {acks.push_back(h);};
      none_ = [this](const Header & h) {suppressed.push_back(h);};
    }
  }
  rclcpp::Time decision_time() const override {return rclcpp::Time(time_ns, RCL_ROS_TIME);}
};
class ManagerNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  std::shared_ptr<Message> model()
  {
    auto m = std::make_shared<Message>();
    m->header.frame_id = "odom";
    m->header.stamp.sec = 1; m->header.stamp.nanosec = 100000000;
    m->detection_stamp.sec = 1; m->detection_stamp.nanosec = 50000000;
    m->input_stamp = m->detection_stamp;
    m->robot_track_id = 7; m->confidence = 0.8F; m->valid = true;
    m->radius = {0.2F, 0.3F}; m->update_count = 1;
    return m;
  }
  template<typename Predicate>
  bool spin_until(rclcpp::executors::SingleThreadedExecutor & executor, Predicate ready)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!ready() && std::chrono::steady_clock::now() < end) {executor.spin_some();}
    return ready();
  }
};
}  // namespace

TEST_F(ManagerNodeTest, ForwardPreservesBothStampsCovarianceAndFirstUpdate)
{
  Probe node; auto m = model(); m->variance[0] = 12.0F;
  node.consume(m);
  ASSERT_EQ(node.sent.size(), 1u);
  EXPECT_EQ(node.sent[0].header, m->header);
  EXPECT_EQ(node.sent[0].detection_stamp, m->detection_stamp);
  EXPECT_EQ(node.sent[0].variance, m->variance);
  EXPECT_EQ(node.sent[0].confidence, m->confidence);
  EXPECT_TRUE(node.sent[0].valid);
  EXPECT_EQ(node.acks[0].stamp, m->input_stamp);
  EXPECT_EQ(node.acks[0].frame_id, m->header.frame_id);
}

TEST_F(ManagerNodeTest, EverySuppressedEstimateIsAcknowledgedWithoutRestamping)
{
  Probe node; auto m = model(); node.consume(m);
  for (int i = 0; i < 5; ++i) {
    node.time_ns += 10000000;
    m->input_stamp.nanosec += 10000000;
    node.consume(m);
  }
  EXPECT_EQ(node.sent.size(), 1u);
  EXPECT_EQ(node.acks.size(), 6u);
  ASSERT_EQ(node.suppressed.size(), 5u);
  EXPECT_EQ(node.suppressed.back().stamp, m->input_stamp);
  EXPECT_EQ(node.acks.back().stamp, m->input_stamp);
}

TEST_F(ManagerNodeTest, SkipPublisherIsDisabledByDefault)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("use_sim_time", true);
  Probe node(options, false);
  EXPECT_EQ(node.get_parameter("target_state_none_topic").as_string(), "");
  EXPECT_EQ(node.get_parameter("state_ack_topic").as_string(), "");
  EXPECT_EQ(node.count_publishers("/target_manager/skip_ack"), 0u);
  EXPECT_EQ(node.count_publishers("/target_manager/frame_ack"), 0u);
  node.consume(model()); node.consume(model()); node.tick();
  EXPECT_EQ(node.sent.size(), 1u);
}

TEST_F(ManagerNodeTest, SkipTopicAcknowledgesEachSuppressedInputAtItsCaptureStamp)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("use_sim_time", true);
  options.append_parameter_override("target_state_none_topic", "/target_manager/skip_ack");
  auto manager = std::make_shared<Probe>(options, false);
  auto peer = std::make_shared<rclcpp::Node>("manager_skip_test_peer");
  std::vector<Header> skipped;
  auto sub = peer->create_subscription<Header>("/target_manager/skip_ack", 100,
    [&](Header::ConstSharedPtr h) {skipped.push_back(*h);});
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(manager); executor.add_node(peer);
  auto spin_until = [&](const auto & ready) {
      const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
      while (!ready() && std::chrono::steady_clock::now() < end) {executor.spin_some();}
      return ready();
    };
  ASSERT_TRUE(spin_until([&]() {return sub->get_publisher_count() == 1;}));
  auto m = model(); manager->consume(m);
  std::vector<Header> expected;
  for (int i = 0; i < 3; ++i) {
    m->input_stamp.nanosec += 10000000;
    manager->consume(m);
    auto h = m->header; h.stamp = m->input_stamp; expected.push_back(h);
  }
  m->selected_track = false; manager->consume(m);
  ASSERT_EQ(manager->sent.size(), 2u); EXPECT_TRUE(manager->sent.back().clear);
  manager->tick();
  // A retired input and a fixture without provenance still each get one skip.
  manager->consume(m);
  auto h = m->header; h.stamp = m->input_stamp; expected.push_back(h);
  m->input_stamp = builtin_interfaces::msg::Time{};
  manager->consume(m); h.stamp = m->detection_stamp; expected.push_back(h);
  ASSERT_TRUE(spin_until([&]() {return skipped.size() >= expected.size();}));
  EXPECT_EQ(skipped, expected);
}

TEST_F(ManagerNodeTest, FrameAckCoversEveryInputIncludingEmptyFrameHeldModelRefresh)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("use_sim_time", true);
  options.append_parameter_override("state_ack_topic", "/target_manager/frame_ack");
  auto manager = std::make_shared<Probe>(options, false);
  auto peer = std::make_shared<rclcpp::Node>("manager_frame_test_peer");
  std::vector<Header> frames, expected;
  auto sub = peer->create_subscription<Header>("/target_manager/frame_ack", 100,
    [&](Header::ConstSharedPtr h) {frames.push_back(*h);});
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(manager); executor.add_node(peer);
  ASSERT_TRUE(spin_until(executor, [&]() {return sub->get_publisher_count() == 1;}));
  auto consume = [&](const std::shared_ptr<Message> & m) {
      manager->consume(m);
      auto h = m->header; h.stamp = m->input_stamp; expected.push_back(h);
    };
  consume(model());
  manager->time_ns = 1150000000;
  auto measured = model(); measured->header.stamp.nanosec = 150000000;
  measured->detection_stamp.nanosec = 140000000; measured->input_stamp = measured->detection_stamp;
  measured->confidence = 0.95F; measured->variance[0] = 12.0F;
  consume(measured); ASSERT_EQ(manager->sent.size(), 1u);
  // Empty input carries the last model unchanged, with only its driving frame advanced.
  manager->time_ns = 1305000000;
  auto empty = std::make_shared<Message>(*measured); empty->input_stamp.nanosec = 300000000;
  consume(empty); ASSERT_EQ(manager->sent.size(), 2u);
  EXPECT_EQ(manager->sent.back().header, measured->header);
  EXPECT_EQ(manager->sent.back().detection_stamp, measured->detection_stamp);
  EXPECT_EQ(manager->sent.back().variance, measured->variance);
  manager->time_ns = 1310000000;
  auto update = model(); update->header.stamp.nanosec = 310000000;
  update->detection_stamp.nanosec = 305000000; update->input_stamp = update->detection_stamp;
  update->center.x += 0.2; consume(update); ASSERT_EQ(manager->sent.size(), 3u);
  manager->time_ns = 1320000000;
  auto clear = model(); clear->selected_track = false; clear->input_stamp.nanosec = 320000000;
  consume(clear); ASSERT_EQ(manager->sent.size(), 4u); EXPECT_TRUE(manager->sent.back().clear);
  manager->tick();
  clear->input_stamp.nanosec = 330000000; consume(clear);
  ASSERT_TRUE(spin_until(executor, [&]() {return frames.size() >= expected.size();}));
  EXPECT_EQ(frames, expected);
}

TEST_F(ManagerNodeTest, HeldRefreshFrameAckWaitsForConsumerDespiteOldModelStamp)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("use_sim_time", true);
  options.append_parameter_override("consumer_ack_topic", "/test/held_refresh_consumer_ack");
  auto manager = std::make_shared<Probe>(options);
  auto peer = std::make_shared<rclcpp::Node>("held_refresh_consumer_test_peer");
  auto consumed = peer->create_publisher<Header>("/test/held_refresh_consumer_ack", 100);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(manager); executor.add_node(peer);
  ASSERT_TRUE(spin_until(executor, [&]() {return consumed->get_subscription_count() == 1;}));
  auto initial = model(); manager->consume(initial); EXPECT_TRUE(manager->acks.empty());
  consumed->publish(initial->header);
  ASSERT_TRUE(spin_until(executor, [&]() {return manager->acks.size() == 1;}));
  manager->time_ns = 1150000000;
  auto measured = model(); measured->header.stamp.nanosec = 150000000;
  measured->detection_stamp.nanosec = 140000000; measured->input_stamp = measured->detection_stamp;
  measured->confidence = 0.95F; manager->consume(measured);
  ASSERT_EQ(manager->acks.size(), 2u);
  manager->time_ns = 1305000000;
  auto empty = std::make_shared<Message>(*measured); empty->input_stamp.nanosec = 300000000;
  manager->consume(empty); ASSERT_EQ(manager->sent.size(), 2u);
  EXPECT_EQ(manager->acks.size(), 2u);
  EXPECT_EQ(manager->sent.back().header, measured->header);
  consumed->publish(manager->sent.back().header);
  ASSERT_TRUE(spin_until(executor, [&]() {return manager->acks.size() == 3;}));
  EXPECT_EQ(manager->acks.back().stamp, empty->input_stamp);
  EXPECT_NE(manager->acks.back().stamp, manager->sent.back().header.stamp);
}

TEST_F(ManagerNodeTest, RefreshForwardsNewEvidenceAtItsCarriedTrueTime)
{
  // Before the 1.310 s tick that clears the first model (see the timer-clear test).
  Probe node; node.consume(model()); auto next = model();
  node.time_ns = 1308000000;
  next->header.stamp.nanosec = 300000000;
  next->detection_stamp.nanosec = 290000000;
  next->variance[2] = 45.0F;
  node.consume(next);
  ASSERT_EQ(node.sent.size(), 2u);
  EXPECT_EQ(node.sent.back().header, next->header);
  EXPECT_EQ(node.sent.back().detection_stamp, next->detection_stamp);
  EXPECT_EQ(node.sent.back().variance, next->variance);
  EXPECT_EQ(node.sent.back().confidence, next->confidence);
}

TEST_F(ManagerNodeTest, StampEqualToTheDecisionTimeKeepsTheTarget)
{
  // 1.128 s is one ulp apart as sec + nanosec * 1e-9 and as nanoseconds / 1e9.
  Probe node; node.consume(model()); auto next = model();
  node.time_ns = 1128000000;
  next->header.stamp.nanosec = 128000000;
  next->center.x += 0.2;
  node.consume(next);
  ASSERT_EQ(node.sent.size(), 2u);
  EXPECT_FALSE(node.sent.back().clear);
  EXPECT_EQ(node.sent.back().header, next->header);
}

TEST_F(ManagerNodeTest, TimerClearIsFreshZeroModelWithReleasedIdentity)
{
  Probe node; node.consume(model());
  node.time_ns = 1520000000; node.tick();
  ASSERT_EQ(node.sent.size(), 2u);
  const auto & clear = node.sent.back();
  EXPECT_TRUE(clear.clear); EXPECT_FALSE(clear.valid);
  EXPECT_EQ(clear.header.stamp.nanosec, 520000000u);
  EXPECT_EQ(clear.detection_stamp.sec, 0);
  EXPECT_EQ(clear.robot_track_id, 7u);
  EXPECT_EQ(clear.center.x, 0); EXPECT_EQ(clear.confidence, 0);
  node.tick(); EXPECT_EQ(node.sent.size(), 2u);
}

TEST_F(ManagerNodeTest, DecisionsFollowTheTickGridNotCallbackTiming)
{
  // A: the timer keeps up. B: its callback runs late, after a later input arrived.
  Probe a, b; a.consume(model()); b.consume(model());
  for (int64_t t = 1105000000; t <= 1600000000; t += 5000000) {a.time_ns = t; a.tick();}
  auto next = model();
  next->header.stamp.nanosec = 600000000; next->detection_stamp.nanosec = 590000000;
  a.time_ns = 1600000000; a.consume(next);
  b.time_ns = 1600000000; b.consume(next); b.tick();
  ASSERT_GE(a.sent.size(), 2u);
  ASSERT_EQ(b.sent.size(), a.sent.size());
  for (size_t i = 0; i < a.sent.size(); ++i) {
    EXPECT_EQ(b.sent[i].clear, a.sent[i].clear);
    EXPECT_EQ(b.sent[i].header.stamp, a.sent[i].header.stamp);
  }
  // The clear is decided at the first 5 ms tick past the threshold, not at the late callback.
  EXPECT_TRUE(a.sent[1].clear);
  EXPECT_EQ(a.sent[1].header.stamp.nanosec % 5000000u, 0u);
  EXPECT_LT(a.sent[1].header.stamp.nanosec, 600000000u);
}

TEST_F(ManagerNodeTest, RefreshDueAtAnInputForwardsThePreviousModelWhicheverRunsFirst)
{
  // The 1.305 s refresh tick and the input stamped 1.305 s are both ready. A's timer runs
  // first; B's input arrives while its clock still reads 1.300 s.
  auto at = [this](uint32_t state_ns, uint32_t detection_ns) {
      auto m = model(); m->header.stamp.nanosec = state_ns;
      m->detection_stamp.nanosec = detection_ns; m->input_stamp = m->detection_stamp;
      return m;
    };
  const auto first = at(100000000, 50000000), second = at(200000000, 190000000),
    third = at(305000000, 295000000);
  Probe a, b; a.consume(first); b.consume(first);
  for (int64_t t = 1105000000; t <= 1305000000; t += 5000000) {
    a.time_ns = t; a.tick();
    if (t == 1200000000) {a.consume(second);}
  }
  a.consume(third);
  b.time_ns = 1200000000; b.consume(second);
  b.time_ns = 1300000000; b.consume(third);
  ASSERT_EQ(a.sent.size(), 2u);
  ASSERT_EQ(b.sent.size(), a.sent.size());
  EXPECT_EQ(a.sent[1].header, second->header);
  EXPECT_EQ(b.sent[1].header, a.sent[1].header);
  EXPECT_EQ(b.sent[1].detection_stamp, a.sent[1].detection_stamp);
}

TEST_F(ManagerNodeTest, FloatMessageConfidenceHonorsBothEqualityBoundaries)
{
  Probe node; auto m = model(); m->confidence = 0.60F;
  node.consume(m); ASSERT_EQ(node.sent.size(), 1u); EXPECT_TRUE(node.sent[0].valid);
  m->confidence = 0.40F; node.consume(m);
  ASSERT_EQ(node.sent.size(), 2u); EXPECT_TRUE(node.sent[1].clear);
}

TEST_F(ManagerNodeTest, ExplicitRetirementAndWeakResetClearImmediately)
{
  for (bool retired : {true, false}) {
    Probe node; node.consume(model()); auto status = model();
    status->selected_track = !retired; status->reset = !retired;
    status->confidence = 0.5F;
    node.consume(status);
    ASSERT_EQ(node.sent.size(), 2u);
    EXPECT_TRUE(node.sent.back().clear);
  }
}

TEST_F(ManagerNodeTest, WrongFrameFailsClosedAndClearAcknowledgesInput)
{
  Probe node; node.consume(model()); auto bad = model(); bad->header.frame_id = "map";
  node.consume(bad);
  EXPECT_TRUE(node.sent.back().clear);
  EXPECT_EQ(node.acks.back().stamp, bad->input_stamp);
  EXPECT_EQ(node.acks.back().frame_id, bad->header.frame_id);
}

TEST_F(ManagerNodeTest, ConfiguredAimFrameAssignsAndClearsInThatFrame)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("odom_frame", "test_odom");
  Probe node(options); auto m = model(); m->header.frame_id = "test_odom";
  node.consume(m);
  ASSERT_EQ(node.sent.size(), 1u);
  EXPECT_TRUE(node.sent[0].valid);
  node.time_ns = 1520000000; node.tick();
  ASSERT_EQ(node.sent.size(), 2u);
  EXPECT_TRUE(node.sent[1].clear);
  EXPECT_EQ(node.sent[1].header.frame_id, "test_odom");
}

TEST_F(ManagerNodeTest, ConfidentSameIdentityResetReleasesPlannerBeforeReassigning)
{
  Probe node; node.consume(model()); auto reset = model(); reset->reset = true;
  node.consume(reset);
  ASSERT_EQ(node.sent.size(), 3u);
  EXPECT_TRUE(node.sent[1].clear);
  EXPECT_TRUE(node.sent[2].valid); EXPECT_FALSE(node.sent[2].clear);
  node.tick(); EXPECT_EQ(node.sent.size(), 3u);
}

TEST_F(ManagerNodeTest, FixtureAckWaitsForEveryEmittedStateToBeConsumed)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("consumer_ack_topic", "/test/manager_consumer_ack");
  auto manager = std::make_shared<Probe>(options);
  auto peer = std::make_shared<rclcpp::Node>("manager_consumer_test_peer");
  auto consumed = peer->create_publisher<Header>("/test/manager_consumer_ack", 100);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(manager); executor.add_node(peer);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (consumed->get_subscription_count() == 0 && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
  }
  ASSERT_GT(consumed->get_subscription_count(), 0u);
  manager->consume(model());
  auto reset = model(); reset->reset = true; manager->consume(reset);
  ASSERT_EQ(manager->sent.size(), 3u);
  EXPECT_TRUE(manager->acks.empty());
  for (size_t i = 0; i < 3; ++i) {
    consumed->publish(Header{});
    const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (manager->acks.size() < (i == 0 ? 1u : i == 2 ? 2u : 1u) &&
      std::chrono::steady_clock::now() < until) {executor.spin_some();}
    if (i == 1) {executor.spin_some(); EXPECT_EQ(manager->acks.size(), 1u);}
  }
  ASSERT_EQ(manager->acks.size(), 2u);
}

TEST_F(ManagerNodeTest, TickAckIsDisabledByDefault)
{
  Probe node;
  EXPECT_EQ(node.get_parameter("tick_ack_topic").as_string(), "");
  EXPECT_EQ(node.count_publishers("/target_manager/tick_ack"), 0u);
}

TEST_F(ManagerNodeTest, TickAckStampsEachGridTickOnceItsSendsAreConsumed)
{
  // A lockstep bench waits on this ack before moving /clock on, so a timer refresh or
  // clear reaches the consumer at the same sim time on every run.
  rclcpp::NodeOptions options;
  options.append_parameter_override("consumer_ack_topic", "/test/tick_consumer_ack");
  options.append_parameter_override("tick_ack_topic", "/test/tick_ack");
  auto manager = std::make_shared<Probe>(options);
  auto peer = std::make_shared<rclcpp::Node>("manager_tick_ack_test_peer");
  auto consumed = peer->create_publisher<Header>("/test/tick_consumer_ack", 100);
  std::vector<int64_t> ticks;
  auto sub = peer->create_subscription<Header>("/test/tick_ack", 100,
      [&](Header::ConstSharedPtr h) {ticks.push_back(rclcpp::Time(h->stamp).nanoseconds());});
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(manager); executor.add_node(peer);
  ASSERT_TRUE(spin_until(executor, [&] {
      return consumed->get_subscription_count() > 0 && sub->get_publisher_count() > 0;
    }));
  // The 1.100 s tick runs before the input and has nothing to wait for; the Assign does.
  manager->consume(model());
  ASSERT_EQ(manager->sent.size(), 1u);
  ASSERT_TRUE(spin_until(executor, [&] {return ticks.size() == 1;}));
  EXPECT_EQ(ticks[0], 1100000000);
  manager->time_ns = 1110000000; manager->tick();
  for (int i = 0; i < 20; ++i) {executor.spin_some();}
  EXPECT_EQ(ticks.size(), 1u);  // 1.105 and 1.110 wait for the Assign's consumption
  consumed->publish(Header{});
  ASSERT_TRUE(spin_until(executor, [&] {return ticks.size() == 3;}));
  EXPECT_EQ(ticks[1], 1105000000);
  EXPECT_EQ(ticks[2], 1110000000);
}

TEST_F(ManagerNodeTest, EpochZeroRequiresSimulatedClock)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("deterministic_epoch_zero", true);
  EXPECT_THROW(thornbots_pkg::TargetManagerNode{options}, std::invalid_argument);
}

TEST_F(ManagerNodeTest, EpochZeroAcknowledgesInitializationBeforeTheClockAdvances)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("use_sim_time", true);
  options.append_parameter_override("deterministic_epoch_zero", true);
  auto manager = std::make_shared<thornbots_pkg::TargetManagerNode>(options);
  auto peer = std::make_shared<rclcpp::Node>("manager_epoch_test_peer");
  auto clock = peer->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
  int ready_count = 0;
  auto ready = peer->create_subscription<Header>(
    "/target_manager/epoch_zero_ready", rclcpp::QoS(1).reliable().transient_local(),
    [&](Header::ConstSharedPtr h) {
      EXPECT_EQ(h->stamp.sec, 0); EXPECT_EQ(h->stamp.nanosec, 0u); ++ready_count;
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(manager); executor.add_node(peer);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  rosgraph_msgs::msg::Clock zero;
  while (ready_count == 0 && std::chrono::steady_clock::now() < deadline) {
    clock->publish(zero); executor.spin_some();
  }
  EXPECT_EQ(ready_count, 1);
}

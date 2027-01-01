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

#ifndef THORNBOTS_PKG__TARGET_MANAGER_NODE_HPP_
#define THORNBOTS_PKG__TARGET_MANAGER_NODE_HPP_

#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "dji_serial_bridge/msg/target_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "std_msgs/msg/header.hpp"
#include "thornbots_pkg/target_manager_core.hpp"

namespace thornbots_pkg
{
class TargetManagerNode : public rclcpp::Node
{
public:
  explicit TargetManagerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

protected:
  using Message = dji_serial_bridge::msg::TargetState;
  void consume(Message::ConstSharedPtr msg);
  void tick();
  virtual rclcpp::Time decision_time() const {return now();}
  std::function<void(const Message &)> send_;
  std::function<void(const std_msgs::msg::Header &)> ack_, none_;
  std::function<void(TargetEvent, const Message &)> observe_;

private:
  void emit(TargetEvent event, const rclcpp::Time & at);
  void run_ticks(const rclcpp::Time & until);
  void finish_tick(const rclcpp::Time & at);
  void flush_acks();
  std::unique_ptr<TargetManager> manager_;
  std::string odom_frame_;
  Message::ConstSharedPtr candidate_;
  rclcpp::Publisher<Message>::SharedPtr pub_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr ack_pub_, none_pub_, tick_ack_pub_;
  rclcpp::Subscription<Message>::SharedPtr sub_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr consumer_ack_sub_;
  struct PendingAck
  {
    uint64_t after_emitted;
    std_msgs::msg::Header header;
    bool tick;
  };
  std::deque<PendingAck> pending_acks_;
  uint64_t emitted_ = 0, consumed_ = 0;
  int64_t tick_period_ns_ = 5000000;
  std::optional<int64_t> next_tick_ns_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr epoch_clock_sub_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr epoch_ready_pub_;
  bool epoch_failed_ = false;
};
}
#endif

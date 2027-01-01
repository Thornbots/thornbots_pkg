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

#include "thornbots_pkg/match_wifi_guard_core.hpp"
#include <dji_serial_bridge/msg/ref_sys_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <memory>
#include <string>

class MatchWifiGuardNode : public rclcpp::Node {
 public:
  MatchWifiGuardNode() : Node("match_wifi_guard") {
    request_ = declare_parameter<std::string>(
      "request_file", "/run/thornbots-net/wifi-off.request");
    subscription_ = create_subscription<dji_serial_bridge::msg::RefSysStatus>(
      "/dji_serial_bridge/ref_sys", rclcpp::SensorDataQoS(),
      [this](dji_serial_bridge::msg::RefSysStatus::ConstSharedPtr message) {
        if (!guard_.observe(message->game_stage)) { return; }
        std::string error;
        if (thornbots_pkg::write_wifi_off_request(request_, error)) {
          RCLCPP_WARN(get_logger(), "Battle confirmed: host Wi-Fi disconnect requested");
        } else {
          RCLCPP_ERROR(get_logger(), "Wi-Fi request failed: %s (check host request mount)",
            error.c_str());
        }
      });
  }
 private:
  thornbots_pkg::MatchWifiGuard guard_;
  std::string request_;
  rclcpp::Subscription<dji_serial_bridge::msg::RefSysStatus>::SharedPtr subscription_;
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MatchWifiGuardNode>());
  rclcpp::shutdown();
  return 0;
}

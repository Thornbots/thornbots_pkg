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
#include <limits>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace thornbots_pkg
{

using sensor_msgs::msg::LaserScan;

class LidarSelfFilter : public rclcpp::Node
{
public:
  LidarSelfFilter()
  : Node("lidar_self_filter")
  {
    declare_parameter("blind_angle_start", -0.5585);
    declare_parameter("blind_angle_end", 1.0123);
    sub_ = create_subscription<LaserScan>(
      "scan_raw", 10, [this](LaserScan::ConstSharedPtr m) {scan_callback(*m);});
    // latched: lockstep simulation only.
    pub_ = create_publisher<LaserScan>("scan", declare_parameter("latched", false) ?
      rclcpp::QoS(10).reliable().transient_local() : rclcpp::QoS(10));
  }

private:
  void scan_callback(const LaserScan & msg)
  {
    LaserScan out = msg;
    const double two_pi = 2.0 * M_PI;
    const auto wrap = [two_pi](double angle) {
        double wrapped = std::fmod(angle, two_pi);
        return wrapped < 0.0 ? wrapped + two_pi : wrapped;
      };
    const double start = wrap(get_parameter("blind_angle_start").as_double());
    const double end = wrap(get_parameter("blind_angle_end").as_double());
    const double angle_min = msg.angle_min, increment = msg.angle_increment;
    for (size_t i = 0; i < out.ranges.size(); ++i) {
      const double angle = angle_min + static_cast<double>(i) * increment;
      const double wrapped = wrap(angle);
      const bool in_sector = start <= end ?
        start <= wrapped && wrapped <= end : start <= wrapped || wrapped <= end;
      if (in_sector) {
        out.ranges[i] = std::numeric_limits<float>::infinity();
        if (i < out.intensities.size()) {
          out.intensities[i] = 0.0f;
        }
      }
    }
    pub_->publish(out);
  }

  rclcpp::Subscription<LaserScan>::SharedPtr sub_;
  rclcpp::Publisher<LaserScan>::SharedPtr pub_;
};

}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<thornbots_pkg::LidarSelfFilter>());
  rclcpp::shutdown();
  return 0;
}

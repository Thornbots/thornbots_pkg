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

// Stands in for the RealSense in test_full_stack_ros.py: loaded into the perception container, it
// publishes one picture and a flat depth image intra-process, stamped at capture, then times each
// picture to every later stage.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <fstream>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "dji_serial_bridge/msg/armor_keypoints_array.hpp"
#include "dji_serial_bridge/msg/panel_detection_array.hpp"
#include "dji_serial_bridge/msg/target_state.hpp"

namespace thornbots_pkg
{
using dji_serial_bridge::msg::ArmorKeypointsArray;
using dji_serial_bridge::msg::PanelDetectionArray;
using dji_serial_bridge::msg::TargetState;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using Clock = std::chrono::steady_clock;

class FullStackCamera : public rclcpp::Node
{
public:
  explicit FullStackCamera(const rclcpp::NodeOptions & options)
  : Node("full_stack_camera", options)
  {
    const auto path = declare_parameter("picture", std::string());  // raw rgb8, 960x540
    hz_ = declare_parameter("hz", 60.0);
    warmup_s_ = declare_parameter("warmup_s", 10.0);
    measure_s_ = declare_parameter("measure_s", 60.0);
    report_ = declare_parameter("report", std::string());
    std::ifstream file(path, std::ios::binary);
    color_.header.frame_id = "camera_color_optical_frame";
    color_.data.assign(std::istreambuf_iterator<char>(file), {});
    describe(color_, 960, 540, 3, "rgb8");
    color_info_ = info(color_, 698.0);
    const auto depth_mm = static_cast<uint16_t>(declare_parameter("depth_m", 2.0) * 1000.0);
    depth_.header.frame_id = "camera_depth_optical_frame";
    for (int i = 0; i < 640 * 480; ++i) {
      depth_.data.push_back(depth_mm & 0xff);
      depth_.data.push_back(depth_mm >> 8);
    }
    describe(depth_, 640, 480, 2, "16UC1");
    depth_info_ = info(depth_, 385.0);

    color_pub_ = create_publisher<Image>("/color/image_raw", 10);
    color_info_pub_ = create_publisher<CameraInfo>("/color/camera_info", 10);
    depth_pub_ = create_publisher<Image>("/depth/image_rect_raw", 10);
    depth_info_pub_ = create_publisher<CameraInfo>("/depth/camera_info", 10);

    watch<ArmorKeypointsArray>("/cv/armor_keypoints", "1 keypoints");
    watch<PanelDetectionArray>("/cv/panel_detections", "2 depth");
    watch<PanelDetectionArray>("/cv/robot_panels", "3 selector");
    tracker_sub_ = create_subscription<TargetState>(
      "/cv/tracker/target_state", rclcpp::QoS(100), [this](TargetState::ConstSharedPtr m) {
        arrived("4 tracker", m->input_stamp, m->valid);
      });
    // Sent only when the aim changes or is due a refresh, so not once per picture.
    sent_sub_ = create_subscription<TargetState>(
      "/dji_serial_bridge/target_state", rclcpp::SensorDataQoS(),
      [this](TargetState::ConstSharedPtr m) {
        if (m->valid && !m->clear) {arrived("5 sent to MCB", m->detection_stamp, true);}
      });
    thread_ = std::thread([this]() {run();});
  }

  ~FullStackCamera() override
  {
    stop_ = true;
    thread_.join();
  }

private:
  struct Stage
  {
    std::set<int64_t> seen;
    std::vector<double> ms;
    std::size_t useful = 0;
  };

  static void describe(Image & image, int width, int height, int bytes, const char * encoding)
  {
    image.width = width;
    image.height = height;
    image.step = width * bytes;
    image.encoding = encoding;
    if (image.data.size() != static_cast<std::size_t>(image.step) * height) {
      throw std::runtime_error(std::string("wrong size for ") + encoding);
    }
  }

  static CameraInfo info(const Image & image, double f)
  {
    CameraInfo out;
    out.header = image.header;
    out.width = image.width;
    out.height = image.height;
    out.distortion_model = "plumb_bob";
    out.d.assign(5, 0.0);
    const double cx = image.width / 2.0, cy = image.height / 2.0;
    out.k = {f, 0, cx, 0, f, cy, 0, 0, 1};
    out.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    out.p = {f, 0, cx, 0, 0, f, cy, 0, 0, 0, 1, 0};
    return out;
  }

  template<typename Array>
  void watch(const std::string & topic, const std::string & stage)
  {
    subs_.push_back(create_subscription<Array>(
        topic, rclcpp::QoS(100), [this, stage](typename Array::ConstSharedPtr m) {
          arrived(stage, m->header.stamp, !m->detections.empty());
        }));
  }

  void arrived(const std::string & stage, const rclcpp::Time & stamp, bool useful)
  {
    const auto at = now();
    std::lock_guard<std::mutex> lock(mutex_);
    tracking_ = tracking_ || (stage[0] == '4' && useful);
    auto & s = stages_[stage];
    if (!sent_.count(stamp.nanoseconds()) || !s.seen.insert(stamp.nanoseconds()).second) {return;}
    s.ms.push_back((at.nanoseconds() - stamp.nanoseconds()) / 1e6);
    s.useful += useful;
  }

  template<typename Message, typename Publisher>
  static void send(const Message & message, const rclcpp::Time & stamp, Publisher & publisher)
  {
    auto out = std::make_unique<Message>(message);
    out->header.stamp = stamp;
    publisher->publish(std::move(out));
  }

  void picture(bool timed)
  {
    const auto stamp = now();
    if (timed) {
      std::lock_guard<std::mutex> lock(mutex_);
      sent_.insert(stamp.nanoseconds());
    }
    send(depth_info_, stamp, depth_info_pub_);
    send(depth_, stamp, depth_pub_);
    send(color_info_, stamp, color_info_pub_);
    send(color_, stamp, color_pub_);
  }

  void run()
  {
    const auto after = [](double s) {
        return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(s));
      };
    // Slowly until the engine has loaded and the tracker holds the target.
    while (!stop_) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (tracking_) {break;}
      }
      picture(false);
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    const auto begin = Clock::now();
    const auto timed_from = begin + after(warmup_s_), end = timed_from + after(measure_s_);
    for (int64_t i = 0; !stop_; ++i) {
      const auto due = begin + after(i / hz_);
      if (due >= end) {break;}
      std::this_thread::sleep_until(due);
      picture(due >= timed_from);
    }
    std::this_thread::sleep_for(std::chrono::seconds(1));
    write_report();
  }

  void write_report()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::ofstream out(report_ + ".part");
    out << "{\"pictures\": " << sent_.size() << ", \"stages\": {";
    const char * comma = "";
    for (auto & [name, s] : stages_) {
      std::sort(s.ms.begin(), s.ms.end());
      const auto at = [&ms = s.ms](double q) {
          return ms.empty() ? -1.0 : ms[static_cast<std::size_t>(q * (ms.size() - 1))];
        };
      out << comma << "\"" << name << "\": {\"arrived\": " << s.ms.size() << ", \"useful\": " <<
        s.useful << ", \"p50\": " << at(0.5) << ", \"p95\": " << at(0.95) << ", \"p99\": " <<
        at(0.99) << ", \"max\": " << at(1.0) << "}";
      comma = ", ";
    }
    out << "}}\n";
    out.close();
    std::rename((report_ + ".part").c_str(), report_.c_str());
  }

  double hz_, warmup_s_, measure_s_;
  std::string report_;
  Image color_, depth_;
  CameraInfo color_info_, depth_info_;
  rclcpp::Publisher<Image>::SharedPtr color_pub_, depth_pub_;
  rclcpp::Publisher<CameraInfo>::SharedPtr color_info_pub_, depth_info_pub_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  rclcpp::Subscription<TargetState>::SharedPtr tracker_sub_, sent_sub_;
  std::mutex mutex_;
  std::set<int64_t> sent_;
  std::map<std::string, Stage> stages_;
  bool tracking_ = false;
  std::atomic<bool> stop_{false};
  std::thread thread_;
};
}

RCLCPP_COMPONENTS_REGISTER_NODE(thornbots_pkg::FullStackCamera)

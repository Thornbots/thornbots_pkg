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

// Replays detections into target_selector -> target_tracker -> target_manager
// and prints callback time, latency, drops and CPU as one table. Runs the
// installed nodes unmodified on a ROS domain of its own, so nothing it sends can
// reach a robot's relay. See README.md, "Chain benchmark".

#include <fcntl.h>
#include <signal.h>
#include <sys/prctl.h>
#include <sys/utsname.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "ament_index_cpp/get_package_prefix.hpp"
#include "dji_serial_bridge/msg/panel_detection_array.hpp"
#include "dji_serial_bridge/msg/ref_sys_status.hpp"
#include "dji_serial_bridge/msg/target_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialization.hpp"
#include "rosbag2_cpp/reader.hpp"
#include "rosbag2_cpp/writer.hpp"
#include "rosbag2_storage/storage_filter.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "thornbots_pkg/room_check_core.hpp"

namespace
{
using dji_serial_bridge::msg::PanelDetection;
using dji_serial_bridge::msg::PanelDetectionArray;
using dji_serial_bridge::msg::RefSysStatus;
using dji_serial_bridge::msg::TargetState;
using tf2_msgs::msg::TFMessage;
using thornbots_pkg::room_check::number;
using thornbots_pkg::room_check::percentile;
using Steady = std::chrono::steady_clock;
using namespace std::chrono_literals;
namespace fs = std::filesystem;

const char kDetections[] = "/cv/panel_detections";
const char kRobotPanels[] = "/cv/robot_panels";
const char kTracked[] = "/cv/tracker/target_state";
const char kManaged[] = "/cv/target_state";
const char kRefSys[] = "/dji_serial_bridge/ref_sys";

struct Options
{
  std::string bag, save_bag;
  double synthetic_s = 0, delay_ms = 0;
  int drop_every = 0, domain = 99;
};

const char kUsage[] =
  "usage: chain_benchmark (--bag DIR | --synthetic SECONDS) [--domain N]\n"
  "  --save-bag DIR   write the synthetic input as a rosbag and exit\n"
  "  self-check: --drop-every N   withhold every Nth frame but count it as published\n"
  "              --delay-ms X     sleep X ms in target_selector's detection callback\n";

Options parse(int argc, char ** argv)
{
  Options o;
  for (int i = 1; i < argc; ++i) {
    const std::string key = argv[i];
    if (++i == argc) {throw std::invalid_argument(kUsage);}
    const std::string value = argv[i];
    if (key == "--bag") {
      o.bag = value;
    } else if (key == "--save-bag") {
      o.save_bag = value;
    } else if (key == "--synthetic") {
      o.synthetic_s = std::stod(value);
    } else if (key == "--drop-every") {
      o.drop_every = std::stoi(value);
    } else if (key == "--delay-ms") {
      o.delay_ms = std::stod(value);
    } else if (key == "--domain") {
      o.domain = std::stoi(value);
    } else {
      throw std::invalid_argument(kUsage);
    }
  }
  const bool synthetic = o.synthetic_s > 0;
  if (o.bag.empty() != synthetic || (!o.save_bag.empty() && !synthetic) ||
    o.drop_every < 0 || o.delay_ms < 0 || o.domain < 0)
  {
    throw std::invalid_argument(kUsage);
  }
  return o;
}

int64_t ns(const builtin_interfaces::msg::Time & t)
{
  return t.sec * 1000000000LL + t.nanosec;
}
int64_t steady_ns()
{
  return std::chrono::nanoseconds(Steady::now().time_since_epoch()).count();
}
int64_t system_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

struct Event
{
  int64_t at;  // when the message was received, ns
  std::variant<PanelDetectionArray, RefSysStatus, TFMessage> msg;
};
struct Input
{
  std::vector<Event> events;  // in time order
  TFMessage statics;
};

// ---- Input -----------------------------------------------------------------

void add_robot(
  PanelDetectionArray & frame, double cx, double cy, double yaw, float confidence, int class_id)
{
  const double radius = 0.27, half_width = 0.0675, half_height = 0.0275;
  for (int k = 0; k < 4; ++k) {
    const double a = yaw + k * M_PI / 2, nx = std::cos(a), ny = std::sin(a);
    const double x = cx + radius * nx, y = cy + radius * ny;
    if (-(nx * x + ny * y) < 0.4 * std::hypot(x, y)) {continue;}  // faces away from the camera
    PanelDetection d;
    d.header = frame.header;
    d.center.x = x; d.center.y = y;
    d.depth_m = x;
    for (int c = 0; c < 4; ++c) {  // TL, TR, BR, BL
      const double side = c == 0 || c == 3 ? half_width : -half_width;
      d.corners[c].x = x + side * ny;
      d.corners[c].y = y - side * nx;
      d.corners[c].z = c < 2 ? half_height : -half_height;
    }
    d.confidence = confidence;
    d.class_id = class_id;
    d.normal.x = nx; d.normal.y = ny;
    d.has_normal = true;
    d.normal_yaw_std = 0.1;
    frame.detections.push_back(d);
  }
}

// Two enemy robots at 60 Hz, one weaving and spinning, with 100 Hz camera TF and
// 10 Hz referee data. No noise and no randomness: every run gets the same messages.
Input synthesize(double seconds)
{
  // Frames arrive 60 ms after capture, sim's cv_target_emulator publish_latency_s.
  const int64_t frame_age = 60000000, tf_age = 5000000, epoch = 1000000000;
  Input in;
  auto stamp = [](int64_t t) {
      builtin_interfaces::msg::Time out;
      out.sec = static_cast<int32_t>(t / 1000000000);
      out.nanosec = static_cast<uint32_t>(t % 1000000000);
      return out;
    };
  for (int i = 0; i < std::lround(seconds * 60); ++i) {
    const double t = i / 60.0;
    PanelDetectionArray frame;
    frame.header.stamp = stamp(epoch + std::llround(t * 1e9));
    frame.header.frame_id = "camera";
    add_robot(frame, 3.0, 0.5 * std::sin(t), 4.0 * t, 0.9F, 6);
    add_robot(frame, 4.5, -1.5, 2.8, 0.7F, 5);
    in.events.push_back({ns(frame.header.stamp) + frame_age, frame});
  }
  for (int i = 0; i < std::lround(seconds * 100) + 10; ++i) {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = stamp(epoch + i * 10000000LL);
    tf.header.frame_id = "odom";
    tf.child_frame_id = "head";
    tf.transform.rotation.w = 1;
    TFMessage m;
    m.transforms.push_back(tf);
    in.events.push_back({ns(tf.header.stamp) + tf_age, m});
  }
  for (int i = 0; i < std::ceil(seconds * 10); ++i) {
    RefSysStatus ref;
    ref.header.stamp = stamp(epoch + i * 100000000LL);
    ref.robot_id = 107;
    ref.is_on_blue_team = true;
    in.events.push_back({ns(ref.header.stamp), ref});
  }
  geometry_msgs::msg::TransformStamped mount;
  mount.header.stamp = stamp(epoch);
  mount.header.frame_id = "head";
  mount.child_frame_id = "camera";
  mount.transform.translation.z = 0.4;
  mount.transform.rotation.w = 1;
  in.statics.transforms.push_back(mount);
  std::stable_sort(in.events.begin(), in.events.end(),
    [](const Event & a, const Event & b) {return a.at < b.at;});
  return in;
}

void save(const Input & in, const std::string & path)
{
  rosbag2_cpp::Writer writer;
  writer.open(path);
  writer.write(in.statics, "/tf_static", rclcpp::Time(in.events.front().at));
  for (const auto & e : in.events) {
    std::visit([&](const auto & m) {
        using Message = std::decay_t<decltype(m)>;
        const char * topic = std::is_same_v<Message, TFMessage> ? "/tf" :
        std::is_same_v<Message, RefSysStatus> ? kRefSys : kDetections;
        writer.write(m, topic, rclcpp::Time(e.at));
      }, e.msg);
  }
}

template<class Message>
Message deserialize(const rosbag2_storage::SerializedBagMessage & raw)
{
  Message out;
  const rclcpp::SerializedMessage data(*raw.serialized_data);
  rclcpp::Serialization<Message>().deserialize_message(&data, &out);
  return out;
}

Input load(const std::string & path)
{
  Input in;
  rosbag2_cpp::Reader reader;
  reader.open(path);
  rosbag2_storage::StorageFilter filter;
  filter.topics = {kDetections, kRefSys, "/tf", "/tf_static"};
  reader.set_filter(filter);
  bool dynamic_tf = false;
  while (reader.has_next()) {
    const auto raw = reader.read_next();
    const int64_t at = raw->recv_timestamp;
    if (raw->topic_name == kDetections) {
      in.events.push_back({at, deserialize<PanelDetectionArray>(*raw)});
    } else if (raw->topic_name == kRefSys) {
      in.events.push_back({at, deserialize<RefSysStatus>(*raw)});
    } else if (raw->topic_name == "/tf") {
      in.events.push_back({at, deserialize<TFMessage>(*raw)});
      dynamic_tf = true;
    } else {
      const auto m = deserialize<TFMessage>(*raw);
      in.statics.transforms.insert(
        in.statics.transforms.end(), m.transforms.begin(), m.transforms.end());
    }
  }
  if (!dynamic_tf) {throw std::runtime_error("bag has no /tf; target_tracker needs odom->camera");}
  std::stable_sort(in.events.begin(), in.events.end(),
    [](const Event & a, const Event & b) {return a.at < b.at;});
  return in;
}

// Checks the input and describes it: frames, rate, span.
std::string describe(const Input & in, size_t & frames)
{
  frames = 0;
  int64_t first = 0, last = 0;
  for (const auto & e : in.events) {
    const auto * m = std::get_if<PanelDetectionArray>(&e.msg);
    if (!m) {continue;}
    if (!frames++) {first = e.at;}
    last = e.at;
    if (std::abs(e.at - ns(m->header.stamp)) > 5000000000LL) {
      throw std::runtime_error("detection stamps are over 5 s from their record time; "
              "record a sim bag with --use-sim-time");
    }
  }
  if (frames < 2) {throw std::runtime_error(std::string("input has no frames on ") + kDetections);}
  const double span = (last - first) * 1e-9;
  return std::to_string(frames) + " frames at " + number((frames - 1) / span, 1) + " Hz over " +
         number(span, 1) + " s";
}

// ---- Measured processes ----------------------------------------------------

class Child
{
public:
  Child(
    const std::string & name, const std::string & prefix, const fs::path & dir,
    std::map<std::string, std::string> env)
  : name(name), trace(dir / (name + ".trace"))
  {
    const std::string lib = prefix + "/lib/thornbots_pkg/", exe = lib + name;
    const std::string log = dir / (name + ".log");
    env["LD_PRELOAD"] = lib + "libcallback_timer.so";
    env["CHAIN_BENCHMARK_TRACE"] = trace;
    std::vector<std::string> storage;
    for (char ** e = environ; *e; ++e) {
      const std::string entry = *e;
      if (!env.count(entry.substr(0, entry.find('=')))) {storage.push_back(entry);}
    }
    for (const auto & [key, value] : env) {storage.push_back(key + "=" + value);}
    std::vector<char *> envp;
    for (auto & s : storage) {envp.push_back(s.data());}
    envp.push_back(nullptr);
    char * const argv[] = {const_cast<char *>(exe.c_str()), nullptr};
    pid_ = fork();
    if (pid_ == 0) {  // only async-signal-safe calls until exec
      prctl(PR_SET_PDEATHSIG, SIGINT);
      const int fd = open(log.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
      dup2(fd, 1);
      dup2(fd, 2);
      execve(exe.c_str(), argv, envp.data());
      _exit(127);
    }
    if (pid_ < 0 || clock_getcpuclockid(pid_, &cpu_clock_)) {
      throw std::runtime_error("cannot start " + name);
    }
  }
  Child(const Child &) = delete;
  Child & operator=(const Child &) = delete;
  ~Child() {stop();}

  bool running()
  {
    if (pid_ > 0 && waitpid(pid_, nullptr, WNOHANG) == pid_) {pid_ = -1;}
    return pid_ > 0;
  }
  // SIGINT makes the node leave spin() and write its trace.
  void stop()
  {
    if (!running()) {return;}
    kill(pid_, SIGINT);
    for (int i = 0; i < 500 && running(); ++i) {std::this_thread::sleep_for(10ms);}
    if (running()) {
      kill(pid_, SIGKILL);
      waitpid(pid_, nullptr, 0);
      pid_ = -1;
    }
  }
  double cpu_seconds() const
  {
    timespec t{};
    clock_gettime(cpu_clock_, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
  }

  const std::string name;
  const fs::path trace;
  double peak_cpu = 0;  // fraction of one core, highest 1 s window

private:
  pid_t pid_ = -1;
  clockid_t cpu_clock_{};
};

struct MachineCpu
{
  double busy = 0, total = 0;
  static MachineCpu now()
  {
    std::ifstream in("/proc/stat");
    std::string cpu;
    in >> cpu;
    MachineCpu out;
    double v = 0;
    for (int i = 0; i < 8 && in >> v; ++i) {  // user .. steal
      out.total += v;
      if (i != 3 && i != 4) {out.busy += v;}  // idle, iowait
    }
    return out;
  }
};

// ---- Harness ---------------------------------------------------------------

class Bench : public rclcpp::Node
{
public:
  Bench()
  : Node("chain_benchmark"),
    detections_(create_publisher<PanelDetectionArray>(kDetections, 10)),
    ref_sys_(create_publisher<RefSysStatus>(kRefSys, rclcpp::SensorDataQoS())),
    tf_(create_publisher<TFMessage>("/tf", 100)),
    tf_static_(create_publisher<TFMessage>("/tf_static", rclcpp::QoS(1).transient_local()))
  {
    tracked_sub_ = observe(kTracked, tracked_);
    managed_sub_ = observe(kManaged, managed_);
  }

  // Empty frames until every hop has answered or matched; they leave no track behind.
  void warm_up(std::vector<std::unique_ptr<Child>> & nodes, const TFMessage & statics)
  {
    tf_static_->publish(statics);
    const auto deadline = Steady::now() + 15s;
    auto settled = Steady::time_point::max();
    while (Steady::now() < settled) {
      if (Steady::now() > deadline) {throw std::runtime_error("the chain did not come up in 15 s");}
      check(nodes);
      PanelDetectionArray empty;
      empty.header.stamp = now();
      empty.header.frame_id = "camera";
      detections_->publish(empty);
      const std::lock_guard<std::mutex> lock(mutex_);
      if (settled == Steady::time_point::max() && !tracked_.empty() &&
        managed_sub_->get_publisher_count() && tf_->get_subscription_count() &&
        ref_sys_->get_subscription_count() && count_subscribers(kTracked) == 2)
      {
        settled = Steady::now() + 1s;
      }
      std::this_thread::sleep_for(16ms);
    }
    std::this_thread::sleep_for(300ms);  // the last empty frame clears the chain
    const std::lock_guard<std::mutex> lock(mutex_);
    tracked_.clear();
    managed_.clear();
  }

  void replay(Input & in, int drop_every, std::vector<std::unique_ptr<Child>> & nodes)
  {
    const int64_t steady_start = steady_ns() + 100000000;
    const int64_t shift = system_ns() + 100000000 - in.events.front().at;
    auto restamp = [shift](builtin_interfaces::msg::Time & t) {
        if (ns(t)) {t = rclcpp::Time(ns(t) + shift);}
      };
    size_t frame = 0;
    for (auto & e : in.events) {
      const Steady::time_point due{std::chrono::nanoseconds(
          steady_start + e.at - in.events.front().at)};
      std::this_thread::sleep_until(due);
      worst_late_ms = std::max(worst_late_ms,
        std::chrono::duration<double, std::milli>(Steady::now() - due).count());
      check(nodes);
      if (auto * m = std::get_if<PanelDetectionArray>(&e.msg)) {
        restamp(m->header.stamp);
        for (auto & d : m->detections) {restamp(d.header.stamp);}
        published.insert(ns(m->header.stamp));
        input_age_ms.push_back((system_ns() - ns(m->header.stamp)) * 1e-6);
        if (drop_every && ++frame % drop_every == 0) {continue;}
        detections_->publish(*m);
      } else if (auto * tf = std::get_if<TFMessage>(&e.msg)) {
        for (auto & t : tf->transforms) {restamp(t.header.stamp);}
        tf_->publish(*tf);
      } else {
        auto & ref = std::get<RefSysStatus>(e.msg);
        restamp(ref.header.stamp);
        ref_sys_->publish(ref);
      }
    }
    std::this_thread::sleep_for(1s);  // backlog: at most 10 queued frames per hop
    check(nodes);
  }

  // Header stamp to the first publish reflecting it, ms, for the replayed frames.
  std::vector<double> latencies(bool managed)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    std::vector<double> out;
    for (const auto & [stamp, sent] : managed ? managed_ : tracked_) {
      if (published.count(stamp)) {out.push_back((sent - stamp) * 1e-6);}
    }
    return out;
  }

  std::set<int64_t> published;
  std::vector<double> input_age_ms;
  double worst_late_ms = 0;

private:
  using Outputs = std::map<int64_t, int64_t>;  // input_stamp -> first publish time, ns

  rclcpp::Subscription<TargetState>::SharedPtr observe(const char * topic, Outputs & out)
  {
    return create_subscription<TargetState>(topic, 1000,
             [this, &out](TargetState::ConstSharedPtr m, const rclcpp::MessageInfo & info) {
               // Invalid but still selected: the tracker dropped the frame (no TF).
               if (m->clear || (!m->valid && m->selected_track)) {return;}
               const std::lock_guard<std::mutex> lock(mutex_);
               out.try_emplace(ns(m->input_stamp), info.get_rmw_message_info().source_timestamp);
             });
  }
  static void check(std::vector<std::unique_ptr<Child>> & nodes)
  {
    if (!rclcpp::ok()) {throw std::runtime_error("interrupted");}
    for (auto & n : nodes) {
      if (!n->running()) {throw std::runtime_error(n->name + " exited");}
    }
  }

  std::mutex mutex_;
  Outputs tracked_, managed_;
  rclcpp::Publisher<PanelDetectionArray>::SharedPtr detections_;
  rclcpp::Publisher<RefSysStatus>::SharedPtr ref_sys_;
  rclcpp::Publisher<TFMessage>::SharedPtr tf_, tf_static_;
  rclcpp::Subscription<TargetState>::SharedPtr tracked_sub_, managed_sub_;
};

// Runs a function on a thread; stops and joins it even when the run throws.
class Background
{
public:
  template<class Run, class Stop>
  Background(Run run, Stop stop)
  : stop_(stop), thread_(run) {}
  ~Background() {stop_(); thread_.join();}

private:
  std::function<void()> stop_;
  std::thread thread_;
};

struct Trace
{
  std::map<std::string, std::vector<double>> calls;  // callback -> durations, ms
  std::map<std::string, size_t> publishes;           // topic -> messages
};

Trace read_trace(const Child & node, int64_t since)
{
  std::ifstream in(node.trace);
  if (!in) {throw std::runtime_error(node.name + " wrote no callback trace");}
  Trace out;
  std::string kind, name;
  int64_t start = 0, duration = 0;
  while (in >> kind >> start >> duration && std::getline(in >> std::ws, name)) {
    if (start < since) {continue;}
    if (kind == "publish") {
      ++out.publishes[name];
    } else {
      out.calls[name].push_back(duration * 1e-6);
    }
  }
  return out;
}

std::string dropped(size_t published, size_t processed)
{
  const auto lost = static_cast<double>(published) - static_cast<double>(processed);
  return number(lost, 0) + "/" + std::to_string(published) + " (" +
         number(published ? 100 * lost / published : 0, 2) + "%)";
}

void row(
  const std::string & name, std::vector<double> ms, const std::string & drops = "",
  const std::string & cpu = "")
{
  std::sort(ms.begin(), ms.end());
  std::cout << "| " << name << " | " << ms.size();
  for (const double q : {0.50, 0.95, 0.99, 1.0}) {
    std::cout << " | " << (ms.empty() ? "-" : number(percentile(ms, q)));
  }
  std::cout << " | " << drops << " | " << cpu << " |\n";
}

int run(const Options & o)
{
  Input in = o.bag.empty() ? synthesize(o.synthetic_s) : load(o.bag);
  size_t frames = 0;
  const std::string summary = describe(in, frames);
  if (!o.save_bag.empty()) {
    save(in, o.save_bag);
    std::cout << "wrote synthetic input, " << summary << ", to " << o.save_bag << '\n';
    return 0;
  }

  // Same DDS profiles as auto.launch.py with remote DDS off: loopback only.
  const auto prefix = ament_index_cpp::get_package_prefix("thornbots_pkg");
  const std::string config = prefix + "/share/thornbots_pkg/config/";
  setenv("ROS_DOMAIN_ID", std::to_string(o.domain).c_str(), 1);
  setenv("FASTRTPS_DEFAULT_PROFILES_FILE", (config + "fastdds_local.xml").c_str(), 1);
  unsetenv("ROS_AUTOMATIC_DISCOVERY_RANGE");
  const std::map<std::string, std::string> udp{
    {"FASTRTPS_DEFAULT_PROFILES_FILE", config + "fastdds_udp_only_local.xml"},
    {"ROS_AUTOMATIC_DISCOVERY_RANGE", "SYSTEM_DEFAULT"}};

  rclcpp::init(0, nullptr);
  const auto bench = std::make_shared<Bench>();
  std::this_thread::sleep_for(1s);
  for (const auto & name : bench->get_node_names()) {
    if (name != "/chain_benchmark" && name.rfind("/_", 0) != 0) {
      throw std::runtime_error("ROS domain " + std::to_string(o.domain) + " is in use by " + name +
              "; pick an empty one with --domain");
    }
  }

  std::string scratch = (fs::temp_directory_path() / "chain_benchmark-XXXXXX").string();
  if (!mkdtemp(scratch.data())) {throw std::runtime_error("cannot create " + scratch);}
  std::map<std::string, std::string> selector_env;
  if (o.delay_ms > 0) {
    selector_env = {{"CHAIN_BENCHMARK_DELAY_TOPIC", kDetections},
      {"CHAIN_BENCHMARK_DELAY_MS", std::to_string(o.delay_ms)}};
  }
  std::vector<std::unique_ptr<Child>> nodes;
  int64_t since = 0;
  double machine_peak = 0;
  std::vector<Trace> traces;
  try {
    nodes.push_back(std::make_unique<Child>("target_selector", prefix, scratch, selector_env));
    nodes.push_back(std::make_unique<Child>("target_tracker", prefix, scratch, udp));
    nodes.push_back(std::make_unique<Child>("target_manager", prefix, scratch, udp));

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(bench);
    {
      const Background spin([&]() {executor.spin();}, [&]() {executor.cancel();});
      bench->warm_up(nodes, in.statics);
      since = steady_ns();
      std::atomic<bool> done{false};
      const Background sampler([&]() {
          std::vector<double> last;
          for (const auto & n : nodes) {last.push_back(n->cpu_seconds());}
          auto machine = MachineCpu::now();
          auto begin = Steady::now();
          while (!done) {
            std::this_thread::sleep_for(50ms);
            const double wall = std::chrono::duration<double>(Steady::now() - begin).count();
            if (wall < 1.0) {continue;}
            begin = Steady::now();
            for (size_t i = 0; i < nodes.size(); ++i) {
              const double cpu = nodes[i]->cpu_seconds();
              nodes[i]->peak_cpu = std::max(nodes[i]->peak_cpu, (cpu - last[i]) / wall);
              last[i] = cpu;
            }
            const auto next = MachineCpu::now();
            if (next.total > machine.total) {
              machine_peak = std::max(machine_peak,
                (next.busy - machine.busy) / (next.total - machine.total));
            }
            machine = next;
          }
        }, [&]() {done = true;});
      bench->replay(in, o.drop_every, nodes);
    }
    for (auto & n : nodes) {n->stop();}
    for (const auto & n : nodes) {traces.push_back(read_trace(*n, since));}
  } catch (const std::exception & e) {
    throw std::runtime_error(std::string(e.what()) + "; node logs: " + scratch);
  }

  utsname host{};
  uname(&host);
  std::string label = o.bag.empty() ? "SYNTHETIC input" : "bag " + o.bag;
  if (o.drop_every) {label += ", INJECTED drop 1 in " + std::to_string(o.drop_every);}
  if (o.delay_ms > 0) {label += ", INJECTED delay " + number(o.delay_ms, 1) + " ms";}
  std::cout << "package prefix: " << prefix << "\nhost: " << host.machine << ", " <<
    std::thread::hardware_concurrency() << " cores\ninput: " << summary <<
    "; replay at most " << number(bench->worst_late_ms) << " ms late\n";
  if (bench->worst_late_ms > 1000.0 / 60) {
    std::cout << "WARNING: replay fell over a 60 Hz frame behind and caught up in a burst; "
      "drops and tail latency include host contention\n";
  }
  std::cout << '\n';
  std::cout << "| " << label <<
    " | n | p50 ms | p95 ms | p99 ms | max ms | dropped/published | peak CPU |\n"
    "| --- | --- | --- | --- | --- | --- | --- | --- |\n";
  const std::string inputs[] = {kDetections, kRobotPanels, kTracked};
  for (size_t i = 0; i < nodes.size(); ++i) {
    auto & calls = traces[i].calls;
    const size_t sent = i ? traces[i - 1].publishes[inputs[i]] : frames;
    row(nodes[i]->name + " " + inputs[i], calls[inputs[i]],
      dropped(sent, calls[inputs[i]].size()), number(100 * nodes[i]->peak_cpu, 1) + "% of a core");
    for (const auto & [name, ms] : calls) {
      if (name != inputs[i] && name != "/parameter_events") {row(nodes[i]->name + " " + name, ms);}
    }
  }
  const auto tracked = bench->latencies(false);
  row("header stamp -> replay publish", bench->input_age_ms);
  row(std::string("header stamp -> ") + kTracked, tracked, dropped(frames, tracked.size()));
  row(std::string("header stamp -> ") + kManaged, bench->latencies(true));
  std::cout << "| whole machine |  |  |  |  |  |  | " << number(100 * machine_peak, 1) <<
    "% of all cores |\n";
  if (tracked.empty()) {
    throw std::runtime_error("no frame reached " + std::string(kTracked) +
            " (does the input's TF link odom to the camera frame?); node logs: " + scratch);
  }
  fs::remove_all(scratch);
  return 0;
}
}  // namespace

int main(int argc, char ** argv)
{
  int result = 2;
  try {
    result = run(parse(argc, argv));
  } catch (const std::exception & e) {
    std::cerr << "chain_benchmark: " << e.what() << '\n';
  }
  rclcpp::shutdown();
  return result;
}

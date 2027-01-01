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

// LD_PRELOADed: these definitions replace the ros2_tracing tracepoints rclcpp and rcl call.
// Rust nodes: rcl makes its own calls, thornbots_ros::node makes the callback ones.
// Rows: call|publish <steady ns> <duration ns> <topic, or "timer <period> ms">

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "tracetools/tracetools.h"

namespace
{
int64_t steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

struct Recorder
{
  struct Row
  {
    const void * key;
    int64_t start, duration;
    bool publish;
  };

  Recorder()
  {
    rows.reserve(1 << 16);
    if (const char * topic = std::getenv("CHAIN_BENCHMARK_DELAY_TOPIC")) {delay_topic = topic;}
    if (const char * ms = std::getenv("CHAIN_BENCHMARK_DELAY_MS")) {delay_ms = std::atof(ms);}
  }
  ~Recorder()
  {
    const char * path = std::getenv("CHAIN_BENCHMARK_TRACE");
    if (!path) {return;}
    std::ofstream out(path);
    for (const auto & r : rows) {
      const auto name = names.find(r.key);
      if (name == names.end()) {continue;}
      out << (r.publish ? "publish " : "call ") << r.start << ' ' << r.duration << ' ' <<
        name->second << '\n';
    }
  }
  void name(const void * key, const std::string & value)
  {
    const std::lock_guard<std::mutex> lock(mutex);
    names[key] = value;
  }
  void link(const void * from, const void * to)
  {
    const std::lock_guard<std::mutex> lock(mutex);
    const auto it = names.find(from);
    if (it != names.end()) {names[to] = std::string(it->second);}
  }
  void add(const Row & row)
  {
    const std::lock_guard<std::mutex> lock(mutex);
    rows.push_back(row);
  }
  bool delayed(const void * callback)
  {
    if (delay_ms <= 0) {return false;}
    const std::lock_guard<std::mutex> lock(mutex);
    const auto it = names.find(callback);
    return it != names.end() && it->second == delay_topic;
  }

  std::mutex mutex;
  std::map<const void *, std::string> names;
  std::vector<Row> rows;
  std::string delay_topic;
  double delay_ms = 0;
};

Recorder recorder;
thread_local int64_t callback_start_ns = 0;
}

extern "C"
{
// From librcl, which every node has loaded.
const char * rcl_publisher_get_topic_name(const void * publisher);

void ros_trace_rcl_subscription_init(
  const void * handle, const void *, const void *, const char * topic, const size_t)
{
  recorder.name(handle, topic);
}
void ros_trace_rclcpp_subscription_init(const void * handle, const void * subscription)
{
  recorder.link(handle, subscription);
}
void ros_trace_rclcpp_subscription_callback_added(
  const void * subscription, const void * callback)
{
  recorder.link(subscription, callback);
}
void ros_trace_rcl_timer_init(const void * handle, int64_t period)
{
  recorder.name(handle, "timer " + std::to_string(period / 1000000) + " ms");
}
void ros_trace_rclcpp_timer_callback_added(const void * handle, const void * callback)
{
  recorder.link(handle, callback);
}
// thornbots_ros passes the topic or "timer <period> ms"; rclcpp passes a C++ symbol, unused here.
void ros_trace_rclcpp_callback_register(const void * callback, const char * symbol)
{
  if (symbol[0] == '/' || !std::strncmp(symbol, "timer ", 6)) {recorder.name(callback, symbol);}
}
void ros_trace_rcl_publish(const void * handle, const void *)
{
  // Not at init: rclrs moves the publisher afterwards.
  if (const char * topic = rcl_publisher_get_topic_name(handle)) {recorder.name(handle, topic);}
  recorder.add({handle, steady_ns(), 0, true});
}
void ros_trace_callback_start(const void * callback, const bool)
{
  callback_start_ns = steady_ns();
  if (recorder.delayed(callback)) {
    std::this_thread::sleep_for(std::chrono::duration<double, std::milli>(recorder.delay_ms));
  }
}
void ros_trace_callback_end(const void * callback)
{
  recorder.add({callback, callback_start_ns, steady_ns() - callback_start_ns, false});
}
}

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

// Times every callback of an unmodified node. chain_benchmark LD_PRELOADs this
// into the nodes it starts, where it replaces the ros2_tracing tracepoints
// rclcpp and rcl already call. Without the preload a node never loads it.
// Rows are written to $CHAIN_BENCHMARK_TRACE when the node exits:
//   call|publish <steady ns> <duration ns> <topic, or "timer <period> ms">
// See README.md, "Chain benchmark".

#include <chrono>
#include <cstdint>
#include <cstdlib>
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
    const void * key;  // callback, or publisher handle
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
      if (name == names.end()) {continue;}  // services
      out << (r.publish ? "publish " : "call ") << r.start << ' ' << r.duration << ' ' <<
        name->second << '\n';
    }
  }
  void name(const void * key, const std::string & value)
  {
    const std::lock_guard<std::mutex> lock(mutex);
    names[key] = value;
  }
  // Name `to` after `from`: rcl handle -> rclcpp object -> callback.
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
}  // namespace

extern "C"
{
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
void ros_trace_rcl_publisher_init(
  const void * handle, const void *, const void *, const char * topic, const size_t)
{
  recorder.name(handle, topic);
}
void ros_trace_rcl_publish(const void * handle, const void *)
{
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
}  // extern "C"

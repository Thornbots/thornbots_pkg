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

// ROS-free core of lidar_tracker: drop scan points near saved-map obstacles,
// cluster the rest into robot-head-sized groups and track them in map with an
// alpha-beta filter; camera views label tracks. Design: README.md#lidar_tracker.

#ifndef THORNBOTS_PKG__LIDAR_TRACKER_CORE_HPP_
#define THORNBOTS_PKG__LIDAR_TRACKER_CORE_HPP_

#include <cstdint>
#include <map>
#include <optional>
#include <utility>
#include <vector>

namespace thornbots_pkg::lidar
{
// True if the lidar's heading stayed within max_rate * duration over the sweep. The
// total counts, not the peak rate: a commanded turn moves the head in small steps.
bool sweep_is_still(
  const std::vector<std::pair<double, double>> & head, double start, double end,
  double max_rate, double max_gap = 0.1);
struct Point {double x{}, y{};};
struct Grid
{
  int width{}, height{};
  double resolution{}, x{}, y{}, yaw{};
  std::vector<int8_t> cells;
  bool valid() const;
  bool obstacle(Point point, double margin) const;
};
enum class Label : uint8_t {Unchecked, Enemy, CheckedEmpty};
struct Track
{
  uint32_t id{};
  Point position, velocity;
  double stamp{}, last_return{}, width{}, label_until{}, looking_since{-1.0};
  uint32_t hits{};  // sweeps that supported this track
  Label label{Label::Unchecked};
};
struct Parameters
{
  // Our own head's section at the scan plane is 0.19-0.39 m wide, plus range noise.
  double margin{0.25}, min_width{0.10}, max_width{0.45}, cluster_gap{0.18};
  // A look turns our own blind sector over the track: 1.3 rad at 0.5 rad/s plus look_s
  // pass without returns. It coasts for coast_s, then holds still, since a spinning
  // robot's wobble reads as up to 0.5 m/s.
  double keep_s{4.0}, coast_s{0.5}, association_m{0.65};
  double min_separation_m{0.4};  // closer clusters in one sweep are one robot
  // A sweep sooner than this after the last one used is skipped: position noise over a
  // tiny step reads as a huge speed. Under half of the 89 ms lidar period.
  double min_step_s{0.04};
  // A stamp this far behind the last sweep is a restarted clock and drops every track;
  // one less far behind is only out of order.
  double restart_s{0.5};
  // A look: this long, within this bearing and range of the camera.
  double look_s{0.6}, look_half_angle{0.35}, look_range{8.0};
  double max_view_gap_s{0.25};  // views further apart than this start the look again
  double checked_keep_s{10.0};  // then a checked-empty track is worth another look
};
class Tracker
{
public:
  explicit Tracker(Parameters parameters = {})
  : parameters_(parameters) {}
  std::vector<Track> update(
    double stamp, const std::vector<std::optional<Point>> & rays, const Grid & map);
  // One camera view, at every sweep. enemy is the assigned target; without camera_active
  // (frames are arriving and show no enemy) a view cannot call a track empty.
  void camera(
    double stamp, Point origin, double yaw, std::optional<Point> enemy,
    bool camera_active = true);
  void clear();
  std::vector<Track> snapshot(double stamp) const;

private:
  bool restarted(double stamp) const {return stamp < last_stamp_ - parameters_.restart_s;}
  Parameters parameters_;
  std::vector<Track> tracks_;
  uint32_t next_id_{1};
  double last_stamp_{-1.0}, last_view_{-1.0};
};
// Which track an idle head should look at, or none. Best first: an enemy, then
// one moving or approaching, then the nearest. A choice is kept until its track
// goes away or is checked, or an enemy track appears, so the head finishes looks.
// Time spent looking adds up per track, through dropouts, hits and other looks, until
// the head leaves it alone for checked_keep_s. A track looked at for max_look_s (a
// circling robot, no camera frames) is skipped for checked_keep_s.
class LookPicker
{
public:
  std::optional<Track> pick(
    const std::vector<Track> & tracks, Point self, double now, double max_look_s);
  // Something else has the head: the time until the next pick is not spent looking.
  void pause() {paused_ = true;}
  // The camera has a target: every track is worth a full look again.
  void reset() {current_.reset(); looks_.clear();}

private:
  struct Look {double used{}, last{}, skip_until{-1.0};};
  std::optional<uint32_t> current_;
  std::map<uint32_t, Look> looks_;
  double last_now_{};
  bool paused_{};
};
}  // namespace thornbots_pkg::lidar

#endif  // THORNBOTS_PKG__LIDAR_TRACKER_CORE_HPP_

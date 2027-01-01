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

#ifndef THORNBOTS_PKG__LIDAR_TRACKER_CORE_HPP_
#define THORNBOTS_PKG__LIDAR_TRACKER_CORE_HPP_

#include <cstdint>
#include <map>
#include <optional>
#include <utility>
#include <vector>

namespace thornbots_pkg::lidar
{
// The total turn counts, not the peak rate: a commanded turn moves the head in small steps.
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
  uint32_t hits{};
  Label label{Label::Unchecked};
};
struct Parameters
{
  // m
  double margin{0.25}, min_width{0.10}, max_width{0.45}, cluster_gap{0.18};
  // s, s, m. keep_s must outlast a look, while our own blind sector hides the track.
  double keep_s{4.0}, coast_s{0.5}, association_m{0.65};
  double min_separation_m{0.4};  // m
  // s; under half the 89 ms lidar period. Over a tiny step, position noise reads as a huge speed.
  double min_step_s{0.04};
  // s; a stamp this far behind the last sweep is a restarted clock, less is only out of order.
  double restart_s{0.5};
  // s, rad, m
  double look_s{0.6}, look_half_angle{0.35}, look_range{8.0};
  double max_view_gap_s{0.25};
  double checked_keep_s{10.0};
};
class Tracker
{
public:
  explicit Tracker(Parameters parameters = {})
  : parameters_(parameters) {}
  std::vector<Track> update(
    double stamp, const std::vector<std::optional<Point>> & rays, const Grid & map);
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
class LookPicker
{
public:
  std::optional<Track> pick(
    const std::vector<Track> & tracks, Point self, double now, double max_look_s);
  void pause() {paused_ = true;}
  void reset() {current_.reset(); looks_.clear();}

private:
  struct Look {double used{}, last{}, skip_until{-1.0};};
  std::optional<uint32_t> current_;
  std::map<uint32_t, Look> looks_;
  double last_now_{};
  bool paused_{};
};
}

#endif

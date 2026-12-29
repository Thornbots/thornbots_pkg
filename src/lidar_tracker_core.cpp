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

// ROS-free lidar_tracker core; see lidar_tracker_core.hpp and
// README.md#lidar_tracker.

#include "thornbots_pkg/lidar_tracker_core.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <utility>

namespace thornbots_pkg::lidar
{
namespace
{
double distance(Point a, Point b) {return std::hypot(a.x - b.x, a.y - b.y);}
Point predict(const Track & t, double stamp, double coast_s)
{
  const double dt = std::clamp(stamp - t.stamp, 0.0, coast_s);
  return {t.position.x + t.velocity.x * dt, t.position.y + t.velocity.y * dt};
}
// A checked track outlives keep_s until its check does: our blind sector can hide it for
// the whole look and return, and a new id would be looked at again.
bool gone(const Track & t, double stamp, double keep_s)
{
  return stamp - t.last_return > keep_s &&
         !(t.label == Label::CheckedEmpty && stamp <= t.label_until);
}
void expire_check(Track & t, double stamp)
{
  if (t.label == Label::CheckedEmpty && stamp > t.label_until) {
    t.label = Label::Unchecked;
    t.looking_since = -1;
  }
}
}  // namespace
bool sweep_is_still(
  const std::vector<std::pair<double, double>> & head, double start, double end,
  double max_rate, double max_gap)
{
  if (head.size() < 2 || head.front().first > start || head.back().first < end) {return false;}
  double turned = 0, low = 0, high = 0, covered = 0;
  for (size_t i = 1; i < head.size(); ++i) {
    const auto [a, angle_a] = head[i - 1];
    const auto [b, angle_b] = head[i];
    if (b < start || a > end) {continue;}
    if (b <= a || b - a > max_gap || !std::isfinite(angle_a) || !std::isfinite(angle_b)) {
      return false;
    }
    turned += std::remainder(angle_b - angle_a, 2 * M_PI);
    low = std::min(low, turned);
    high = std::max(high, turned);
    covered += b - a;
  }
  return high - low <= max_rate * covered;
}
bool Grid::valid() const
{
  return width > 0 && height > 0 && std::isfinite(resolution) && resolution > 0 &&
         std::isfinite(x) && std::isfinite(y) && std::isfinite(yaw) &&
         cells.size() == static_cast<size_t>(width) * height;
}
bool Grid::obstacle(Point p, double margin) const
{
  const double dx = p.x - x, dy = p.y - y;
  const double gx = (std::cos(yaw) * dx + std::sin(yaw) * dy) / resolution;
  const double gy = (-std::sin(yaw) * dx + std::cos(yaw) * dy) / resolution;
  // Unmapped space is not evidence of a robot.
  if (gx < 0 || gy < 0 || gx >= width || gy >= height) {return true;}
  const int cx = static_cast<int>(gx), cy = static_cast<int>(gy);
  if (cells[cy * width + cx] < 0) {return true;}
  const int radius = static_cast<int>(std::ceil(margin / resolution)) + 1;
  for (int iy = std::max(0, cy - radius); iy <= std::min(height - 1, cy + radius); ++iy) {
    for (int ix = std::max(0, cx - radius); ix <= std::min(width - 1, cx + radius); ++ix) {
      if (cells[iy * width + ix] < 65) {continue;}
      const double ex = std::max({static_cast<double>(ix) - gx, 0.0, gx - (ix + 1)});
      const double ey = std::max({static_cast<double>(iy) - gy, 0.0, gy - (iy + 1)});
      if (std::hypot(ex, ey) * resolution <= margin) {return true;}
    }
  }
  return false;
}
void Tracker::clear() {tracks_.clear(); last_stamp_ = last_view_ = -1.0;}
std::vector<Track> Tracker::update(
  double stamp, const std::vector<std::optional<Point>> & rays, const Grid & map)
{
  if (!map.valid() || !std::isfinite(stamp)) {clear(); return {};}
  if (restarted(stamp)) {clear();}
  if (stamp - last_stamp_ < parameters_.min_step_s) {return snapshot(stamp);}
  last_stamp_ = stamp;
  std::vector<std::vector<Point>> clusters;
  std::vector<Point> cluster;
  auto finish = [&]() {
      if (!cluster.empty()) {clusters.push_back(std::move(cluster)); cluster.clear();}
    };
  for (const auto & p : rays) {
    if (!p || !std::isfinite(p->x) || !std::isfinite(p->y) ||
      map.obstacle(*p, parameters_.margin)) {finish(); continue;}
    if (!cluster.empty() && distance(cluster.back(), *p) > parameters_.cluster_gap) {finish();}
    cluster.push_back(*p);
  }
  finish();
  if (clusters.size() > 1 && rays.front() && rays.back() &&
    distance(clusters.back().back(), clusters.front().front()) <= parameters_.cluster_gap &&
    distance(*rays.front(), clusters.front().front()) < 1e-6 &&
    distance(*rays.back(), clusters.back().back()) < 1e-6)
  {
    clusters.back().insert(clusters.back().end(), clusters.front().begin(), clusters.front().end());
    clusters.erase(clusters.begin());
  }
  tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(), [&](const Track & t) {
      return gone(t, stamp, parameters_.keep_s);
    }), tracks_.end());
  struct Candidate
  {
    Point center;
    double width;
    size_t points;
  };
  std::vector<Candidate> candidates;
  for (const auto & points : clusters) {
    if (points.size() < 2) {continue;}
    // A wall-length cluster is too wide by its bounds alone; skip the pairwise width.
    const auto [left, right] = std::minmax_element(points.begin(), points.end(),
        [](const Point & a, const Point & b) {return a.x < b.x;});
    const auto [low, high] = std::minmax_element(points.begin(), points.end(),
        [](const Point & a, const Point & b) {return a.y < b.y;});
    if (std::max(right->x - left->x, high->y - low->y) > parameters_.max_width) {continue;}
    Candidate c{{}, 0, points.size()};
    for (const auto & a : points) {
      c.center.x += a.x;
      c.center.y += a.y;
      for (const auto & b : points) {
        c.width = std::max(c.width, distance(a, b));
      }
    }
    if (c.width < parameters_.min_width || c.width > parameters_.max_width) {continue;}
    c.center.x /= points.size();
    c.center.y /= points.size();
    candidates.push_back(c);
  }
  // Fragments of one robot (head and lidar arm split by a gap): keep the largest.
  std::stable_sort(candidates.begin(), candidates.end(),
    [](const Candidate & a, const Candidate & b) {return a.points > b.points;});
  std::vector<Point> kept;
  std::vector<bool> used(tracks_.size(), false);
  for (const auto & c : candidates) {
    const bool fragment = std::any_of(kept.begin(), kept.end(), [&](const Point & k) {
          return distance(k, c.center) < parameters_.min_separation_m;
      });
    if (fragment) {continue;}
    kept.push_back(c.center);
    const Point center = c.center;
    const double width = c.width;
    size_t best = tracks_.size();
    double closest = parameters_.association_m;
    for (size_t i = 0; i < tracks_.size(); ++i) {
      const double d = distance(center, predict(tracks_[i], stamp, parameters_.coast_s));
      if (!used[i] && d < closest) {closest = d; best = i;}
    }
    if (best == tracks_.size()) {
      Track t;
      t.id = next_id_++; t.position = center; t.width = width;
      t.stamp = t.last_return = stamp; t.hits = 1;
      tracks_.push_back(t); used.push_back(true);
    } else {
      auto & t = tracks_[best];
      const Point predicted = predict(t, stamp, parameters_.coast_s);
      const double dt = stamp - t.stamp;
      if (dt > parameters_.coast_s) {t.velocity = {};}  // it was held still since
      t.velocity.x += 0.2 * (center.x - predicted.x) / dt;
      t.velocity.y += 0.2 * (center.y - predicted.y) / dt;
      t.position = {predicted.x + 0.7 * (center.x - predicted.x),
        predicted.y + 0.7 * (center.y - predicted.y)};
      t.stamp = t.last_return = stamp; t.width = width; ++t.hits;
      used[best] = true;
    }
  }
  return snapshot(stamp);
}
std::vector<Track> Tracker::snapshot(double stamp) const
{
  std::vector<Track> result;
  if (restarted(stamp)) {return result;}
  for (auto t : tracks_) {
    if (gone(t, stamp, parameters_.keep_s)) {continue;}
    t.position = predict(t, stamp, parameters_.coast_s);
    if (stamp - t.stamp > parameters_.coast_s) {t.velocity = {};}
    t.stamp = stamp;
    expire_check(t, stamp);
    result.push_back(t);
  }
  return result;
}
void Tracker::camera(
  double stamp, Point origin, double yaw, std::optional<Point> enemy,
  bool camera_active)
{
  if (restarted(stamp)) {clear(); return;}
  if (stamp < last_view_ || stamp - last_view_ > parameters_.max_view_gap_s) {
    for (auto & t : tracks_) {t.looking_since = -1;}
  }
  last_view_ = stamp;
  size_t matched = tracks_.size();
  double nearest = parameters_.association_m;
  if (enemy) {
    for (size_t i = 0; i < tracks_.size(); ++i) {
      const double d = distance(predict(tracks_[i], stamp, parameters_.coast_s), *enemy);
      if (d < nearest) {nearest = d; matched = i;}
    }
  }
  for (size_t i = 0; i < tracks_.size(); ++i) {
    auto & t = tracks_[i];
    expire_check(t, stamp);
    if (i == matched) {
      t.label = Label::Enemy;
      t.looking_since = -1;
      continue;
    }
    // While a target is assigned, a second enemy in view is not reported, so
    // only an unassigned view can call a track empty.
    const Point p = predict(t, stamp, parameters_.coast_s);
    const double bearing = std::atan2(p.y - origin.y, p.x - origin.x) - yaw;
    const bool looking = camera_active && !enemy &&
      distance(p, origin) <= parameters_.look_range &&
      std::abs(std::remainder(bearing, 2 * M_PI)) < parameters_.look_half_angle;
    if (!looking) {t.looking_since = -1; continue;}
    if (t.looking_since < 0) {t.looking_since = stamp;}
    if (t.label != Label::CheckedEmpty && stamp - t.looking_since >= parameters_.look_s) {
      t.label = Label::CheckedEmpty;
      t.label_until = stamp + parameters_.checked_keep_s;
    }
  }
}
std::optional<Track> LookPicker::pick(
  const std::vector<Track> & tracks, Point self, double now, double max_look_s)
{
  constexpr uint32_t kMinHits = 3;  // one or two sweeps can be a localization glitch
  constexpr double kMovingMps = 0.3;
  const double max_range = Parameters{}.look_range;
  constexpr double kRangeHysteresis = 0.5;  // a look already begun may drift this far out
  if (now < last_now_) {reset();}
  const double elapsed = paused_ ? 0.0 : now - last_now_;
  last_now_ = now;
  paused_ = false;
  for (auto it = looks_.begin(); it != looks_.end(); ) {
    const bool done = now > it->second.skip_until &&
      now - it->second.last > Parameters{}.checked_keep_s;
    it = done ? looks_.erase(it) : std::next(it);
  }
  if (current_) {
    auto & look = looks_[*current_];
    look.used += elapsed;
    look.last = now;
    if (look.used > max_look_s) {
      look = {0.0, now, now + Parameters{}.checked_keep_s};
      current_.reset();
    }
  }
  const Track * best = nullptr;
  const Track * current = nullptr;
  std::pair<int, double> best_rank;
  for (const auto & t : tracks) {
    const double range = distance(t.position, self);
    const auto look = looks_.find(t.id);
    const bool begun = look != looks_.end();
    if (t.label == Label::CheckedEmpty || t.hits < kMinHits ||
      range > max_range + (begun ? kRangeHysteresis : 0.0) ||
      (begun && now <= look->second.skip_until)) {continue;}
    // Any speed above the gate, approaching included, beats standing still.
    const bool moving = std::hypot(t.velocity.x, t.velocity.y) >= kMovingMps;
    const std::pair<int, double> rank{t.label == Label::Enemy ? 0 : moving ? 1 : 2, range};
    if (!best || rank < best_rank) {best = &t; best_rank = rank;}
    if (current_ && t.id == *current_) {current = &t;}
  }
  if (current && (current->label == Label::Enemy || best->label != Label::Enemy)) {
    best = current;
  }
  if (!best) {current_.reset(); return std::nullopt;}
  current_ = best->id;
  looks_[best->id].last = now;
  return *best;
}
}  // namespace thornbots_pkg::lidar

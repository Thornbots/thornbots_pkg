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

#ifndef THORNBOTS_PKG__TARGET_SELECTOR_CORE_HPP_
#define THORNBOTS_PKG__TARGET_SELECTOR_CORE_HPP_

#include <cstdint>
#include <deque>
#include <optional>
#include <set>
#include <vector>

namespace thornbots_pkg
{

struct Point3
{
  double x, y, z;
};

// true blue, false red. robot_id 0 (no referee ID yet) must read as unknown: its blue bit is 0.
std::optional<bool> team_from_ref_sys(int robot_id, bool is_on_blue_team);

// Own team's class IDs: blue 0-3, red 4-7.
bool is_excluded_by_team(int class_id, std::optional<bool> is_blue_team);

double centrality_3d(double x, double y, double z, double max_angle_rad);

double compute_score(
  double confidence, double centrality, int class_id, double center_weight,
  double priority_class_bonus, const std::set<int> & priority_class_ids);

bool eligible(double confidence, int class_id, std::optional<bool> is_blue_team, double min_score);

std::vector<std::vector<int>> group_panels(const std::vector<Point3> & panels, double radius_m);

Point3 cluster_centroid(const std::vector<Point3> & panels, const std::vector<int> & indices);

struct ClusterInfo
{
  int key;
  Point3 centroid;
  double score;
};

// Majority class per robot over the last window_s, so a short misread can't move the priority bonus.
class ClassVote
{
public:
  explicit ClassVote(double window_s, double gate_radius_m = 0.6);

  struct Robot
  {
    Point3 centroid;
    std::vector<int> class_ids;
  };
  // One class per robot, in order. Ties go to the newest read.
  std::vector<int> update(const std::vector<Robot> & robots, double stamp_s);

private:
  struct Read
  {
    double stamp_s;
    int class_id;
  };
  struct Track
  {
    Point3 centroid;
    std::deque<Read> reads;
  };
  double window_s_;
  double gate_radius_m_;
  std::vector<Track> tracks_;
};

class RobotHysteresis
{
public:
  RobotHysteresis(
    double switch_margin, int switch_hold_frames, double gate_radius_m = 1.0,
    double lost_hold_s = 0.0);

  // Empty while the incumbent is unseen for less than lost_hold_s and only known other robots are in view.
  // An own-team panel there that no known robot explains means it was an ally: it is dropped at once.
  std::optional<int> update(
    const std::vector<ClusterInfo> & clusters, double stamp_s = 0.0,
    const std::vector<Point3> & own_team = {});

  uint32_t track_id() const {return track_id_;}  // 0 = no incumbent yet

private:
  void acquire(const ClusterInfo & cluster, double stamp_s);
  bool is_other(const Point3 & centroid) const;
  void remember_others(
    const std::vector<ClusterInfo> & clusters, const ClusterInfo * incumbent,
    const std::vector<Point3> & own_team, double stamp_s);
  void drop_challenger();

  double switch_margin_;
  int switch_hold_frames_;
  double gate_radius_m_;
  double lost_hold_s_;
  double last_seen_s_ = 0.0;
  uint32_t track_id_ = 0;
  std::optional<Point3> incumbent_centroid_;
  std::optional<Point3> challenger_centroid_;
  struct Seen
  {
    Point3 centroid;
    double stamp_s;
  };
  std::vector<Seen> others_;
  int challenge_streak_ = 0;
  uint32_t next_id_ = 1;
};

}

#endif

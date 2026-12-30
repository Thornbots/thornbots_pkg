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

#ifndef THORNBOTS_PKG__TARGET_SELECTOR_CORE_HPP_
#define THORNBOTS_PKG__TARGET_SELECTOR_CORE_HPP_

#include <cstdint>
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

class RobotHysteresis
{
public:
  RobotHysteresis(double switch_margin, int switch_hold_frames, double gate_radius_m = 1.0);

  std::optional<int> update(const std::vector<ClusterInfo> & clusters);

  uint32_t track_id() const {return track_id_;}  // 0 = no incumbent yet

private:
  void acquire(const ClusterInfo & cluster);
  void drop_challenger();

  double switch_margin_;
  int switch_hold_frames_;
  double gate_radius_m_;
  uint32_t track_id_ = 0;
  std::optional<Point3> incumbent_centroid_;
  std::optional<Point3> challenger_centroid_;
  int challenge_streak_ = 0;
  uint32_t next_id_ = 1;
};

}

#endif

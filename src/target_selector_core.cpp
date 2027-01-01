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

#include "thornbots_pkg/target_selector_core.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>

namespace thornbots_pkg
{

std::optional<bool> team_from_ref_sys(int robot_id, bool is_on_blue_team)
{
  if (robot_id == 0) {
    return std::nullopt;
  }
  return is_on_blue_team;
}

bool is_excluded_by_team(int class_id, std::optional<bool> is_blue_team)
{
  if (!is_blue_team) {
    return false;
  }
  if (*is_blue_team) {
    return 0 <= class_id && class_id <= 3;
  }
  return 4 <= class_id && class_id <= 7;
}

double centrality_3d(double x, double y, double z, double max_angle_rad)
{
  if (x <= 0.0 || max_angle_rad <= 0.0) {
    return 0.0;
  }
  const double angle = std::atan2(std::hypot(y, z), x);
  const double c = 1.0 - angle / max_angle_rad;
  return std::max(0.0, std::min(1.0, c));
}

double compute_score(
  double confidence, double centrality, int class_id, double center_weight,
  double priority_class_bonus, const std::set<int> & priority_class_ids)
{
  double score = confidence + center_weight * centrality;
  if (priority_class_ids.count(class_id)) {
    score += priority_class_bonus;
  }
  return score;
}

bool eligible(double confidence, int class_id, std::optional<bool> is_blue_team, double min_score)
{
  if (is_excluded_by_team(class_id, is_blue_team)) {
    return false;
  }
  return confidence >= min_score;
}

std::vector<std::vector<int>> group_panels(const std::vector<Point3> & panels, double radius_m)
{
  const int n = static_cast<int>(panels.size());
  std::vector<int> parent(n);
  std::iota(parent.begin(), parent.end(), 0);
  auto find = [&parent](int i) {
      while (parent[i] != i) {
        parent[i] = parent[parent[i]];
        i = parent[i];
      }
      return i;
    };
  for (int i = 0; i < n; ++i) {
    for (int j = i + 1; j < n; ++j) {
      const double dx = panels[i].x - panels[j].x;
      const double dy = panels[i].y - panels[j].y;
      const double dz = panels[i].z - panels[j].z;
      if (std::sqrt(dx * dx + dy * dy + dz * dz) <= radius_m) {
        const int ri = find(i), rj = find(j);
        if (ri != rj) {
          parent[ri] = rj;
        }
      }
    }
  }
  std::vector<std::vector<int>> clusters;
  std::map<int, size_t> slot;
  for (int i = 0; i < n; ++i) {
    const int root = find(i);
    auto it = slot.find(root);
    if (it == slot.end()) {
      it = slot.emplace(root, clusters.size()).first;
      clusters.emplace_back();
    }
    clusters[it->second].push_back(i);
  }
  return clusters;
}

Point3 cluster_centroid(const std::vector<Point3> & panels, const std::vector<int> & indices)
{
  Point3 sum{0.0, 0.0, 0.0};
  for (int i : indices) {
    sum.x += panels[i].x;
    sum.y += panels[i].y;
    sum.z += panels[i].z;
  }
  const double n = static_cast<double>(indices.size());
  return {sum.x / n, sum.y / n, sum.z / n};
}

namespace
{
constexpr double kSameRobotM = 0.6;

double distance(const Point3 & a, const Point3 & b)
{
  return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

const ClusterInfo * nearest(const std::vector<ClusterInfo> & clusters, const Point3 & point)
{
  return &*std::min_element(
    clusters.begin(), clusters.end(), [&point](const ClusterInfo & a, const ClusterInfo & b) {
      return distance(a.centroid, point) < distance(b.centroid, point);
    });
}
}

ClassVote::ClassVote(double window_s, double gate_radius_m)
: window_s_(window_s), gate_radius_m_(gate_radius_m) {}

std::vector<int> ClassVote::update(const std::vector<Robot> & robots, double stamp_s)
{
  for (auto & track : tracks_) {
    auto & reads = track.reads;
    reads.erase(
      std::remove_if(
        reads.begin(), reads.end(), [&](const Read & read) {
          const double age = stamp_s - read.stamp_s;
          return age <= 0.0 || age > window_s_;
        }), reads.end());
  }
  tracks_.erase(
    std::remove_if(
      tracks_.begin(), tracks_.end(), [](const Track & track) {return track.reads.empty();}),
    tracks_.end());

  std::vector<int> voted;
  std::vector<bool> used(tracks_.size(), false);
  for (const auto & robot : robots) {
    size_t match = tracks_.size();
    double nearest_m = gate_radius_m_;
    for (size_t i = 0; i < used.size(); ++i) {
      const double d = distance(tracks_[i].centroid, robot.centroid);
      if (!used[i] && d <= nearest_m) {
        match = i;
        nearest_m = d;
      }
    }
    if (match == tracks_.size()) {
      tracks_.push_back({});
    } else {
      used[match] = true;
    }
    auto & track = tracks_[match];
    track.centroid = robot.centroid;
    for (int class_id : robot.class_ids) {
      track.reads.push_back({stamp_s, class_id});
    }
    std::map<int, int> counts;
    for (const auto & read : track.reads) {
      ++counts[read.class_id];
    }
    int best = track.reads.back().class_id;
    for (auto read = track.reads.rbegin(); read != track.reads.rend(); ++read) {
      if (counts[read->class_id] > counts[best]) {
        best = read->class_id;
      }
    }
    voted.push_back(best);
  }
  return voted;
}

RobotHysteresis::RobotHysteresis(
  double switch_margin, int switch_hold_frames, double gate_radius_m, double lost_hold_s)
: switch_margin_(switch_margin), switch_hold_frames_(switch_hold_frames),
  gate_radius_m_(gate_radius_m), lost_hold_s_(lost_hold_s) {}

std::optional<int> RobotHysteresis::update(
  const std::vector<ClusterInfo> & clusters, double stamp_s, const std::vector<Point3> & own_team)
{
  others_.erase(
    std::remove_if(
      others_.begin(), others_.end(), [&](const Seen & other) {
        const double age = stamp_s - other.stamp_s;
        return age < 0.0 || age >= lost_hold_s_;
      }), others_.end());
  const auto at_incumbent = [&](const Point3 & p) {
      return distance(p, *incumbent_centroid_) <= kSameRobotM;
    };
  if (incumbent_centroid_ && std::any_of(
      own_team.begin(), own_team.end(),
      [&](const Point3 & p) {return at_incumbent(p) && !is_other(p);}) &&
    std::none_of(
      clusters.begin(), clusters.end(),
      [&](const ClusterInfo & c) {return at_incumbent(c.centroid);}))
  {
    incumbent_centroid_.reset();
  }
  if (clusters.empty()) {
    drop_challenger();  // its frames must be consecutive
    if (incumbent_centroid_) {
      remember_others(clusters, nullptr, own_team, stamp_s);
    }
    return std::nullopt;
  }
  const ClusterInfo * best = &clusters[0];
  for (const auto & c : clusters) {
    if (c.score > best->score) {
      best = &c;
    }
  }

  const ClusterInfo * match = nullptr;
  const ClusterInfo * best_unknown = nullptr;
  for (const auto & c : clusters) {
    if (!incumbent_centroid_ || is_other(c.centroid)) {continue;}
    if (!best_unknown || c.score > best_unknown->score) {
      best_unknown = &c;
    }
    const double d = distance(c.centroid, *incumbent_centroid_);
    if (d <= gate_radius_m_ && (!match || d < distance(match->centroid, *incumbent_centroid_))) {
      match = &c;
    }
  }
  if (!match) {
    const double unseen_s = stamp_s - last_seen_s_;
    if (incumbent_centroid_ && unseen_s > 0.0 && unseen_s < lost_hold_s_) {
      if (!best_unknown) {
        drop_challenger();
        remember_others(clusters, nullptr, own_team, stamp_s);
        return std::nullopt;
      }
      best = best_unknown;
    }
    acquire(*best, stamp_s);
    remember_others(clusters, best, own_team, stamp_s);
    return best->key;
  }
  last_seen_s_ = stamp_s;

  if (best != match && best->score > match->score &&
    best->score >= match->score + switch_margin_)
  {
    // Keys are per-frame panel indices, so the challenger is followed by position.
    const bool same = challenger_centroid_ &&
      nearest(clusters, *challenger_centroid_) == best &&
      distance(best->centroid, *challenger_centroid_) <= gate_radius_m_;
    challenge_streak_ = same ? challenge_streak_ + 1 : 1;
    challenger_centroid_ = best->centroid;
    if (challenge_streak_ >= switch_hold_frames_) {
      acquire(*best, stamp_s);
      others_.clear();
      remember_others(clusters, best, own_team, stamp_s);
      return best->key;
    }
  } else {
    drop_challenger();
  }

  incumbent_centroid_ = match->centroid;
  remember_others(clusters, match, own_team, stamp_s);
  return match->key;
}

bool RobotHysteresis::is_other(const Point3 & centroid) const
{
  const double to_incumbent_m = distance(centroid, *incumbent_centroid_);
  return std::any_of(
    others_.begin(), others_.end(), [&](const Seen & other) {
      const double d = distance(centroid, other.centroid);
      return d <= gate_radius_m_ && d < to_incumbent_m;
    });
}

void RobotHysteresis::remember_others(
  const std::vector<ClusterInfo> & clusters, const ClusterInfo * incumbent,
  const std::vector<Point3> & own_team, double stamp_s)
{
  std::vector<Seen> seen;
  for (const auto & c : clusters) {
    if (&c != incumbent) {
      seen.push_back({c.centroid, stamp_s});
    }
  }
  for (const auto & panel : own_team) {
    if (distance(panel, *incumbent_centroid_) > kSameRobotM) {
      seen.push_back({panel, stamp_s});
    }
  }
  const size_t current = seen.size();
  for (const auto & old : others_) {
    const bool replaced = std::any_of(
      seen.begin(), seen.begin() + current, [&](const Seen & now) {
        return distance(now.centroid, old.centroid) <= gate_radius_m_;
      });
    if (!replaced && distance(old.centroid, *incumbent_centroid_) > kSameRobotM) {
      seen.push_back(old);
    }
  }
  others_ = seen;
}

void RobotHysteresis::acquire(const ClusterInfo & cluster, double stamp_s)
{
  last_seen_s_ = stamp_s;
  track_id_ = next_id_++;
  drop_challenger();
  incumbent_centroid_ = cluster.centroid;
}

void RobotHysteresis::drop_challenger()
{
  challenge_streak_ = 0;
  challenger_centroid_.reset();
}

}

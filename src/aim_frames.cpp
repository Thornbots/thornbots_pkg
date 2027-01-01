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
#include "thornbots_pkg/aim_frames.hpp"

namespace thornbots_pkg
{

void AimFrames::add_raw(double stamp, const Eigen::Isometry3d & pose)
{
  // A >1 m step is a discontinuity: never interpolate across it.
  if (!raw_.empty() && (stamp < raw_.back().first ||
    (pose.translation() - raw_.back().second.translation()).norm() > 1.0))
  {
    raw_.clear();
    pending_.clear();
  }
  if (!raw_.empty() && stamp == raw_.back().first) {
    raw_.back().second = pose;
  } else {
    raw_.emplace_back(stamp, pose);
  }
  while (raw_.size() > 2 && raw_[1].first < stamp - 5.0) {
    raw_.pop_front();
  }
}

bool AimFrames::too_old(double stamp) const
{
  return !raw_.empty() && stamp < raw_.front().first;
}

std::optional<Eigen::Isometry3d> AimFrames::navigation_to_aim(
  double stamp, const Eigen::Isometry3d & navigation_pose) const
{
  if (raw_.empty() || too_old(stamp) || stamp > raw_.back().first) {
    return std::nullopt;
  }
  for (std::size_t i = 0; i < raw_.size(); ++i) {
    if (stamp == raw_[i].first) {
      auto correction = Eigen::Isometry3d::Identity();
      correction.translation() = navigation_pose.translation() - raw_[i].second.translation();
      return correction;
    }
    if (raw_[i].first > stamp) {
      const auto & before = raw_[i - 1];
      const auto & after = raw_[i];
      const double fraction = (stamp - before.first) / (after.first - before.first);
      Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
      pose.translation() = before.second.translation() * (1.0 - fraction) +
        after.second.translation() * fraction;
      auto correction = Eigen::Isometry3d::Identity();
      correction.translation() = navigation_pose.translation() - pose.translation();
      return correction;
    }
  }
  return std::nullopt;
}

void AimFrames::add_navigation(int64_t stamp_ns, const Eigen::Isometry3d & pose)
{
  // Clock reset: a late old-epoch sample would block the queue.
  if (!pending_.empty() && stamp_ns < pending_.back().first) {
    pending_.clear();
  }
  pending_.emplace_back(stamp_ns, pose);
  if (pending_.size() > 100) {
    pending_.pop_front();
  }
}

std::vector<std::pair<int64_t, Eigen::Isometry3d>> AimFrames::take_navigation()
{
  std::vector<std::pair<int64_t, Eigen::Isometry3d>> out;
  while (!pending_.empty()) {
    const auto & sample = pending_.front();
    const double stamp = sample.first * 1e-9;
    if (too_old(stamp)) {
      pending_.pop_front();
      continue;
    }
    const auto correction = navigation_to_aim(stamp, sample.second);
    if (!correction) {
      break;
    }
    out.emplace_back(sample.first, *correction);
    pending_.pop_front();
  }
  return out;
}

}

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

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <optional>
#include <set>
#include <vector>

#include "thornbots_pkg/target_selector_core.hpp"

namespace tp = thornbots_pkg;
using tp::ClusterInfo;
using tp::Point3;
using tp::RobotHysteresis;

namespace
{
const std::set<int> PRIORITY{2, 6};
const double MAX45 = 45.0 * M_PI / 180.0;

std::vector<int> sorted(std::vector<int> v)
{
  std::sort(v.begin(), v.end());
  return v;
}
}

TEST(TeamFromRefSys, UnknownWithoutRobotIdEvenIfBlueBitReadsRed)
{
  EXPECT_FALSE(tp::team_from_ref_sys(0, false).has_value());
  EXPECT_FALSE(tp::team_from_ref_sys(0, true).has_value());
}

TEST(TeamFromRefSys, FromBlueBitOnceRobotIdIsSet)
{
  EXPECT_EQ(tp::team_from_ref_sys(7, true), std::optional<bool>(true));
  EXPECT_EQ(tp::team_from_ref_sys(7, false), std::optional<bool>(false));
}

TEST(TeamFilter, UnknownPassesEverything)
{
  EXPECT_FALSE(tp::is_excluded_by_team(0, std::nullopt));
  EXPECT_FALSE(tp::is_excluded_by_team(7, std::nullopt));
}

TEST(TeamFilter, BlueExcludes0To3)
{
  for (int cid = 0; cid < 4; ++cid) {
    EXPECT_TRUE(tp::is_excluded_by_team(cid, true));
  }
  for (int cid = 4; cid < 8; ++cid) {
    EXPECT_FALSE(tp::is_excluded_by_team(cid, true));
  }
}

TEST(TeamFilter, RedExcludes4To7)
{
  for (int cid = 0; cid < 4; ++cid) {
    EXPECT_FALSE(tp::is_excluded_by_team(cid, false));
  }
  for (int cid = 4; cid < 8; ++cid) {
    EXPECT_TRUE(tp::is_excluded_by_team(cid, false));
  }
}

TEST(Centrality, BoresightIsOne)
{
  EXPECT_EQ(tp::centrality_3d(2.0, 0.0, 0.0, MAX45), 1.0);
}

TEST(Centrality, BehindCameraIsZero)
{
  EXPECT_EQ(tp::centrality_3d(-1.0, 0.0, 0.0, MAX45), 0.0);
  EXPECT_EQ(tp::centrality_3d(0.0, 0.0, 0.0, MAX45), 0.0);
}

TEST(Centrality, ClampedAtMaxAngle)
{
  const double x = 1.0;
  const double y = x * std::tan(MAX45);
  EXPECT_LT(std::abs(tp::centrality_3d(x, y, 0.0, MAX45)), 1e-9);
  EXPECT_EQ(tp::centrality_3d(x, x * std::tan(MAX45 * 2.0), 0.0, MAX45), 0.0);
}

TEST(Centrality, MonotonicInAngle)
{
  const double c_near = tp::centrality_3d(2.0, 0.2, 0.0, MAX45);
  const double c_far = tp::centrality_3d(2.0, 1.0, 0.0, MAX45);
  EXPECT_GT(c_far, 0.0);
  EXPECT_LT(c_far, c_near);
  EXPECT_LT(c_near, 1.0);
}

TEST(ComputeScore, AdditiveNotMultiplicative)
{
  const double base = tp::compute_score(0.8, 0.5, 0, 1.0, 0.5, PRIORITY);
  const double with_bonus = tp::compute_score(0.8, 0.5, 2, 1.0, 0.5, PRIORITY);
  EXPECT_EQ(with_bonus, base + 0.5);
  EXPECT_EQ(base, 0.8 + 1.0 * 0.5);
}

TEST(ComputeScore, CenterWeightScalesOnlyTheCentralityTerm)
{
  const double s = tp::compute_score(0.8, 0.5, 0, 0.3, 0.5, PRIORITY);
  EXPECT_DOUBLE_EQ(s, 0.8 + 0.3 * 0.5);
  const double s_zero = tp::compute_score(0.8, 0.5, 0, 0.0, 0.5, PRIORITY);
  EXPECT_DOUBLE_EQ(s_zero, 0.8);
  const double s_bonus = tp::compute_score(0.8, 0.5, 2, 0.3, 0.5, PRIORITY);
  EXPECT_DOUBLE_EQ(s_bonus, s + 0.5);
}

TEST(ComputeScore, PriorityBonusOnlyForListedClasses)
{
  EXPECT_EQ(tp::compute_score(0.5, 0.5, 3, 1.0, 0.5, PRIORITY), 1.0);
}

TEST(Eligible, MinScoreGatesOnRawConfidenceNotComposite)
{
  EXPECT_FALSE(tp::eligible(0.1, 2, std::nullopt, 0.5));
  EXPECT_TRUE(tp::eligible(0.6, 2, std::nullopt, 0.5));
}

TEST(Eligible, RespectsTeamExclusionEvenAboveMinScore)
{
  EXPECT_FALSE(tp::eligible(0.99, 1, true, 0.0));
  EXPECT_TRUE(tp::eligible(0.99, 5, true, 0.0));
}

TEST(GroupPanels, SingleRobotFourPanelsOneCluster)
{
  const std::vector<Point3> panels = {
    {2.0, 0.0, 0.0}, {1.7, 0.24, 0.0}, {1.4, 0.0, 0.0}, {1.7, -0.24, 0.0}};
  const auto clusters = tp::group_panels(panels, 0.4);
  ASSERT_EQ(clusters.size(), 1u);
  EXPECT_EQ(sorted(clusters[0]), (std::vector<int>{0, 1, 2, 3}));
}

TEST(GroupPanels, TwoFarApartRobotsStaySeparate)
{
  const std::vector<Point3> panels = {{2.0, 0.0, 0.0}, {2.0, 3.0, 0.0}};
  EXPECT_EQ(tp::group_panels(panels, 0.4).size(), 2u);
}

TEST(GroupPanels, LinksAtExactlyTheRadiusAndNotBeyond)
{
  // 3-4-5 scaled by 0.08 is exactly 0.4 in binary, so this pins the <= comparison.
  const std::vector<Point3> at_radius = {{0.0, 0.0, 0.0}, {0.24, 0.32, 0.0}};
  EXPECT_EQ(tp::group_panels(at_radius, 0.4).size(), 1u);

  const std::vector<Point3> beyond = {{0.0, 0.0, 0.0}, {0.25, 0.33, 0.0}};
  EXPECT_EQ(tp::group_panels(beyond, 0.4).size(), 2u);
}

TEST(GroupPanels, MergesTwoRobotsWithCloseNearestPanels)
{
  // Known cost of single linkage: two robots 0.3 m apart merge.
  std::vector<Point3> a_and_b = {
    {2.0, 0.0, 0.0}, {1.7, 0.24, 0.0}, {2.3, 0.0, 0.0}, {2.6, 0.24, 0.0}};
  auto clusters = tp::group_panels(a_and_b, 0.4);
  ASSERT_EQ(clusters.size(), 1u);
  EXPECT_EQ(sorted(clusters[0]), (std::vector<int>{0, 1, 2, 3}));

  std::vector<Point3> b_far = {
    {2.0, 0.0, 0.0}, {1.7, 0.24, 0.0}, {2.5, 0.0, 0.0}, {2.8, 0.24, 0.0}};
  EXPECT_EQ(tp::group_panels(b_far, 0.4).size(), 2u);
}

TEST(ClusterCentroid, IsMeanPosition)
{
  const std::vector<Point3> panels = {{0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}};
  const Point3 c = tp::cluster_centroid(panels, {0, 1});
  EXPECT_EQ(c.x, 1.0);
  EXPECT_EQ(c.y, 0.0);
  EXPECT_EQ(c.z, 0.0);
}

namespace
{
constexpr int A = 1, B = 2, C = 3;
}

TEST(Hysteresis, AcquiresImmediatelyWithNoIncumbent)
{
  RobotHysteresis h(0.3, 3);
  const auto winner = h.update({{A, {2.0, 0.0, 0.0}, 1.0}});
  EXPECT_EQ(winner, std::optional<int>(A));
  EXPECT_EQ(h.track_id(), 1u);
}

TEST(Hysteresis, HoldsIncumbentBelowSwitchMargin)
{
  RobotHysteresis h(0.3, 2);
  h.update({{A, {2.0, 0.0, 0.0}, 1.0}});
  const auto first_id = h.track_id();
  std::optional<int> winner;
  for (int i = 0; i < 5; ++i) {
    winner = h.update({{A, {2.0, 0.0, 0.0}, 1.0}, {B, {2.0, 5.0, 0.0}, 1.1}});
  }
  EXPECT_EQ(winner, std::optional<int>(A));
  EXPECT_EQ(h.track_id(), first_id);
}

TEST(Hysteresis, SwitchesAfterSustainedStrongerChallenger)
{
  RobotHysteresis h(0.3, 3);
  h.update({{A, {2.0, 0.0, 0.0}, 1.0}});
  const auto first_id = h.track_id();
  std::optional<int> winner;
  for (int i = 0; i < 3; ++i) {
    winner = h.update({{A, {2.0, 0.0, 0.0}, 1.0}, {B, {2.0, 5.0, 0.0}, 2.0}});
  }
  EXPECT_EQ(winner, std::optional<int>(B));
  EXPECT_EQ(h.track_id(), first_id + 1);
}

TEST(Hysteresis, StreakResetsWhenChallengerMarginLapses)
{
  RobotHysteresis h(0.3, 3);
  h.update({{A, {2.0, 0.0, 0.0}, 1.0}});
  const auto first_id = h.track_id();
  auto frame = [&h](double challenger_score) {
      return h.update({{A, {2.0, 0.0, 0.0}, 1.0}, {B, {2.0, 5.0, 0.0}, challenger_score}});
    };
  EXPECT_EQ(frame(2.0), std::optional<int>(A));
  EXPECT_EQ(frame(1.1), std::optional<int>(A));
  EXPECT_EQ(frame(2.0), std::optional<int>(A));
  EXPECT_EQ(frame(2.0), std::optional<int>(A));
  EXPECT_EQ(h.track_id(), first_id);
  EXPECT_EQ(frame(2.0), std::optional<int>(B));
  EXPECT_EQ(h.track_id(), first_id + 1);
}

TEST(Hysteresis, AlternatingChallengersNeverSwitch)
{
  for (const double separation : {5.0, 0.8}) {
    RobotHysteresis h(0.3, 5);
    h.update({{A, {2.0, 0.0, 0.0}, 1.0}});
    const auto first_id = h.track_id();
    for (int i = 0; i < 20; ++i) {
      const bool b_wins = i % 2 == 0;
      EXPECT_EQ(
        h.update({{A, {2.0, 0.0, 0.0}, 1.0}, {B, {2.0, 5.0, 0.0}, b_wins ? 2.0 : 1.5},
            {C, {2.0, 5.0 + separation, 0.0}, b_wins ? 1.5 : 2.0}}),
        std::optional<int>(A));
    }
    EXPECT_EQ(h.track_id(), first_id);
  }
}

TEST(Hysteresis, SteadyMovingChallengerSwitchesOnceWhileKeysChange)
{
  RobotHysteresis h(0.3, 5);
  h.update({{A, {2.0, 0.0, 0.0}, 1.0}});
  const auto first_id = h.track_id();
  for (int i = 0; i < 12; ++i) {
    const int b_key = i % 2 == 0 ? B : C;
    const double y = 5.0 + 0.1 * i;
    const auto winner = h.update({{A, {2.0, 0.0, 0.0}, 1.0}, {b_key, {2.0, y, 0.0}, 2.0}});
    EXPECT_EQ(winner, std::optional<int>(i < 4 ? A : b_key)) << i;
  }
  EXPECT_EQ(h.track_id(), first_id + 1);
}

TEST(Hysteresis, ChallengerDisappearingRestartsItsCount)
{
  const ClusterInfo incumbent{A, {2.0, 0.0, 0.0}, 1.0};
  const ClusterInfo challenger{B, {2.0, 5.0, 0.0}, 2.0};
  for (const auto & gap : {std::vector<ClusterInfo>{incumbent}, std::vector<ClusterInfo>{}}) {
    RobotHysteresis h(0.3, 3);
    h.update({incumbent});
    const auto first_id = h.track_id();
    h.update({incumbent, challenger});
    h.update({incumbent, challenger});
    h.update(gap);
    h.update({incumbent, challenger});
    EXPECT_EQ(h.update({incumbent, challenger}), std::optional<int>(A));
    EXPECT_EQ(h.track_id(), first_id);
    EXPECT_EQ(h.update({incumbent, challenger}), std::optional<int>(B));
    EXPECT_EQ(h.track_id(), first_id + 1);
  }
}

TEST(Hysteresis, ReacquiresWhenIncumbentLost)
{
  RobotHysteresis h(0.3, 3, 1.0);
  h.update({{A, {2.0, 0.0, 0.0}, 1.0}});
  const auto first_id = h.track_id();
  const auto winner = h.update({{C, {2.0, 10.0, 0.0}, 0.5}});
  EXPECT_EQ(winner, std::optional<int>(C));
  EXPECT_EQ(h.track_id(), first_id + 1);
}

TEST(Hysteresis, EmptyClustersReturnsNone)
{
  RobotHysteresis h(0.3, 3);
  EXPECT_FALSE(h.update({}).has_value());
}

TEST(Hysteresis, FiveMissedFramesPreserveRobotIdentityWithinGate)
{
  RobotHysteresis h(0.3, 3, 1.0);
  h.update({{A, {2.0, 0.0, 0.0}, 0.8}});
  const auto id = h.track_id();
  for (int frame = 0; frame < 5; ++frame) {
    EXPECT_FALSE(h.update({}).has_value());
    EXPECT_EQ(h.track_id(), id);
  }
  EXPECT_EQ(h.update({{B, {2.2, 0.0, 0.0}, 0.8}}), std::optional<int>(B));
  EXPECT_EQ(h.track_id(), id);
}

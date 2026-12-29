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

// Unit tests for the ROS-free lidar_tracker core.

#include "thornbots_pkg/lidar_tracker_core.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>
#include "gtest/gtest.h"

using thornbots_pkg::lidar::Grid;
using thornbots_pkg::lidar::Label;
using thornbots_pkg::lidar::Point;
using thornbots_pkg::lidar::Tracker;
namespace
{
Grid field()
{
  Grid map;
  map.width = map.height = 100; map.resolution = 0.1;
  map.cells.resize(10000, 0);
  return map;
}
std::vector<std::optional<Point>> head(double x, double y = 2)
{
  return {Point{x, y - 0.1}, Point{x, y}, Point{x, y + 0.1}, std::nullopt};
}
// An unassigned camera at (0, 2) facing +x, viewed at every sweep of a real lidar.
void look(Tracker & tracker, double from, double to, bool camera_active = true)
{
  for (int i = 0; from + i * 0.1 < to + 0.01; ++i) {
    tracker.camera(from + i * 0.1, {0, 2}, 0, std::nullopt, camera_active);
  }
}
}  // namespace
TEST(LidarTracker, MapAndCellExtent)
{
  auto map = field(); map.cells[20 * 100 + 20] = 100;
  EXPECT_TRUE(map.obstacle({2.34, 2.05}, 0.25));
  EXPECT_FALSE(map.obstacle({2.36, 2.05}, 0.25));
  map.yaw = M_PI / 2; map.x = 5;
  EXPECT_TRUE(map.obstacle({2.95, 2.34}, 0.25));
  EXPECT_TRUE(map.obstacle({11, 11}, 0.25));
  EXPECT_TRUE(Tracker().update(0, head(3), {}).empty());
  map.yaw = std::nan("");  // an all-zero origin quaternion
  EXPECT_FALSE(map.valid());
}
TEST(LidarTracker, MarginRejectsNearWallButKeepsRobot)
{
  auto map = field();
  for (int y = 0; y < 100; ++y) {map.cells[y * 100 + 20] = 100;}
  EXPECT_TRUE(Tracker().update(0, head(2.3), map).empty());
  EXPECT_EQ(Tracker().update(0, head(2.5), map).size(), 1U);
  thornbots_pkg::lidar::Parameters parameters; parameters.margin = 0.4;
  EXPECT_TRUE(Tracker(parameters).update(0, head(2.49), map).empty());
}
TEST(LidarTracker, VelocityDropoutsAndExpiry)
{
  Tracker tracker; auto map = field();
  uint32_t id = 0;
  for (int i = 0; i < 30; ++i) {
    const auto tracks = tracker.update(i * 0.1, head(3 + i * 0.05), map);
    ASSERT_EQ(tracks.size(), 1U);
    if (i == 0) {id = tracks[0].id;}
    EXPECT_EQ(tracks[0].hits, static_cast<uint32_t>(i + 1));
    EXPECT_EQ(tracks[0].id, id);
    if (i == 29) {EXPECT_NEAR(tracks[0].velocity.x, 0.5, 0.02);}
  }
  auto tracks = tracker.update(3.3, {}, map);
  ASSERT_EQ(tracks.size(), 1U); EXPECT_NEAR(tracks[0].position.x, 4.65, 0.03);
  // Coasting stops 0.5 s after the last return; the track then holds still.
  tracks = tracker.update(3.9, {}, map);
  ASSERT_EQ(tracks.size(), 1U); EXPECT_NEAR(tracks[0].position.x, 4.70, 0.03);
  EXPECT_DOUBLE_EQ(tracks[0].velocity.x, 0.0);
  EXPECT_DOUBLE_EQ(tracks[0].last_return, 2.9);
  EXPECT_EQ(tracker.snapshot(6.8).size(), 1U);
  EXPECT_TRUE(tracker.snapshot(7.0).empty());  // skipped sweeps still expire tracks
  EXPECT_TRUE(tracker.update(7.0, {}, map).empty());
}
TEST(LidarTracker, ACompletedLookChecksATrackAndTheCheckExpires)
{
  Tracker tracker; auto map = field();
  const Point camera{0, 2};
  for (int i = 0; i <= 110; ++i) {
    const double t = i * 0.1;
    tracker.update(t, head(3), map);
    tracker.camera(t, camera, i <= 7 ? 0.3 : M_PI, std::nullopt);
    const auto label = tracker.snapshot(t)[0].label;
    if (i <= 5) {EXPECT_EQ(label, Label::Unchecked) << t;}
    if (i >= 7 && i <= 105) {EXPECT_EQ(label, Label::CheckedEmpty) << t;}
    if (i >= 108) {EXPECT_EQ(label, Label::Unchecked) << t;}
  }
}
TEST(LidarTracker, ALookThroughTheBlindSectorStillChecksTheTrack)
{
  Tracker tracker; auto map = field();
  tracker.update(0, head(3), map);
  // The head turns 1.66 rad at 0.5 rad/s; its blind sector hides the track throughout.
  for (int i = 1; i <= 38; ++i) {
    tracker.update(i * 0.1, {}, map);
    tracker.camera(i * 0.1, {0, 2}, std::min(0.0, -1.66 + i * 0.05), std::nullopt);
  }
  ASSERT_EQ(tracker.snapshot(3.8).size(), 1U);
  EXPECT_EQ(tracker.snapshot(3.8)[0].label, Label::CheckedEmpty);
}
TEST(LidarTracker, ACheckOutlivesTheBlindSectorOnTheWayBack)
{
  Tracker tracker; auto map = field();
  const auto id = tracker.update(0, head(3), map)[0].id;
  look(tracker, 0, 0.7);
  // Hidden for longer than keep_s, then seen again: not worth another look yet.
  for (int i = 8; i <= 60; ++i) {tracker.update(i * 0.1, {}, map);}
  const auto tracks = tracker.update(6.1, head(3), map);
  ASSERT_EQ(tracks.size(), 1U);
  EXPECT_EQ(tracks[0].id, id);
  EXPECT_EQ(tracks[0].label, Label::CheckedEmpty);
  // Never seen again: gone with the check.
  EXPECT_EQ(tracker.snapshot(10.6).size(), 1U);
  EXPECT_TRUE(tracker.snapshot(10.8).empty());
}
TEST(LidarTracker, ALookNeedsBearingAndRange)
{
  auto map = field();
  Tracker aside, far;
  for (int i = 0; i < 10; ++i) {
    aside.update(i * 0.1, head(3), map);
    aside.camera(i * 0.1, {0, 2}, 0.4, std::nullopt);
    far.update(i * 0.1, head(9), map);
    far.camera(i * 0.1, {0, 2}, 0, std::nullopt);
  }
  EXPECT_EQ(aside.snapshot(0.9)[0].label, Label::Unchecked);
  EXPECT_EQ(far.snapshot(0.9)[0].label, Label::Unchecked);
}
TEST(LidarTracker, EnemyLabelLastsUntilALookFindsNone)
{
  Tracker tracker; auto map = field();
  tracker.update(0, head(3), map);
  tracker.camera(0, {0, 2}, 0, Point{3.1, 2});
  for (int i = 1; i <= 80; ++i) {
    tracker.update(i * 0.1, head(3), map);
    tracker.camera(i * 0.1, {0, 2}, M_PI, std::nullopt);
  }
  EXPECT_EQ(tracker.snapshot(8)[0].label, Label::Enemy);
  look(tracker, 8.1, 8.8);
  EXPECT_EQ(tracker.snapshot(8.8)[0].label, Label::CheckedEmpty);
}
TEST(LidarTracker, AnAssignedTargetDoesNotMarkItsNeighboursEmpty)
{
  Tracker tracker; auto map = field();
  auto rays = head(3); const auto other = head(4);
  rays.insert(rays.end(), other.begin(), other.end());
  for (int i = 0; i < 20; ++i) {
    tracker.update(i * 0.1, rays, map);
    tracker.camera(i * 0.1, {0, 2}, 0, Point{3, 2});
  }
  const auto tracks = tracker.snapshot(1.9);
  ASSERT_EQ(tracks.size(), 2U);
  EXPECT_EQ(tracks[0].label, Label::Enemy);
  EXPECT_EQ(tracks[1].label, Label::Unchecked);
}
TEST(LidarTracker, OnlyAnUnbrokenLookChecksATrack)
{
  Tracker tracker; auto map = field();
  tracker.update(0, head(3), map);
  // Two glances 0.7 s apart are not a look, nor are two 0.4 s looks with a gap.
  tracker.camera(0, {0, 2}, 0, std::nullopt);
  tracker.camera(0.7, {0, 2}, 0, std::nullopt);
  EXPECT_EQ(tracker.snapshot(0.7)[0].label, Label::Unchecked);
  look(tracker, 0.8, 1.2);
  look(tracker, 1.6, 2.0);
  EXPECT_EQ(tracker.snapshot(2.0)[0].label, Label::Unchecked);
  look(tracker, 2.1, 2.3);
  EXPECT_EQ(tracker.snapshot(2.3)[0].label, Label::CheckedEmpty);
}
TEST(LidarTracker, ARestartedClockDropsTracksEvenWithoutANewSweep)
{
  auto map = field();
  const auto moving = [&map]() {
      Tracker tracker;
      for (int i = 0; i < 30; ++i) {tracker.update(100 + i * 0.1, head(3 + i * 0.05), map);}
      return tracker;
    };
  EXPECT_TRUE(moving().snapshot(1).empty());  // was predicted 100 s back
  auto tracker = moving();
  tracker.camera(1, {0, 2}, 0, std::nullopt);
  EXPECT_TRUE(tracker.snapshot(102.9).empty());
  // A slightly late stamp is out of order, not a restart.
  tracker = moving();
  const auto tracks = tracker.update(102.8985, head(4.45), map);
  ASSERT_EQ(tracks.size(), 1U);
  EXPECT_EQ(tracks[0].hits, 30U);
  EXPECT_NEAR(tracks[0].position.x, 4.45, 0.03);
}
TEST(LidarTracker, SpeedFromBeforeAGapDoesNotReturn)
{
  Tracker tracker; auto map = field();
  for (int i = 0; i < 30; ++i) {tracker.update(i * 0.1, head(3 + i * 0.05), map);}
  // Hidden for 2 s, then found where it was held.
  const auto held = tracker.snapshot(4.9)[0].position;
  const auto tracks = tracker.update(4.9, head(held.x), map);
  ASSERT_EQ(tracks.size(), 1U);
  EXPECT_EQ(tracks[0].hits, 31U);
  EXPECT_NEAR(tracks[0].velocity.x, 0.0, 1e-9);
}
TEST(LidarTracker, ABackwardsClockStartsNewTracks)
{
  Tracker tracker; auto map = field();
  EXPECT_EQ(tracker.update(4, head(3), map)[0].id, 1U);
  EXPECT_NE(tracker.update(0, head(3), map)[0].id, 1U);
}
TEST(LidarTracker, NearlyEqualStampsDoNotInventSpeed)
{
  Tracker tracker; auto map = field();
  tracker.update(0, head(3), map);
  tracker.update(0.1, head(3), map);
  // 5 cm of noise 1 ms later would read as 10 m/s.
  auto tracks = tracker.update(0.101, head(3.05), map);
  ASSERT_EQ(tracks.size(), 1U);
  EXPECT_DOUBLE_EQ(tracks[0].velocity.x, 0.0);
  EXPECT_EQ(tracks[0].hits, 2U);
  // Skipped sweeps do not push the next one back: a steady 1 ms stream still tracks.
  for (int i = 2; i <= 60; ++i) {tracks = tracker.update(0.1 + i * 0.001, head(3), map);}
  EXPECT_EQ(tracks[0].hits, 3U);
  EXPECT_LT(std::abs(tracks[0].velocity.x), 1e-9);
}
TEST(LidarTracker, NoiseAndOversizeDoNotBecomeTracks)
{
  Tracker tracker; auto map = field();
  EXPECT_TRUE(tracker.update(0, {Point{2, 2}}, map).empty());
  std::vector<std::optional<Point>> wall;
  for (int i = 0; i < 20; ++i) {wall.push_back(Point{3, 2 + i * 0.1});}
  EXPECT_TRUE(tracker.update(1, wall, map).empty());
}
TEST(LidarTracker, TwoObjectsAssociateOnlyOnceAndSeamJoins)
{
  Tracker tracker; auto map = field();
  auto rays = head(3); const auto other = head(4);
  rays.insert(rays.end(), other.begin(), other.end());
  EXPECT_EQ(tracker.update(0, rays, map).size(), 2U);
  EXPECT_EQ(tracker.update(0.1, rays, map).size(), 2U);
  Tracker seam;
  EXPECT_EQ(seam.update(0, {Point{3, 2}, Point{3, 2.1}, std::nullopt,
      Point{3, 1.9}}, map).size(), 1U);
}
TEST(LidarTracker, FragmentsOfOneRobotMakeOneTrack)
{
  Tracker tracker; auto map = field();
  // Head (3 points) and a 0.25 m-away arm fragment (2 points), split by a gap.
  std::vector<std::optional<Point>> rays{Point{3, 1.9}, Point{3, 2}, Point{3, 2.1},
    std::nullopt, Point{3.1, 2.3}, Point{3.1, 2.41}};
  const auto tracks = tracker.update(0, rays, map);
  ASSERT_EQ(tracks.size(), 1U);
  EXPECT_NEAR(tracks[0].position.y, 2.0, 1e-9);
}
TEST(LidarTracker, SmearedAndUnknownSweepsAreRejected)
{
  using thornbots_pkg::lidar::sweep_is_still;
  EXPECT_FALSE(sweep_is_still({}, 0, 0.09, 0.5));
  EXPECT_TRUE(sweep_is_still({{0, 0}, {0.05, 0.01}, {0.1, 0.02}}, 0.01, 0.09, 0.5));
  EXPECT_FALSE(sweep_is_still({{0, 0}, {0.05, 0.1}, {0.1, 0.2}}, 0.01, 0.09, 0.5));
  EXPECT_FALSE(sweep_is_still({{0, 0}, {0.2, 0}}, 0.01, 0.09, 0.5));
  EXPECT_FALSE(sweep_is_still({{0.05, 0}, {0.1, 0}}, 0.01, 0.09, 0.5));
  EXPECT_TRUE(sweep_is_still({{0, 3.14}, {0.05, -3.14}}, 0, 0.05, 0.5));
  // A 0.5 rad/s look made of 25 ms steps peaks at 1 rad/s; a swing out and back counts.
  std::vector<std::pair<double, double>> steps, swing;
  for (int k = 0; k <= 8; ++k) {
    steps.push_back({k * 0.0125, 0.0125 * (k / 2)});
    swing.push_back({k * 0.0125, 0.03 * std::min(k, 8 - k)});
  }
  EXPECT_TRUE(sweep_is_still(steps, 0, 0.1, 0.75));
  EXPECT_FALSE(sweep_is_still(swing, 0, 0.1, 0.75));
}
TEST(LidarTracker, MissingCameraActivityDoesNotMarkEmpty)
{
  Tracker tracker; auto map = field();
  tracker.update(0, head(3), map);
  look(tracker, 0, 1, false);
  EXPECT_EQ(tracker.snapshot(1)[0].label, Label::Unchecked);
}

namespace
{
using thornbots_pkg::lidar::LookPicker;
using thornbots_pkg::lidar::Track;
Track seen(uint32_t id, Point position, Label label = Label::Unchecked, Point velocity = {})
{
  Track t;
  t.id = id; t.position = position; t.velocity = velocity; t.label = label; t.hits = 3;
  return t;
}
}  // namespace
TEST(LookPicker, RanksEnemyThenMovingThenNearest)
{
  const auto near = seen(1, {1, 0}), farther = seen(2, {2, 0});
  const auto moving = seen(3, {4, 0}, Label::Unchecked, {-0.5, 0});
  const auto enemy = seen(4, {6, 0}, Label::Enemy);
  EXPECT_EQ(LookPicker().pick({farther, near}, {}, 0, 8)->id, 1U);
  EXPECT_EQ(LookPicker().pick({farther, near}, {3, 0}, 0, 8)->id, 2U);
  EXPECT_EQ(LookPicker().pick({near, moving}, {}, 0, 8)->id, 3U);
  EXPECT_EQ(LookPicker().pick({near, moving, enemy}, {}, 0, 8)->id, 4U);
}
TEST(LookPicker, SkipsCheckedNewAndDistantTracks)
{
  auto fresh = seen(1, {1, 0}); fresh.hits = 2;
  EXPECT_FALSE(LookPicker().pick(
      {fresh, seen(2, {2, 0}, Label::CheckedEmpty), seen(3, {8.1, 0})}, {}, 0, 8));
  EXPECT_FALSE(LookPicker().pick({}, {}, 0, 8));
}
TEST(LookPicker, FinishesALookBeforeMovingOn)
{
  LookPicker picker;
  EXPECT_EQ(picker.pick({seen(1, {2, 0})}, {}, 0, 8)->id, 1U);
  // Neither a nearer nor a moving track interrupts; an enemy does.
  EXPECT_EQ(picker.pick(
      {seen(1, {2, 0}), seen(2, {1, 0}, Label::Unchecked, {1, 0})}, {}, 0, 8)->id, 1U);
  EXPECT_EQ(picker.pick(
      {seen(1, {2, 0}, Label::CheckedEmpty), seen(2, {1, 0}), seen(3, {3, 0})}, {}, 0, 8)->id, 2U);
  EXPECT_EQ(picker.pick({seen(2, {1, 0}), seen(4, {5, 0}, Label::Enemy)}, {}, 0, 8)->id, 4U);
  EXPECT_EQ(picker.pick({seen(2, {1, 0})}, {}, 0, 8)->id, 2U);
}
TEST(LookPicker, GivesUpAnUnfinishedLookAndRetriesLater)
{
  LookPicker picker;
  const auto stuck = seen(1, {1, 0}), other = seen(2, {2, 0});
  for (int t = 0; t <= 8; ++t) {EXPECT_EQ(picker.pick({stuck, other}, {}, t, 8)->id, 1U) << t;}
  EXPECT_EQ(picker.pick({stuck, other}, {}, 8.1, 8)->id, 2U);
  EXPECT_FALSE(picker.pick({stuck}, {}, 9, 8));  // alone, it still gets no look: back to the zone
  EXPECT_FALSE(picker.pick({stuck}, {}, 18, 8));
  EXPECT_EQ(picker.pick({stuck}, {}, 18.2, 8)->id, 1U);
  // An enemy label does not extend a look either: it stays on when camera frames stop.
  const auto enemy = seen(1, {1, 0}, Label::Enemy);
  EXPECT_TRUE(picker.pick({enemy}, {}, 26, 8));
  EXPECT_FALSE(picker.pick({enemy}, {}, 26.3, 8));
}
TEST(LookPicker, DropoutsAndPausesDoNotRestartALook)
{
  // 40 Hz with the track missing for one tick a second, or out past 8 m on every other.
  for (const bool at_the_edge : {false, true}) {
    LookPicker picker;
    int looking = 0;
    for (int i = 0; i < 12000; ++i) {
      std::vector<Track> tracks;
      if (at_the_edge) {
        tracks.push_back(seen(1, {i % 2 ? 7.98 : 8.02, 0}));
      } else if (i % 40) {
        tracks.push_back(seen(1, {3, 0}));
      }
      looking += picker.pick(tracks, {}, i * 0.025, 8.3).has_value();
    }
    EXPECT_LT(looking * 0.025, 145.0) << at_the_edge;  // 8.3 s of every 18.3
    EXPECT_GT(looking * 0.025, 130.0) << at_the_edge;
  }
  // A hit every 5 s takes the head for 2 s each time.
  LookPicker picker;
  const auto track = seen(1, {1, 0});
  int looked = 0;
  for (int i = 0; i < 1000; ++i) {
    const double t = i * 0.1;
    if (std::fmod(t, 5) < 1.95) {picker.pause(); continue;}
    looked += picker.pick({track}, {}, t, 8).has_value();
  }
  EXPECT_LT(looked, 400);
}
TEST(LookPicker, EachTrackHasItsOwnTimeWhenTheLookSwitches)
{
  LookPicker picker;
  const auto near = seen(1, {1, 0}), enemy = seen(2, {5, 0}, Label::Enemy);
  for (int t = 0; t <= 5; ++t) {EXPECT_EQ(picker.pick({near}, {}, t, 8)->id, 1U);}
  for (int t = 6; t <= 13; ++t) {EXPECT_EQ(picker.pick({near, enemy}, {}, t, 8)->id, 2U) << t;}
  EXPECT_EQ(picker.pick({near, enemy}, {}, 14, 8)->id, 2U);  // its 8 s began at 6
  EXPECT_EQ(picker.pick({near, enemy}, {}, 14.1, 8)->id, 1U);  // 6 s were used before
  EXPECT_EQ(picker.pick({near, enemy}, {}, 16, 8)->id, 1U);
  EXPECT_FALSE(picker.pick({near, enemy}, {}, 16.2, 8));
}
TEST(LookPicker, ATargetARestAndAClockRestartEachGiveAFullLook)
{
  LookPicker picker;
  const auto track = seen(1, {1, 0});
  const auto spend = [&](double from) {
      EXPECT_TRUE(picker.pick({track}, {}, from, 8));
      EXPECT_TRUE(picker.pick({track}, {}, from + 8, 8));
      EXPECT_FALSE(picker.pick({track}, {}, from + 8.1, 8));
    };
  spend(0);
  picker.pause();
  EXPECT_FALSE(picker.pick({track}, {}, 8.2, 8));
  picker.reset();
  spend(8.3);
  EXPECT_TRUE(picker.pick({track}, {}, 1, 8));
  picker.pick({}, {}, 5, 8);
  picker.pause();
  spend(20);  // left alone for over 10 s
}

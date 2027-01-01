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

#include "thornbots_pkg/room_check_core.hpp"
#include <gtest/gtest.h>

namespace rc = thornbots_pkg::room_check;
TEST(RoomCheckCore, Percentile)
{
  std::vector<double> v;
  for (int i = 0; i <= 100; ++i) {v.push_back(i);}
  EXPECT_DOUBLE_EQ(thornbots_pkg::room_check::percentile(v, 0.50), 50);
  EXPECT_DOUBLE_EQ(thornbots_pkg::room_check::percentile(v, 0.95), 95);
  EXPECT_DOUBLE_EQ(thornbots_pkg::room_check::percentile(v, 1.0), 100);
  EXPECT_DOUBLE_EQ(thornbots_pkg::room_check::percentile({}, 0.95), 0);
}

TEST(RoomCheck, HealthyCadenceAndMissingReferee)
{
  rc::Stream s;
  for (int i = 0; i < 900; ++i) {
    const double t = 100 + i / 90.0;
    s.add(t, t, t - 0.01, 0.5, 0.05);
  }
  EXPECT_EQ(s.cadence("POSE", 100, 110, 90, 0.2, 0.1).status, "PASS");
  EXPECT_TRUE(s.stamps_ok());
  rc::Stream missing;
  EXPECT_EQ(missing.availability("REF", false).status, "SKIP");
  EXPECT_EQ(missing.availability("REF", true).status, "FAIL");
}
TEST(RoomCheck, DisappearingAndLateTopicsFail)
{
  rc::Stream s;
  for (int i = 0; i < 450; ++i) {
    const double t = 100 + i / 90.0;
    s.add(t, t, t, 0.5, 0.05);
  }
  EXPECT_EQ(s.cadence("POSE", 100, 110, 90, 0.2, 0.1).status, "FAIL");
  EXPECT_GT(s.gap(100, 110), 5);
  EXPECT_EQ(s.cadence("POSE", 95, 105, 90, 0.2, 0.1).status, "FAIL");
}
TEST(RoomCheck, StampFailures)
{
  rc::Stream s;
  s.add(100, 1, 0, 0.5, 0.05);
  s.add(101, 2, 102, 0.5, 0.05);
  s.add(102, 3, 100, 0.5, 0.05);
  EXPECT_EQ(s.invalid, 1U);
  EXPECT_EQ(s.future, 1U);
  EXPECT_EQ(s.stale, 2U);
  EXPECT_EQ(s.backwards, 1U);
  EXPECT_FALSE(s.stamps_ok());
}
TEST(RoomCheck, GeometryAndBadBeamInjection)
{
  rc::Geometry g;
  for (int i = 0; i < 10; ++i) {g.add(720, 0.008726646, -M_PI, M_PI, 720);}
  EXPECT_EQ(g.score().status, "PASS");
  g.add(719, 0.008726646, -M_PI, M_PI, 720);
  EXPECT_EQ(g.bad, 1U);
  EXPECT_EQ(g.changed, 1U);
  EXPECT_EQ(g.score().status, "FAIL");
  g.add(720, std::numeric_limits<double>::quiet_NaN(), -M_PI, M_PI, 720);
  EXPECT_EQ(g.bad, 2U);
}
TEST(RoomCheck, TransientDriftReturningToStartStillFails)
{
  rc::Drift d;
  d.add(1, 0, 0, 3.14);
  d.add(6, 0.2, 0, -3.14);
  d.add(11, 0, 0, 3.14);
  EXPECT_EQ(d.score("drift", 10, 0.03, 0.03, true).status, "FAIL");
  EXPECT_NEAR(d.path, 0.4, 1e-6);
  EXPECT_LT(d.max_yaw, 0.01);
}
TEST(RoomCheck, ShortAndInvalidDriftCannotPass)
{
  rc::Drift d;
  EXPECT_EQ(d.score("missing", 10, 0.03, 0.03, false).status, "SKIP");
  d.add(1, 0, 0, 0);
  d.add(2, 0, 0, 0);
  EXPECT_EQ(d.score("short", 10, 0.03, 0.03, true).status, "FAIL");
  d.add(11, 0, 0, 0);
  EXPECT_EQ(d.score("parked", 10, 0.03, 0.03, true).status, "PASS");
  d.add(12, NAN, 0, 0);
  EXPECT_EQ(d.score("invalid", 10, 0.03, 0.03, true).status, "FAIL");
}
TEST(RoomCheck, StaleCvNeedsLiveTargetAndCutoffEvidence)
{
  rc::StaleCV cv;
  EXPECT_EQ(cv.score(10).status, "FAIL");
  cv.detection(1); cv.detection(1.1);
  cv.decision(1.15, true);
  cv.decision(1.8, false); cv.decision(1.9, false);
  EXPECT_EQ(cv.score(3).status, "PASS");
  cv.decision(1.71, true);
  EXPECT_EQ(cv.score(3).status, "FAIL");
  const auto info = rc::diagnostic(cv.score(3));
  EXPECT_EQ(info.status, "INFO");
  EXPECT_EQ(info.detail.rfind("FAIL (diagnostic only): ", 0), 0u);
}
TEST(RoomCheck, StaleCvAllowsTheDecayWindowAndItsClear)
{
  rc::StaleCV cv;
  cv.detection(1); cv.detection(2);
  cv.decision(2.2, true); cv.decision(2.4, true);
  cv.decision(2.55, false);
  cv.decision(2.7, false); cv.decision(2.725, false);
  EXPECT_EQ(cv.score(4).status, "PASS");
}
TEST(RoomCheck, LoggedDropReports)
{
  EXPECT_TRUE(rc::drop_report("Message Filter dropping message"));
  EXPECT_TRUE(rc::drop_report("Scan gap 0.3s: a scan was skipped"));
  EXPECT_TRUE(rc::drop_report("Scan geometry mismatch"));
  EXPECT_FALSE(rc::drop_report("SLAM ready"));
}

TEST(RoomCheck, LatencyRequiresCoverageAndMeetsBudget)
{
  EXPECT_EQ(rc::latency_score({}, 0, 0.05, 0.2).status, "FAIL");
  EXPECT_EQ(rc::latency_score(std::vector<double>(20, 0.08), 20, 0.05, 0.2).status, "PASS");
  EXPECT_EQ(rc::latency_score(std::vector<double>(20, 0.3), 20, 0.05, 0.2).status, "FAIL");
  EXPECT_EQ(rc::latency_score(std::vector<double>(20, -0.1), 20, 0.05, 0.2).status, "FAIL");
  EXPECT_EQ(rc::latency_score(std::vector<double>(20, 0.08), 40, 0.05, 0.2).status, "FAIL");
}

TEST(RoomCheck, DetectorCadenceNeverAddsTheTwoDecoders)
{
  rc::Stream none, live;
  for (int i = 0; i < 600; ++i) {
    const double t = 100 + i / 60.0;
    live.add(t, t, t - 0.01, 0.5, 0.05);
  }
  EXPECT_EQ(rc::detector_cadence(live, none, 100, 110, 60).status, "PASS");
  EXPECT_EQ(rc::detector_cadence(none, live, 100, 110, 60).status, "PASS");
  EXPECT_EQ(rc::detector_cadence(live, live, 100, 110, 60).status, "FAIL");
  EXPECT_EQ(rc::detector_cadence(none, none, 100, 110, 60).status, "FAIL");
  EXPECT_EQ(rc::detector_cadence(none, live, 100, 120, 60).status, "FAIL");
}

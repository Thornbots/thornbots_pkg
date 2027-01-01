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

#include "thornbots_pkg/mcb_relay_core.hpp"

namespace tp = thornbots_pkg;
using tp::Relocalizer;

namespace
{
void drive(Relocalizer & rel, double vx, double t_end, double dt = 0.01, double x0 = 0.0)
{
  double t = 0.0;
  while (t <= t_end + 1e-9) {
    rel.add_odom(t, x0 + vx * t, 0.0, vx, 0.0);
    t += dt;
  }
}

::testing::AssertionResult approx(double a, double b)
{
  const double tol = std::max(1e-6 * std::abs(b), 1e-12);
  if (std::abs(a - b) <= tol) {
    return ::testing::AssertionSuccess();
  }
  return ::testing::AssertionFailure() << a << " != approx(" << b << ")";
}
}

TEST(Relocalizer, StillOffsetSendsLocalizationPose)
{
  Relocalizer rel;
  drive(rel, 0.0, 0.5);
  const auto out = rel.decide(0.4, 0.10, 0.0, 1e-6, 0.5);
  ASSERT_TRUE(out);
  EXPECT_TRUE(approx(out->x, 0.10));
  EXPECT_TRUE(approx(out->y, 0.0));
  EXPECT_TRUE(approx(out->error_m, 0.10));
  EXPECT_TRUE(approx(out->apply_t, 0.5 + 0.005 + 0.002));
}

TEST(Relocalizer, MovingOffsetLandsWhereTheMcbWillBe)
{
  Relocalizer::Params p;
  p.latency_std_s = 0.001;
  Relocalizer rel(p);
  drive(rel, 2.0, 0.5);
  const auto out = rel.decide(0.4, 2.0 * 0.4 + 0.1, 0.0, 1e-6, 0.52);
  ASSERT_TRUE(out);
  const double mcb_odom_at_apply = 2.0 * out->apply_t;
  EXPECT_TRUE(approx(out->x, mcb_odom_at_apply + 0.1));
}

TEST(Relocalizer, SmallOrUncertainOffsetsAreNotSent)
{
  Relocalizer rel;
  drive(rel, 0.0, 0.5);
  EXPECT_FALSE(rel.decide(0.4, 0.04, 0.0, 1e-6, 0.5));
  EXPECT_FALSE(rel.decide(0.4, 0.60, 0.0, 0.16 * 0.16, 0.5));
  EXPECT_FALSE(rel.decide(0.4, 0.055, 0.0, 0.019 * 0.019, 0.5));
}

TEST(Relocalizer, SpeedAddsExtrapolationUncertainty)
{
  Relocalizer::Params p;
  p.latency_std_s = 0.003;
  p.max_std_m = 0.02;
  Relocalizer rel(p);
  drive(rel, 8.0, 0.5);
  EXPECT_FALSE(rel.decide(0.4, 8.0 * 0.4 + 0.2, 0.0, 1e-6, 0.5));
}

TEST(Relocalizer, HoldOffAfterASend)
{
  Relocalizer::Params p;
  p.hold_off_s = 0.3;
  p.resend_count = 0;
  Relocalizer rel(p);
  drive(rel, 0.0, 1.0);
  EXPECT_TRUE(rel.decide(0.4, 0.1, 0.0, 1e-6, 0.5));
  EXPECT_FALSE(rel.decide(0.6, 0.1, 0.0, 1e-6, 0.7));
  EXPECT_FALSE(rel.decide(0.8, 0.1, 0.0, 1e-6, 0.85));
  EXPECT_TRUE(rel.decide(0.8, 0.2, 0.0, 1e-6, 0.85));
}

TEST(Relocalizer, UnchangedOffsetDoesNotRepeatWhileRawKeepsMoving)
{
  Relocalizer::Params p;
  p.resend_count = 0;
  Relocalizer rel(p);
  rel.add_odom(0.0, 0.0, 0.0, 1.0, 0.0);
  rel.add_odom(0.1, 0.1, 0.0, 1.0, 0.0);
  ASSERT_TRUE(rel.decide(0.1, 0.3, -0.1, 1e-6, 0.1));
  for (int i = 2; i <= 100; ++i) {
    const double t = i * 0.1;
    rel.add_odom(t, t, 0.0, 1.0, 0.0);
    EXPECT_FALSE(rel.decide(t, t + 0.2, -0.1, 1e-6, t));
  }
  const auto next = rel.decide(10.0, 10.3, -0.1, 1e-6, 10.0);
  ASSERT_TRUE(next);
  EXPECT_NEAR(next->error_m, 0.1, 1e-12);
  EXPECT_NEAR(next->x, 10.307, 1e-12);
  EXPECT_NEAR(next->y, -0.1, 1e-12);
}

TEST(Relocalizer, ReturnToRawCoordinatesIsANewNavigationCorrection)
{
  Relocalizer rel;
  rel.add_odom(0.0, 0.0, 0.0, 0.0, 0.0);
  ASSERT_TRUE(rel.decide(0.0, 0.2, 0.0, 1e-6, 0.0));
  rel.add_odom(1.0, 0.0, 0.0, 0.0, 0.0);
  const auto reset = rel.decide(1.0, 0.0, 0.0, 1e-6, 1.0);
  ASSERT_TRUE(reset);
  EXPECT_DOUBLE_EQ(reset->x, 0.0);
  rel.add_odom(2.0, 0.0, 0.0, 0.0, 0.0);
  EXPECT_TRUE(rel.decide(2.0, 0.0, 0.0, 1e-6, 2.0));
}

TEST(Relocalizer, ClockResetAndRawDiscontinuityForgetTheSentOffset)
{
  Relocalizer rel;
  rel.add_odom(10.0, -3.53, 0.0, 0.0, 0.0);
  ASSERT_TRUE(rel.decide(10.0, -3.33, 0.0, 1e-6, 10.0));
  rel.add_odom(10.01, 3.53, 0.0, 0.0, 0.0);
  EXPECT_FALSE(rel.odom_at(10.005));
  ASSERT_TRUE(rel.decide(10.01, 3.73, 0.0, 1e-6, 10.01));
  rel.add_odom(0.0, 3.53, 0.0, 0.0, 0.0);
  EXPECT_TRUE(rel.decide(0.0, 3.73, 0.0, 1e-6, 0.0));
}

TEST(Relocalizer, BothTeamStartsRecoverAfterFirstFrameIsLost)
{
  for (double start : {-3.53, 3.53}) {
    Relocalizer rel;
    rel.add_odom(1.0, 0.0, 0.0, 0.2, 0.0);
    const auto lost = rel.decide(1.0, start, 0.0, 1e-6, 1.0);
    ASSERT_TRUE(lost);
    EXPECT_NEAR(lost->x, start + 0.0014, 1e-12);
    double mcb_nav = 0.0;
    unsigned received = 0;
    for (int i = 1; i <= 5; ++i) {
      const double t = 1.0 + i * 0.4;
      const double raw = (t - 1.0) * 0.2;
      rel.add_odom(t, raw, 0.0, 0.2, 0.0);
      const auto retry = rel.decide(t, raw + start, 0.0, 1e-6, t);
      if (retry) {
        ++received;
        mcb_nav = retry->x;
        EXPECT_NEAR(mcb_nav - raw, start + 0.0014, 1e-12);
      }
    }
    EXPECT_EQ(received, 3u);
    EXPECT_GT(std::abs(mcb_nav), 3.0);
  }
}

namespace
{
// m^2: rf2o's variance plus ekf.yaml's process noise since the last scan fix.
double ekf_variance(double since_scan_s) {return 0.0004 + 0.08 * since_scan_s;}
}

TEST(Relocalizer, SteadyEkfGetsTheFieldStartAndItsRetriesToAParkedMcb)
{
  constexpr double kScan = 1.0 / 11.2, kFilter = 1.0 / 30.0;
  for (int phase = 0; phase < 20; ++phase) {
    Relocalizer rel;
    unsigned sent = 0;
    for (int i = 0; i < 150; ++i) {
      const double t = 1.0 + i * kFilter;
      rel.add_odom(t, 0.0, 0.0, 0.0, 0.0);
      const double since_scan = std::fmod(t + phase * kScan / 20.0, kScan) + kFilter;
      const auto out = rel.decide(t, -5.25, -3.0, ekf_variance(since_scan), t);
      if (out) {
        ++sent;
        EXPECT_NEAR(out->x, -5.25, 1e-9);
        EXPECT_NEAR(out->y, -3.0, 1e-9);
        EXPECT_LT(t, 3.0);
      }
    }
    EXPECT_EQ(sent, 4u) << "phase " << phase;
  }
}

TEST(Relocalizer, EkfWithoutScanFixesIsRejected)
{
  Relocalizer rel;
  rel.add_odom(1.0, 0.0, 0.0, 0.0, 0.0);
  EXPECT_FALSE(rel.decide(1.0, -5.25, -3.0, ekf_variance(0.30), 1.0));
  EXPECT_TRUE(rel.decide(1.0, -5.25, -3.0, ekf_variance(0.21), 1.0));
}

TEST(Relocalizer, RetryStillRequiresConfidentFreshLocalization)
{
  Relocalizer rel;
  rel.add_odom(1.0, 0.0, 0.0, 0.0, 0.0);
  ASSERT_TRUE(rel.decide(1.0, -3.53, 0.0, 1e-6, 1.0));
  rel.add_odom(2.0, 0.0, 0.0, 0.0, 0.0);
  EXPECT_FALSE(rel.decide(2.0, -3.53, 0.0, 0.03, 2.0));
  EXPECT_FALSE(rel.decide(0.0, -3.53, 0.0, 1e-6, 2.0));
  EXPECT_TRUE(rel.decide(2.0, -3.53, 0.0, 1e-6, 2.0));
}

TEST(Relocalizer, LocalizationStampOutsideOdomHistory)
{
  Relocalizer::Params p;
  p.history_s = 1.0;
  Relocalizer rel(p);
  drive(rel, 0.0, 2.0);
  EXPECT_FALSE(rel.decide(0.5, 0.1, 0.0, 1e-6, 2.0));
  EXPECT_FALSE(rel.decide(2.3, 0.1, 0.0, 1e-6, 2.3));
  EXPECT_TRUE(rel.decide(2.05, 0.1, 0.0, 1e-6, 2.05));
}

TEST(Relocalizer, InterpolatesBetweenOdomSamples)
{
  Relocalizer rel;
  rel.add_odom(0.0, 0.0, 0.0, 0.0, 0.0);
  rel.add_odom(0.1, 0.1, 0.2, 0.0, 0.0);
  auto at = rel.odom_at(0.025);
  ASSERT_TRUE(at);
  EXPECT_TRUE(approx(at->first, 0.025));
  EXPECT_TRUE(approx(at->second, 0.05));
  rel.add_odom(0.05, 0.0, 0.0, 0.0, 0.0);
  at = rel.odom_at(0.05);
  ASSERT_TRUE(at);
  EXPECT_EQ(at->first, 0.0);
  EXPECT_EQ(at->second, 0.0);
  EXPECT_EQ(rel.odom_size(), 1u);
}

TEST(Relocalizer, SendStartStampDoesNotAddTheInboundUartLegAgain)
{
  Relocalizer::Params p;
  p.uart_latency_s = 0.020;
  p.mcb_read_delay_s = 0.007;
  p.latency_std_s = 0.001;
  Relocalizer rel(p);
  rel.add_odom(0.4, 1.2, -1.6, 3.0, -4.0);
  rel.add_odom(0.5, 1.5, -2.0, 3.0, -4.0);
  const auto out = rel.decide(0.4, 1.5, -1.8, 1e-6, 0.53);
  ASSERT_TRUE(out);
  EXPECT_NEAR(out->apply_t, 0.557, 1e-12);
  EXPECT_NEAR(out->x, 1.971, 1e-12);
  EXPECT_NEAR(out->y, -2.428, 1e-12);
}

namespace
{
Relocalizer::Params absolute_params()
{
  Relocalizer::Params p;
  p.absolute_policy = true;
  p.max_std_m = .35;
  p.n_sigma = .5;
  p.error_threshold_m = .1;
  return p;
}
}

TEST(AbsoluteRelocalizer, StartupNeedsStableFreshSamplesAndRetriesAtZeroOffset)
{
  Relocalizer rel(absolute_params());
  rel.set_start(0, 0);
  rel.add_odom(1, 0, 0, 0, 0);
  EXPECT_FALSE(rel.decide(1, 0, 0, .04, 1));
  rel.add_odom(1.11, 0, 0, 0, 0);
  ASSERT_TRUE(rel.decide(1.11, 0, 0, .04, 1.11));
  EXPECT_FALSE(rel.decide(1.11, 0, 0, .04, 1.5));
  rel.add_odom(1.5, 0, 0, 0, 0);
  EXPECT_TRUE(rel.decide(1.5, 0, 0, .04, 1.5));
}

TEST(AbsoluteRelocalizer, AckStopsRetriesButNotRefresh)
{
  Relocalizer rel(absolute_params());
  rel.set_start(0, 0);
  rel.acknowledge(1.0);
  rel.add_odom(1, 0, 0, 0, 0);
  EXPECT_FALSE(rel.decide(1, 0, 0, .04, 1));
  rel.add_odom(1.11, 0, 0, 0, 0);
  ASSERT_TRUE(rel.decide(1.11, 0, 0, .04, 1.11));
  rel.acknowledge(1.0);
  rel.add_odom(1.5, 0, 0, 0, 0);
  ASSERT_TRUE(rel.decide(1.5, 0, 0, .04, 1.5));
  rel.acknowledge(1.6);
  rel.add_odom(1.9, 0, 0, 0, 0);
  EXPECT_FALSE(rel.decide(1.9, 0, 0, .04, 1.9));
  rel.add_odom(2.51, 0, 0, 0, 0);
  EXPECT_TRUE(rel.decide(2.51, 0, 0, .04, 2.51));
}

TEST(AbsoluteRelocalizer, RotationAppliesToPredictionAndFirmwareHoldsOnlyTranslation)
{
  auto p = absolute_params(); p.startup_span_s = 0;
  Relocalizer rel(p);
  rel.set_start(5, -3);
  rel.add_odom(1, 0, 0, 1, 0);
  EXPECT_FALSE(rel.decide(1, 5, -3, .04, 1, M_PI/2));
  rel.add_odom(1.1, .1, 0, 1, 0);
  const auto out = rel.decide(1.01, 5, -2.99, .04, 1.1, M_PI/2);
  ASSERT_TRUE(out);
  EXPECT_NEAR(out->x, 5, 1e-9);
  EXPECT_NEAR(out->y, -2.893, 1e-9);
  EXPECT_FALSE(rel.navigation_at(1.1));
  rel.add_odom(1.2, .2, 0, 1, 0);
  const auto held = rel.navigation_at(1.2);
  ASSERT_TRUE(held);
  EXPECT_NEAR(held->first, 5.093, 1e-9);
  EXPECT_NEAR(held->second, -2.893, 1e-9);
}

TEST(AbsoluteRelocalizer, RejectsInvalidStaleUncertainAndJumpingPosesAndLimitsSteps)
{
  Relocalizer rel(absolute_params());
  rel.set_start(5, -3);
  rel.add_odom(1, 0, 0, 0, 0);
  EXPECT_FALSE(rel.decide(1, 5, -3, .04, 1));
  rel.add_odom(1.11, 0, 0, 0, 0);
  ASSERT_TRUE(rel.decide(1.11, 5, -3, .04, 1.11));
  rel.add_odom(2, 0, 0, 0, 0);
  EXPECT_FALSE(rel.decide(1.5, 5, -3, .04, 2));
  EXPECT_FALSE(rel.decide(2, 5, -3, -.01, 2));
  EXPECT_FALSE(rel.decide(2, 5, -3, .36*.36, 2));
  EXPECT_FALSE(rel.decide(2, 7, -3, .04, 2));
  const auto step = rel.decide(2, 5.8, -3, .04, 2);
  ASSERT_TRUE(step);
  EXPECT_NEAR(step->x, 5.3, 1e-9);
  EXPECT_NEAR(step->error_m, .8, 1e-9);
}

TEST(AbsoluteRelocalizer, BadCovarianceDoesNotBootstrapAndYawUncertaintyCounts)
{
  Relocalizer rel(absolute_params());
  rel.set_start(5, -3);
  rel.add_odom(1, 0, 0, 4, 0);
  EXPECT_FALSE(rel.decide(1, 5, -3, NAN, 1));
  EXPECT_FALSE(rel.decide(1, 5, -3, .04, 1));
  rel.add_odom(1.11, .44, 0, 4, 0);
  EXPECT_FALSE(rel.decide(1, 5, -3, .04, 1.11, 0, 4));
  EXPECT_FALSE(rel.decide(1.11, 5.44, -3, .04, 1.11));
  rel.add_odom(1.22, .88, 0, 4, 0);
  EXPECT_TRUE(rel.decide(1.22, 5.88, -3, .04, 1.22));
}

TEST(AbsoluteRelocalizer, RefreshDoesNotRequireAChangedOffsetAndStillRejectsStaleData)
{
  auto p = absolute_params(); p.resend_count = 0;
  Relocalizer rel(p);
  rel.set_start(5, -3);
  rel.add_odom(1, 0, 0, 0, 0);
  EXPECT_FALSE(rel.decide(1, 5, -3, .04, 1));
  rel.add_odom(1.11, 0, 0, 0, 0);
  ASSERT_TRUE(rel.decide(1.11, 5, -3, .04, 1.11));
  rel.add_odom(1.6, 0, 0, 0, 0);
  EXPECT_FALSE(rel.decide(1.6, 5, -3, .04, 1.6));
  rel.add_odom(2.2, 0, 0, 0, 0);
  EXPECT_FALSE(rel.decide(1.6, 5, -3, .04, 2.2));
  EXPECT_TRUE(rel.decide(2.2, 5, -3, .04, 2.2));
}

TEST(AbsoluteRelocalizer, StartupRejectsWrongFieldBasinEvenWithSmallCovariance)
{
  Relocalizer rel(absolute_params());
  rel.add_odom(1, 0, 0, 0, 0);
  EXPECT_FALSE(rel.decide(1, 3.4, -5, .04, 1));
  rel.set_start(-5.25, -3);
  rel.add_odom(1.2, 0, 0, 0, 0);
  EXPECT_FALSE(rel.decide(1.2, 3.4, -5, .04, 1.2));
  rel.add_odom(1.4, 0, 0, 0, 0);
  EXPECT_FALSE(rel.decide(1.4, -5.25, -3, .04, 1.4));
  rel.add_odom(1.6, 0, 0, 0, 0);
  EXPECT_TRUE(rel.decide(1.6, -5.25, -3, .04, 1.6));
}

namespace
{
Relocalizer::Params recovery_params()
{
  auto p = absolute_params();
  p.recover_after_reboot = true;
  return p;
}

struct Drive
{
  Relocalizer rel;
  double t = 1.0, raw_x = 0.0, raw_y = 0.0;
  double map_x = -5.25, map_y = -3.0;

  explicit Drive(Relocalizer::Params p = recovery_params())
  : rel(p) {rel.set_start(-5.25, -3.0);}

  unsigned run(double seconds, double vx = 0.0, double off_x = 0.0, double off_y = 0.0)
  {
    unsigned sent = 0;
    for (int i = 0; i < std::lround(seconds * 100); ++i) {
      t += 0.01;
      raw_x += vx * 0.01;
      map_x += vx * 0.01;
      rel.add_odom(t, raw_x, raw_y, vx, 0.0);
      if (i % 4 == 0) {
        last = rel.decide(t, map_x + off_x, map_y + off_y, .04, t);
        if (last) {++sent; sent_x = last->x; sent_y = last->y;}
      }
    }
    return sent;
  }

  void reboot(double down_s = 4.0, double coast_x = 0.0)
  {
    t += down_s;
    map_x += coast_x;
    raw_x = raw_y = 0.0;
  }

  std::optional<tp::RelocalizeCommand> last;
  double sent_x = 0.0, sent_y = 0.0;
};
}

TEST(McbReboot, AwayFromTheStartGetsItsPositionBack)
{
  Drive robot;
  ASSERT_GT(robot.run(3.7, 1.0), 0u);
  ASSERT_GT(robot.run(1.0), 0u);
  robot.reboot();
  EXPECT_GT(robot.run(30.0), 0u);
  EXPECT_NEAR(robot.sent_x, robot.map_x, 1e-6);
  EXPECT_NEAR(robot.sent_y, robot.map_y, 1e-6);
  const auto held = robot.rel.navigation_at(robot.t);
  ASSERT_TRUE(held);
  EXPECT_NEAR(held->first, robot.map_x, 1e-6);
}

TEST(McbReboot, RecoveryIsOffByDefault)
{
  Drive robot(absolute_params());
  ASSERT_GT(robot.run(3.7, 1.0), 0u);
  robot.reboot();
  EXPECT_EQ(robot.run(30.0), 0u);
}

TEST(McbReboot, OffLeavesOnlyTheTeamStartGate)
{
  Drive robot(absolute_params());
  ASSERT_GT(robot.run(3.7, 1.0), 0u);
  robot.raw_x += 3.0;
  robot.map_x += 3.0;
  robot.rel.set_start(0.0, 0.0);
  EXPECT_EQ(robot.run(5.0), 0u);
  robot.rel.set_start(-5.25, -3.0);
  robot.reboot();
  EXPECT_EQ(robot.run(5.0), 0u);
  robot.map_x = -5.25;
  EXPECT_GT(robot.run(1.0), 0u);
  EXPECT_NEAR(robot.sent_x, robot.map_x, 1e-6);
}

TEST(McbReboot, WrongFixAfterTheRebootIsRejected)
{
  Drive robot;
  ASSERT_GT(robot.run(3.7, 1.0), 0u);
  ASSERT_GT(robot.run(1.0), 0u);
  robot.reboot();
  EXPECT_EQ(robot.run(10.0, 0.0, 2.5, 0.0), 0u);
  EXPECT_GT(robot.run(1.0), 0u);
}

TEST(McbReboot, FixHalfAMetreOffIsRejectedUntilItImproves)
{
  for (const double off : {0.91, 0.58}) {
    Drive robot;
    ASSERT_GT(robot.run(3.7, 1.0), 0u);
    ASSERT_GT(robot.run(1.0), 0u);
    robot.reboot();
    EXPECT_EQ(robot.run(10.0, 0.0, off, 0.0), 0u) << off;
    EXPECT_GT(robot.run(1.0, 0.0, 0.3, 0.0), 0u) << off;
    EXPECT_NEAR(robot.sent_x, robot.map_x + 0.3, 1e-6);
  }
}

TEST(McbReboot, WrongFirstFixIsStillRejectedWhateverTheOdometryDoes)
{
  Drive robot;
  EXPECT_EQ(robot.run(3.7, 1.0, 6.0, -2.0), 0u);
  robot.reboot();
  EXPECT_EQ(robot.run(10.0, 0.0, 6.0, -2.0), 0u);
}

TEST(McbReboot, CoastingWidensTheGateOnlyByTheLastSpeed)
{
  auto p = recovery_params();
  p.max_reboot_error_m = 1.0;
  p.reboot_coast_s = 0.5;
  Drive parked(p), moving(p), unwidened;
  ASSERT_GT(parked.run(3.7, 1.0), 0u);
  ASSERT_GT(parked.run(1.0), 0u);
  parked.reboot(4.0, 1.5);
  EXPECT_EQ(parked.run(5.0), 0u);
  ASSERT_GT(moving.run(2.0, 2.0), 0u);
  moving.reboot(4.0, 1.5);
  EXPECT_GT(moving.run(5.0), 0u);
  ASSERT_GT(unwidened.run(2.0, 2.0), 0u);
  unwidened.reboot(4.0, 1.5);
  EXPECT_EQ(unwidened.run(5.0), 0u);
}

TEST(McbReboot, SurvivesRepeatedRebootsAndThePicoKeepingItsCount)
{
  Drive robot;
  ASSERT_GT(robot.run(3.7, 1.0), 0u);
  ASSERT_GT(robot.run(1.0), 0u);
  robot.reboot();
  EXPECT_EQ(robot.run(0.05), 0u);
  robot.raw_x = 3.7;
  EXPECT_GT(robot.run(2.0), 0u);
  EXPECT_GT(robot.run(3.0, 1.0), 0u);
  robot.reboot();
  EXPECT_EQ(robot.run(2.0, 1.0, 5.0, 0.0), 0u);
  robot.reboot();
  EXPECT_GT(robot.run(2.0), 0u);
  EXPECT_NEAR(robot.sent_x, robot.map_x, 1e-6);
}

TEST(McbReboot, PodsCatchingUpKeepTheOldOrigin)
{
  Drive robot;
  ASSERT_GT(robot.run(3.7, 1.0), 0u);
  robot.reboot();
  ASSERT_GT(robot.run(2.0), 0u);
  robot.t += 1.0;
  robot.raw_x += 3.0;
  robot.map_x += 3.0;
  EXPECT_GT(robot.run(2.0), 0u);
  EXPECT_NEAR(robot.sent_x, robot.map_x, 1e-6);
}

TEST(McbReboot, RobotCarriedBackToItsStartIsStillAccepted)
{
  Drive robot;
  ASSERT_GT(robot.run(3.7, 1.0), 0u);
  robot.reboot();
  robot.map_x = -5.25;
  EXPECT_GT(robot.run(2.0), 0u);
}

TEST(McbReboot, ClockResetForgetsTheLastPosition)
{
  Drive robot;
  ASSERT_GT(robot.run(3.7, 1.0), 0u);
  robot.t = 0.0;
  robot.raw_x = 0.0;
  EXPECT_EQ(robot.run(5.0), 0u);
}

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
#include <functional>
#include <optional>
#include <random>
#include <tuple>
#include <utility>
#include <vector>

#include "thornbots_pkg/armor_tracker.hpp"

namespace tp = thornbots_pkg;
using tp::ACC;
using tp::DZ;
using tp::POS;
using tp::R;
using tp::VEL;
using tp::W;
using tp::YAW;
using Eigen::Matrix3d;
using Eigen::Vector3d;

namespace
{

const Vector3d CAMERA(0.0, 0.0, 0.4);
constexpr double RX = 0.30, RY = 0.24, NOISE_M = 0.03, DT = 1.0 / 60.0;
constexpr double STAGGER_M = 0.09;

Matrix3d iso(double var) {return var * Matrix3d::Identity();}

tp::EkfParams ekf_params(double radius = 0.27)
{
  tp::EkfParams p;
  p.radius = radius;
  p.q_accel = 2.0;
  p.q_yaw_accel = 5.0;
  p.q_radius = 0.02;
  return p;
}

tp::TrackerParams tracker_params() {return {ekf_params()};}

std::vector<std::pair<Vector3d, double>> true_panels(
  const Vector3d & centre, double yaw, double stagger = 0.0)
{
  std::vector<std::pair<Vector3d, double>> out;
  for (int k = 0; k < 4; ++k) {
    const double yk = yaw + k * M_PI / 2.0;
    const bool even = k % 2 == 0;
    out.emplace_back(
      centre + (even ? RX : RY) * Vector3d(std::cos(yk), std::sin(yk), 0.0) +
      Vector3d(0.0, 0.0, even ? stagger / 2.0 : -stagger / 2.0), yk);
  }
  return out;
}

std::optional<Vector3d> seen_panel(const Vector3d & centre, double yaw, double stagger = 0.0)
{
  std::optional<Vector3d> best;
  double best_cos = 0.0;
  for (const auto & [pos, yk] : true_panels(centre, yaw, stagger)) {
    const Vector3d to_cam = CAMERA - pos;
    const double cos_view = (std::cos(yk) * to_cam.x() + std::sin(yk) * to_cam.y()) /
      to_cam.head<2>().norm();
    if (cos_view > std::cos(75.0 * M_PI / 180.0) && (!best || cos_view > best_cos)) {
      best = pos;
      best_cos = cos_view;
    }
  }
  return best;
}

Vector3d noise(std::mt19937 & rng, double std)
{
  std::normal_distribution<double> n(0.0, std);
  // Sequence draws by axis: constructor argument evaluation differs across architectures.
  const double x = n(rng);
  const double y = n(rng);
  const double z = n(rng);
  return Vector3d(x, y, z);
}

const tp::State & state_of(const tp::ArmorEKF & f) {return f.state;}
const tp::State & state_of(const tp::ArmorTracker & f) {return f.state();}
double other_r_of(const tp::ArmorEKF & f) {return f.other_r();}
double other_r_of(const tp::ArmorTracker & f) {return f.other_r();}
tp::ArmorEKF make(const Vector3d & m, double t, tp::ArmorEKF *)
{
  return tp::ArmorEKF(m, CAMERA, t, iso(0.05 * 0.05), ekf_params());
}
tp::ArmorTracker make(const Vector3d & m, double t, tp::ArmorTracker *)
{
  return tp::ArmorTracker(m, CAMERA, t, iso(0.05 * 0.05), tracker_params());
}

struct RunOpts
{
  unsigned seed = 0;
  double noise = NOISE_M;
  Vector3d start{3.0, 0.0, 0.3};
  double bad_start_s = 0.0;
  double yaw0 = 0.3;
  double stagger = 0.0;
};

template<typename Filter>
struct RunResult
{
  std::optional<Filter> filt;
  Vector3d centre;
  double yaw;
};

template<typename Filter>
RunResult<Filter> run(
  const Vector3d & velocity, double spin, double seconds, const RunOpts & o = {})
{
  std::mt19937 rng(o.seed);
  RunResult<Filter> res{std::nullopt, o.start, 0.3};
  for (int i = 0; i < static_cast<int>(seconds / DT); ++i) {
    const double t = i * DT;
    res.centre = o.start + velocity * t;
    res.yaw = o.yaw0 + spin * t;
    const auto seen = seen_panel(res.centre, res.yaw, o.stagger);
    if (!seen) {
      continue;
    }
    const Vector3d meas = *seen + noise(rng, t >= o.bad_start_s ? o.noise : 0.15);
    if (!res.filt) {
      res.filt.emplace(make(meas, t, static_cast<Filter *>(nullptr)));
    } else {
      res.filt->step(meas, CAMERA, t, iso(0.05 * 0.05));
    }
  }
  return res;
}

double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}

}

TEST(ArmorTracker, StationaryTargetEstimatesCentreAndNoSpin)
{
  auto r = run<tp::ArmorEKF>(Vector3d::Zero(), 0.0, 3.0);
  const auto & s = r.filt->state;
  // Only the seen panel is observable, so check it rather than the centre.
  const Vector3d panel = s.segment<3>(POS) +
    s[R] * Vector3d(std::cos(s[YAW]), std::sin(s[YAW]), 0.0);
  EXPECT_LT((panel - *seen_panel(r.centre, 0.3)).norm(), 0.03);
  EXPECT_LT(std::abs(s[W]), 1.0);
}

TEST(ArmorTracker, SpinInPlaceRecoversRateCentreAndBothRadii)
{
  const double w = 2.0 * M_PI * 1.5;
  auto r = run<tp::ArmorEKF>(Vector3d::Zero(), w, 4.0);
  const auto & s = r.filt->state;
  EXPECT_LT(std::abs(s[W] - w), 0.1 * w);
  EXPECT_LT((s.segment<2>(POS) - r.centre.head<2>()).norm(), 0.05);
  const double lo = std::min(s[R], r.filt->other_r()), hi = std::max(s[R], r.filt->other_r());
  EXPECT_LT(std::abs(lo - RY), 0.04);
  EXPECT_LT(std::abs(hi - RX), 0.04);
}

TEST(ArmorTracker, SpinDirectionIsSigned)
{
  auto r = run<tp::ArmorEKF>(Vector3d::Zero(), -2.0 * M_PI, 4.0);
  EXPECT_LT(r.filt->state[W], -0.9 * 2.0 * M_PI);
}

TEST(ArmorTracker, SpinningWhileTranslatingRecoversVelocityAndRate)
{
  const double w = 2.0 * M_PI * 1.5;
  RunOpts o;
  o.start = Vector3d(3.0, -1.5, 0.3);
  auto r = run<tp::ArmorEKF>(Vector3d(0.0, 1.0, 0.0), w, 3.0, o);
  const auto & s = r.filt->state;
  EXPECT_LT(std::abs(s[W] - w), 0.15 * w);
  EXPECT_LT(std::abs(s[VEL + 1] - 1.0), 0.3);
  EXPECT_LT((s.segment<2>(POS) - r.centre.head<2>()).norm(), 0.1);
}

TEST(ArmorTracker, HandoffStepsYawAQuarterTurnAndSwapsRadius)
{
  tp::ArmorEKF ekf(Vector3d(2.7, 0.0, 0.3), CAMERA, 0.0, iso(1e-4), ekf_params(0.30));
  ekf.state[tp::OTHER_R] = 0.24;
  ekf.state[YAW] -= 50.0 * M_PI / 180.0;
  const double yaw_before = ekf.state[YAW];
  const Vector3d k1 = tp::panel_positions(ekf.state, ekf.other_r())[1].pos;
  const auto [k, distance] = ekf.associate(k1, CAMERA);
  EXPECT_EQ(k, 1);
  EXPECT_LT(distance, 1e-9);
  EXPECT_NEAR(ekf.state[YAW], yaw_before + M_PI / 2.0, 1e-12);
  EXPECT_EQ(ekf.state[R], 0.24);
  EXPECT_EQ(ekf.other_r(), 0.30);
}

TEST(ArmorTracker, BackPanelIsNeverAssociated)
{
  tp::ArmorEKF ekf(Vector3d(2.7, 0.0, 0.3), CAMERA, 0.0, iso(1e-4), ekf_params(0.30));
  const Vector3d back = tp::panel_positions(ekf.state, ekf.other_r())[2].pos;
  EXPECT_NE(ekf.associate(back, CAMERA).first, 2);
}

TEST(ArmorTracker, PredictedDoesNotMutate)
{
  auto r = run<tp::ArmorEKF>(Vector3d(0.0, 1.0, 0.0), 6.0, 1.0);
  auto & ekf = *r.filt;
  const tp::State before = ekf.state;
  const tp::Cov P_before = ekf.P;
  const double t_before = ekf.t_sec;
  const auto [s, P] = ekf.predicted(ekf.t_sec + 0.2);
  EXPECT_GT(s[POS + 1], before[POS + 1]);
  EXPECT_GT(s[YAW], before[YAW]);
  EXPECT_EQ(ekf.state, before);
  EXPECT_EQ(ekf.P, P_before);
  EXPECT_EQ(ekf.t_sec, t_before);
}

TEST(ArmorTracker, JinkReacquiresPositionAndKeepsSpin)
{
  const double w = 2.0 * M_PI * 1.5;
  auto r = run<tp::ArmorEKF>(Vector3d::Zero(), w, 3.0);
  auto & ekf = *r.filt;
  const double t = ekf.t_sec;
  const Vector3d jumped = Vector3d(3.0, 0.8, 0.3) + Vector3d(-RX, 0.0, 0.0);
  std::vector<tp::StepResult> results;
  for (int i = 0; i < 3; ++i) {
    results.push_back(ekf.step(jumped, CAMERA, t + (i + 1) * DT, iso(0.05 * 0.05)));
  }
  EXPECT_EQ(results, (std::vector<tp::StepResult>{
    tp::StepResult::Outlier, tp::StepResult::Outlier, tp::StepResult::Reacquire}));
  EXPECT_LT(std::abs(ekf.state[POS + 1] - 0.8), 0.1);
  EXPECT_LT(std::abs(ekf.state[W] - w), 0.1 * w);
}

TEST(ArmorTracker, RadiusIsClamped)
{
  tp::ArmorEKF ekf(Vector3d(2.7, 0.0, 0.3), CAMERA, 0.0, iso(1e-4), ekf_params());
  ekf.update(Vector3d(1.0, 0.0, 0.3), iso(1e-6));
  EXPECT_GE(ekf.state[R], ekf.p.r_min);
  EXPECT_LE(ekf.state[R], ekf.p.r_max);
}

TEST(ArmorTracker, RadiusPriorControlsFreshAndReacquiredUncertainty)
{
  auto p = ekf_params();
  p.radius_prior_std = 0.02;
  const Vector3d panel(2.7, 0.0, 0.3);
  tp::ArmorEKF ekf(panel, CAMERA, 0.0, iso(1e-4), p);
  EXPECT_DOUBLE_EQ(ekf.P(R, R), 0.02 * 0.02);
  ekf.P(R, R) = 0.001;
  ekf.reacquire(panel, CAMERA, 1.0, iso(1e-4), true);
  EXPECT_DOUBLE_EQ(ekf.P(R, R), 0.001);
  ekf.reacquire(panel, CAMERA, 2.0, iso(1e-4), false);
  EXPECT_DOUBLE_EQ(ekf.P(R, R), 0.02 * 0.02);
}

TEST(ArmorTracker, InnovationDiagnosticsRetainTheGatedPreUpdateResidual)
{
  const Vector3d panel(2.7, 0.0, 0.3);
  tp::ArmorEKF ekf(panel, CAMERA, 0.0, iso(1e-4), ekf_params());
  const Vector3d measurement = panel + Vector3d(0.0, 0.0, 1.0);
  const Vector3d expected = measurement - tp::panel_positions(ekf.state, ekf.other_r())[0].pos;
  const double nis = ekf.nis(measurement, iso(1e-4));
  EXPECT_EQ(ekf.step(measurement, CAMERA, 0.0, iso(1e-4), 0.0, 1),
    tp::StepResult::Reacquire);
  EXPECT_TRUE(ekf.last_residual.isApprox(expected));
  EXPECT_DOUBLE_EQ(ekf.last_nis, nis);
  EXPECT_EQ(ekf.last_association, 0);
}

TEST(ArmorTracker, BankRecoversTheSpinAfterABadFirstSecond)
{
  const double w = 2.0 * M_PI * 1.5;
  int single = 0, bank = 0;
  for (unsigned seed = 0; seed < 8; ++seed) {
    RunOpts o;
    o.seed = seed;
    o.bad_start_s = 1.0;
    o.yaw0 = seed * 0.37;
    single += std::abs(run<tp::ArmorEKF>(Vector3d::Zero(), w, 6.0, o).filt->state[W] - w) <
      0.1 * w;
    bank += std::abs(run<tp::ArmorTracker>(Vector3d::Zero(), w, 6.0, o).filt->state()[W] - w) <
      0.1 * w;
  }
  EXPECT_GE(bank, 7);
  EXPECT_GT(bank, single);
}

TEST(ArmorTracker, BankLeadsWithTheRightSpinSign)
{
  auto r = run<tp::ArmorTracker>(Vector3d::Zero(), -2.0 * M_PI * 1.5, 4.0);
  EXPECT_LT(r.filt->state()[W], -0.9 * 2.0 * M_PI * 1.5);
}

TEST(ArmorTracker, RayCovarianceIsDepthAlongTheRayAndLateralAcross)
{
  const Matrix3d cov = tp::ray_covariance(Vector3d(3.0, 4.0, 0.4), CAMERA, 0.1, 0.02);
  const Vector3d ray = Vector3d(3.0, 4.0, 0.0) / 5.0;
  const Vector3d across = Vector3d(-4.0, 3.0, 0.0) / 5.0;
  EXPECT_NEAR(ray.dot(cov * ray), 0.01, 1e-11);
  EXPECT_NEAR(across.dot(cov * across), 0.0004, 1e-12);
  EXPECT_NEAR(cov(2, 2), 0.0004, 1e-12);
}

TEST(ArmorTracker, BankLocksSpinUnderHeavyDepthNoiseWithRayCovariance)
{
  const double w = 2.0 * M_PI * 2.0;
  int locked = 0;
  for (unsigned seed = 0; seed < 8; ++seed) {
    std::mt19937 rng(seed);
    std::normal_distribution<double> depth(0.0, 0.12);
    std::optional<tp::ArmorTracker> tracker;
    for (int i = 0; i < static_cast<int>(5.0 / DT); ++i) {
      const double t = i * DT;
      const auto seen = seen_panel(Vector3d(3.0, 0.0, 0.3), seed * 0.4 + w * t);
      if (!seen) {
        continue;
      }
      const Vector3d u = (*seen - CAMERA).normalized();
      const Vector3d meas = *seen + noise(rng, 0.03) + u * depth(rng);
      const Matrix3d cov = tp::ray_covariance(meas, CAMERA, 0.12, 0.04);
      if (!tracker) {
        tracker.emplace(meas, CAMERA, t, cov, tracker_params());
      } else {
        tracker->step(meas, CAMERA, t, cov);
      }
    }
    locked += std::abs(tracker->state()[W] - w) < 0.1 * w;
  }
  EXPECT_GE(locked, 7);
}

template<typename Filter>
double panel_error(const Filter & f, const Vector3d & centre, double yaw, double stagger)
{
  const auto implied = tp::panel_positions(state_of(f), other_r_of(f));
  double worst = 0.0;
  for (const auto & [pos, yk] : true_panels(centre, yaw, stagger)) {
    (void)yk;
    double nearest = 1e9;
    for (const auto & p : implied) {
      nearest = std::min(nearest, (p.pos - pos).norm());
    }
    worst = std::max(worst, nearest);
  }
  return worst;
}

// 7 of 8 seeds: noise alone fails some.
template<typename Filter>
int staggered_seeds_ok()
{
  const double w = 2.0 * M_PI * 1.5;
  int ok = 0;
  for (unsigned seed = 0; seed < 8; ++seed) {
    RunOpts o;
    o.seed = seed;
    o.stagger = STAGGER_M;
    auto r = run<Filter>(Vector3d::Zero(), w, 4.0, o);
    const auto & s = state_of(*r.filt);
    ok += std::abs(std::abs(s[DZ]) - STAGGER_M / 2.0) < 0.015 &&
      std::abs(s[POS + 2] - r.centre.z()) < 0.015 &&
      panel_error(*r.filt, r.centre, r.yaw, STAGGER_M) < 0.08;
  }
  return ok;
}

TEST(ArmorTracker, StaggeredSpinRecoversBothPairHeights)
{
  EXPECT_GE(staggered_seeds_ok<tp::ArmorEKF>(), 7);
  EXPECT_GE(staggered_seeds_ok<tp::ArmorTracker>(), 7);
}

TEST(ArmorTracker, FlatSpinKeepsDzNearZero)
{
  auto r = run<tp::ArmorTracker>(Vector3d::Zero(), 2.0 * M_PI * 1.5, 4.0);
  EXPECT_LT(std::abs(r.filt->state()[DZ]), 0.01);
}

TEST(ArmorTracker, OddHandoffFlipsDzAndItsCovariance)
{
  tp::ArmorEKF ekf(Vector3d(2.7, 0.0, 0.3), CAMERA, 0.0, iso(1e-4), ekf_params(0.30));
  ekf.state[DZ] = 0.04;
  ekf.P(2, DZ) = ekf.P(DZ, 2) = -1e-4;
  ekf.state[YAW] -= 50.0 * M_PI / 180.0;
  const Vector3d k1 = tp::panel_positions(ekf.state, ekf.other_r())[1].pos;
  EXPECT_NEAR(k1.z(), 0.3 - 0.04, 1e-12);
  EXPECT_EQ(ekf.associate(k1, CAMERA).first, 1);
  EXPECT_NEAR(ekf.state[DZ], -0.04, 1e-15);
  EXPECT_EQ(ekf.P(2, DZ), 1e-4);
  EXPECT_EQ(ekf.P(DZ, 2), 1e-4);
  Eigen::SelfAdjointEigenSolver<tp::Cov> eig(ekf.P);
  EXPECT_GE(eig.eigenvalues().minCoeff(), -1e-12);
}

TEST(ArmorTracker, SinglePanelFacingUpdateHoldsAStillTargetsYaw)
{
  const Vector3d seen = *seen_panel(Vector3d(3.0, 0.0, 0.3), M_PI);
  std::mt19937 rng(0);
  std::optional<tp::ArmorTracker> tracker;
  for (int i = 0; i < static_cast<int>(30.0 / DT); ++i) {
    const Vector3d meas = seen + noise(rng, 0.01);
    if (!tracker) {
      tracker.emplace(meas, CAMERA, i * DT, iso(0.05 * 0.05), tracker_params());
    } else {
      tracker->step(meas, CAMERA, i * DT, iso(0.05 * 0.05), 16.3, 3, 0.3);
    }
  }
  EXPECT_LT(std::abs(wrap(tracker->state()[YAW] - M_PI)), 0.15);
  EXPECT_LT((tracker->state().segment<2>(POS) - Eigen::Vector2d(3.0, 0.0)).norm(), 0.06);
}

TEST(ArmorTracker, HeadOnNormalIsMirrorAmbiguousAndLeavesTheFacingUpdate)
{
  auto run = [](bool with_normal, double * yaw_err) {
      const Vector3d seen = *seen_panel(Vector3d(3.0, 0.0, 0.3), M_PI);
      std::mt19937 rng(0), yaw_rng(1);
      std::normal_distribution<double> yaw_n(0.0, 0.5);
      std::optional<tp::ArmorTracker> tracker;
      const int n = static_cast<int>(30.0 / DT);
      for (int i = 0; i < n; ++i) {
        const Vector3d meas = seen + noise(rng, 0.01);
        const auto normal = with_normal ?
          std::optional<tp::YawMeasurement>(tp::YawMeasurement{M_PI + yaw_n(yaw_rng), M_PI}) :
          std::nullopt;
        if (!tracker) {
          tracker.emplace(meas, CAMERA, i * DT, iso(0.05 * 0.05), tracker_params());
          continue;
        }
        tracker->step(meas, CAMERA, i * DT, iso(0.05 * 0.05), 16.3, 3, 0.3, normal);
        EXPECT_EQ(
          tracker->best().last_normal,
          with_normal ? tp::NormalResult::Ambiguous : tp::NormalResult::None);
        *yaw_err = std::max(*yaw_err, i > n / 2 ? std::abs(wrap(tracker->state()[YAW] - M_PI)) : 0.0);
      }
      return *tracker;
    };
  double err_with = 0.0, err_without = 0.0;
  const auto a = run(true, &err_with), b = run(false, &err_without);
  EXPECT_EQ(a.state(), b.state());
  EXPECT_LT(err_with, 0.15);
}

namespace
{

struct LoneRun
{
  double yaw_err;
  tp::NormalResult last;
};

// One panel of a still target turned by `turn`; normals carry its true yaw plus noise.
LoneRun lone_turned_panel(double turn, double facing_std, bool normals, bool yaw_known)
{
  const double yaw = M_PI + turn;
  const Vector3d panel = true_panels(Vector3d(3.0, 0.0, 0.3), yaw)[0].first;
  std::mt19937 rng(0), yaw_rng(1);
  std::normal_distribution<double> yaw_n(0.0, 0.05);
  tp::ArmorEKF ekf(panel, CAMERA, 0.0, iso(0.05 * 0.05), ekf_params(RX));
  if (yaw_known) {
    ekf.state[YAW] = yaw;
    ekf.state.segment<3>(POS) = panel - RX * Vector3d(std::cos(yaw), std::sin(yaw), 0.0);
    ekf.P(YAW, YAW) = 0.05 * 0.05;
  }
  for (int i = 1; i < static_cast<int>(10.0 / DT); ++i) {
    const auto normal = normals ?
      std::optional<tp::YawMeasurement>(tp::YawMeasurement{yaw + yaw_n(yaw_rng), 0.05}) :
      std::nullopt;
    ekf.step(panel + noise(rng, 0.01), CAMERA, i * DT, iso(0.05 * 0.05), 16.3, 3, facing_std,
      normal);
  }
  return {std::abs(wrap(ekf.state[YAW] - yaw)), ekf.last_normal};
}

// Each reading is the true normal or, where mirrored(step) is true, its mirror about the line
// of sight.
LoneRun lone_panel_with_mirrors(
  double turn, double start_yaw_offset, const std::function<bool(int, std::mt19937 &)> & mirrored)
{
  const double yaw = M_PI + turn;
  const Vector3d panel = true_panels(Vector3d(3.0, 0.0, 0.3), yaw)[0].first;
  const double bearing = std::atan2(CAMERA.y() - panel.y(), CAMERA.x() - panel.x());
  const double mirror = 2.0 * bearing - yaw;
  std::mt19937 rng(0), yaw_rng(1), pick_rng(2);
  std::normal_distribution<double> yaw_n(0.0, 0.05);
  tp::ArmorEKF ekf(panel, CAMERA, 0.0, iso(0.05 * 0.05), ekf_params(RX));
  const double start = yaw + start_yaw_offset;
  ekf.state[YAW] = start;
  ekf.state.segment<3>(POS) = panel - RX * Vector3d(std::cos(start), std::sin(start), 0.0);
  ekf.P(YAW, YAW) = 0.05 * 0.05;
  for (int i = 1; i < static_cast<int>(10.0 / DT); ++i) {
    const double read = (mirrored(i, pick_rng) ? mirror : yaw) + yaw_n(yaw_rng);
    ekf.step(panel + noise(rng, 0.01), CAMERA, i * DT, iso(0.05 * 0.05), 16.3, 3, 0.3,
      tp::YawMeasurement{read, 0.05});
  }
  return {std::abs(wrap(ekf.state[YAW] - yaw)), ekf.last_normal};
}

}

TEST(ArmorTracker, LonePanelFusesAnUnambiguousNormalWithTheFacingPrior)
{
  const double turn = 40.0 * M_PI / 180.0;
  const auto facing_only = lone_turned_panel(turn, 0.3, false, true);
  const auto normal_only = lone_turned_panel(turn, 0.0, true, true);
  const auto fused = lone_turned_panel(turn, 0.3, true, true);
  EXPECT_GT(facing_only.yaw_err, 0.5);
  EXPECT_EQ(normal_only.last, tp::NormalResult::Accepted);
  EXPECT_EQ(fused.last, tp::NormalResult::Accepted);
  EXPECT_LT(normal_only.yaw_err, 0.03);
  EXPECT_LT(fused.yaw_err, 0.05);
  EXPECT_GT(fused.yaw_err, normal_only.yaw_err);
}

TEST(ArmorTracker, FreshLonePanelCannotTellATurnFromItsMirror)
{
  const auto r = lone_turned_panel(40.0 * M_PI / 180.0, 0.3, true, false);
  EXPECT_NE(r.last, tp::NormalResult::Accepted);
  EXPECT_GT(r.yaw_err, 0.5);
}

TEST(ArmorTracker, LockedLonePanelRejectsAMirroredReading)
{
  const int last_step = static_cast<int>(10.0 / DT) - 1;
  const auto r = lone_panel_with_mirrors(
    40.0 * M_PI / 180.0, 0.0, [&](int i, std::mt19937 &) {return i == last_step;});
  EXPECT_EQ(r.last, tp::NormalResult::Rejected);
  EXPECT_LT(r.yaw_err, 0.05);
}

// Known gaps, as IPPE picks the mirror about half the time: one excursion past the gate
// rejects both readings and the facing prior then holds the lone panel head-on, and a track
// that starts on the mirror is never pulled back.
TEST(ArmorTracker, LonePanelLosesItsTurnWhenHalfTheReadingsAreMirrored)
{
  const double turn = 40.0 * M_PI / 180.0;
  const auto coin = [](int, std::mt19937 & g) {return std::bernoulli_distribution(0.5)(g);};
  EXPECT_GT(lone_panel_with_mirrors(turn, 0.0, coin).yaw_err, 0.5);
  const double yaw = M_PI + turn;
  const Vector3d panel = true_panels(Vector3d(3.0, 0.0, 0.3), yaw)[0].first;
  const double bearing = std::atan2(CAMERA.y() - panel.y(), CAMERA.x() - panel.x());
  EXPECT_GT(lone_panel_with_mirrors(turn, wrap(2.0 * bearing - 2.0 * yaw), coin).yaw_err, 0.5);
}

TEST(ArmorTracker, NormalIsUsedOnlyWhenItsLineOfSightMirrorFailsTheGate)
{
  const Vector3d panel(2.7, 0.0, 0.3);
  const double bearing = std::atan2(CAMERA.y() - panel.y(), CAMERA.x() - panel.x());
  auto fresh = [&]() {
      tp::ArmorEKF ekf(panel, CAMERA, 0.0, iso(1e-4), ekf_params(0.30));
      ekf.P(YAW, YAW) = 0.05 * 0.05;
      return ekf;
    };
  auto near = fresh();
  const tp::State before = near.state;
  EXPECT_EQ(near.update_normal({bearing + 0.05, 0.1}, panel, CAMERA), tp::NormalResult::Ambiguous);
  EXPECT_EQ(near.state, before);
  auto turned = fresh();
  turned.state[YAW] = bearing + 1.2;
  EXPECT_EQ(
    turned.update_normal({bearing + 1.25, 0.05}, panel, CAMERA), tp::NormalResult::Accepted);
  EXPECT_GT(turned.state[YAW], bearing + 1.2);
  auto mirrored = fresh();
  mirrored.state[YAW] = bearing + 1.2;
  EXPECT_EQ(
    mirrored.update_normal({bearing - 1.2, 0.05}, panel, CAMERA), tp::NormalResult::Rejected);
}

TEST(ArmorTracker, AccelerationTracksBrakingUnderSpin)
{
  const double w = 2.0 * M_PI, a = -6.0;
  std::mt19937 rng(1);
  std::optional<tp::ArmorEKF> ekf;
  double vy = 4.0;
  for (int i = 0; i < static_cast<int>(1.2 / DT); ++i) {
    const double t = i * DT;
    const double pre = std::max(0.0, t - 0.6);
    vy = 4.0 + a * pre;
    const Vector3d centre(3.0, -2.0 + 4.0 * t + 0.5 * a * pre * pre, 0.3);
    const auto seen = seen_panel(centre, 0.3 + w * t);
    if (!seen) {
      continue;
    }
    const Vector3d meas = *seen + noise(rng, 0.01);
    if (!ekf) {
      tp::EkfParams p = ekf_params();
      p.spin_prior = w;
      p.spin_prior_std = 0.5;
      p.q_jerk = 3.0;
      p.accel_tau_s = 1.0;
      ekf.emplace(meas, CAMERA, t, iso(0.03 * 0.03), p);
    } else {
      ekf->step(meas, CAMERA, t, iso(0.03 * 0.03));
    }
  }
  EXPECT_LT(ekf->state[ACC + 1], 0.5 * a);
  EXPECT_LT(std::abs(ekf->state[VEL + 1] - vy), 0.5);
}

TEST(ArmorTracker, ZeroJerkIsConstantVelocity)
{
  tp::ArmorEKF ekf(Vector3d(2.7, 0.0, 0.3), CAMERA, 0.0, iso(1e-4), ekf_params(0.30));
  ekf.state.segment<3>(ACC) = Vector3d(5.0, 5.0, 5.0);
  const auto [s, P] = ekf.predicted(0.5);
  (void)P;
  EXPECT_LT((s.segment<3>(POS) - ekf.state.segment<3>(POS)).norm(), 1e-12);
  EXPECT_LT((s.segment<3>(VEL) - ekf.state.segment<3>(VEL)).norm(), 1e-12);
  EXPECT_TRUE((ekf.P.block<3, 3>(ACC, ACC).isZero(0.0)));
}

namespace
{

std::vector<std::tuple<double, bool, tp::State>> parked_then(
  const std::function<std::pair<Vector3d, double>(double)> & motion, unsigned seed = 0)
{
  std::mt19937 rng(seed);
  std::optional<tp::ArmorTracker> tracker;
  std::vector<std::tuple<double, bool, tp::State>> log;
  for (int i = 0; i < static_cast<int>(4.0 / DT); ++i) {
    const double t = i * DT;
    const auto [centre, yaw] = motion(std::max(0.0, t - 3.0));
    const Vector3d meas = *seen_panel(centre, yaw) + noise(rng, NOISE_M);
    if (!tracker) {
      tp::TrackerParams p = tracker_params();
      p.ekf.q_jerk = 3.0;
      p.ekf.accel_tau_s = 1.0;
      tracker.emplace(meas, CAMERA, t, iso(NOISE_M * NOISE_M), p);
    } else {
      tracker->step(meas, CAMERA, t, iso(NOISE_M * NOISE_M), 16.3, 3, 0.3);
    }
    log.emplace_back(t, tracker->best().p.still, tracker->state());
  }
  return log;
}

}

TEST(ArmorTracker, ParkedTargetIsLedByTheStillHypothesis)
{
  const auto log = parked_then([](double) {return std::make_pair(Vector3d(3.0, 0.0, 0.3), M_PI);});
  for (const auto & [t, still, s] : log) {
    if (t > 1.0 && t < 3.0) {
      EXPECT_TRUE(still) << "t=" << t;
      EXPECT_TRUE(s.segment<3>(VEL).isZero(0.0) && s.segment<3>(ACC).isZero(0.0) && s[W] == 0.0);
    }
  }
}

TEST(ArmorTracker, ParkedTargetThatDrivesOffLeavesTheStillHypothesisFast)
{
  const auto log = parked_then(
    [](double t) {return std::make_pair(Vector3d(3.0, 3.0 * t * t, 0.3), M_PI);});
  std::optional<double> left;
  for (const auto & [t, still, s] : log) {
    (void)s;
    if (t >= 3.0 && !still) {
      left = t;
      break;
    }
  }
  ASSERT_TRUE(left.has_value());
  EXPECT_LT(*left - 3.0, 0.3);
}

TEST(ArmorTracker, SpinningInPlaceIsNeverLedByTheStillHypothesis)
{
  auto r = run<tp::ArmorTracker>(Vector3d::Zero(), 2.0 * M_PI * 1.5, 4.0);
  EXPECT_FALSE(r.filt->best().p.still);
}

TEST(ArmorTracker, OddHandoffTransformsFullPairCovarianceAndGeometry)
{
  tp::ArmorEKF ekf(Vector3d(2.7, 0.0, 0.3), CAMERA, 0.0, iso(1e-4), ekf_params(0.30));
  ekf.state[tp::OTHER_R] = 0.24;
  ekf.state[DZ] = 0.04;
  ekf.state[YAW] -= 50.0 * M_PI / 180.0;
  tp::Cov a = tp::Cov::Identity();
  a(R, POS) = 0.12;
  a(tp::OTHER_R, YAW) = 0.23;
  a(DZ, R) = 0.14;
  a(DZ, tp::OTHER_R) = -0.17;
  ekf.P = a * a.transpose();
  const auto panels = tp::panel_positions(ekf.state, ekf.other_r());
  tp::Cov transform = tp::Cov::Identity();
  transform.row(R).swap(transform.row(tp::OTHER_R));
  transform(DZ, DZ) = -1.0;
  const tp::Cov expected = transform * ekf.P * transform.transpose();
  ASSERT_EQ(ekf.associate(panels[1].pos, CAMERA).first, 1);
  EXPECT_TRUE(ekf.P.isApprox(expected, 1e-12));
  const auto after = tp::panel_positions(ekf.state, ekf.other_r());
  for (int k = 0; k < 4; ++k) {
    EXPECT_LT((after[k].pos - panels[(k + 1) % 4].pos).norm(), 1e-12);
  }
}

TEST(ArmorTracker, OtherRadiusPredictionAndReacquisitionKeepUncertainty)
{
  auto params = ekf_params(0.30);
  tp::ArmorEKF ekf(Vector3d(2.7, 0.0, 0.3), CAMERA, 0.0, iso(1e-4), params);
  ekf.state[tp::OTHER_R] = 0.24;
  ekf.P(tp::OTHER_R, tp::OTHER_R) = 0.003;
  ekf.P(R, tp::OTHER_R) = ekf.P(tp::OTHER_R, R) = 0.0002;
  const auto [state, covariance] = ekf.predicted(1.0);
  EXPECT_DOUBLE_EQ(state[tp::OTHER_R], 0.24);
  EXPECT_NEAR(covariance(tp::OTHER_R, tp::OTHER_R), 0.0034, 1e-12);
  ekf.reacquire(Vector3d(2.7, 0.0, 0.3), CAMERA, 1.0, iso(1e-4));
  EXPECT_DOUBLE_EQ(ekf.other_r(), 0.24);
  EXPECT_DOUBLE_EQ(ekf.P(tp::OTHER_R, tp::OTHER_R), 0.003);
  EXPECT_DOUBLE_EQ(ekf.P(R, tp::OTHER_R), 0.0002);
}

TEST(ArmorTracker, FacingUpdateConstrainsBothCorrelatedRadii)
{
  tp::ArmorEKF ekf(Vector3d(2.7, 0.0, 0.3), CAMERA, 0.0, iso(1e-4), ekf_params());
  ekf.state[YAW] -= 1.0;
  ekf.P.setIdentity();
  ekf.P(R, YAW) = ekf.P(YAW, R) = -0.4;
  ekf.P(tp::OTHER_R, YAW) = ekf.P(YAW, tp::OTHER_R) = 0.4;
  ekf.update_facing(CAMERA, 0.1);
  EXPECT_GE(ekf.state[R], ekf.p.r_min);
  EXPECT_LE(ekf.state[R], ekf.p.r_max);
  EXPECT_GE(ekf.other_r(), ekf.p.r_min);
  EXPECT_LE(ekf.other_r(), ekf.p.r_max);
}

TEST(ArmorTracker, BankFollowsAMatchSpinUp)
{
  const double omega = 3.0 * M_PI, accel = 20.0, start = 1.0, ramp = omega / accel;
  auto lag = [&](double q_yaw_accel) {
      double error = 0.0;
      for (unsigned seed = 0; seed < 8; ++seed) {
        tp::TrackerParams p{ekf_params()};
        p.ekf.q_yaw_accel = q_yaw_accel;
        std::mt19937 rng(seed);
        std::optional<tp::ArmorTracker> tracker;
        const Vector3d centre(3.0, 0.0, 0.3);
        for (int i = 0; i < static_cast<int>((start + ramp + 0.5) / DT); ++i) {
          const double t = i * DT, ts = std::max(0.0, t - start);
          const double yaw = 0.3 + seed * 0.37 +
            (ts < ramp ? accel * ts * ts / 2.0 : omega * (ts - ramp / 2.0));
          const auto seen = seen_panel(centre, yaw);
          if (!seen) {
            continue;
          }
          const Vector3d meas = *seen + noise(rng, NOISE_M);
          if (!tracker) {
            tracker.emplace(meas, CAMERA, t, iso(0.05 * 0.05), p);
          } else {
            tracker->step(meas, CAMERA, t, iso(0.05 * 0.05));
          }
        }
        error += std::abs(tracker->state()[W] - omega) / 8.0;
      }
      return error;
    };
  const double before = lag(5.0), now = lag(tp::EkfParams{}.q_yaw_accel);
  EXPECT_LT(now, 0.6 * before) << before << " -> " << now;
}

namespace
{

struct NormalRun
{
  double lock_s;
  double yaw_err;
  int rejected;
};

// yaw_noise < 0: no normals. flip_p: chance of IPPE's mirrored normal.
NormalRun normal_run(unsigned seed, double w, double yaw_noise, double flip_p = 0.0)
{
  std::mt19937 rng(seed);
  std::normal_distribution<double> yaw_n(0.0, std::max(yaw_noise, 0.0));
  std::uniform_real_distribution<double> u(0.0, 1.0);
  const Vector3d centre(3.0, 0.0, 0.3);
  const double seconds = 4.0;
  std::optional<tp::ArmorTracker> tracker;
  std::optional<double> lock_s;
  double yaw_err = 0.0;
  int n_err = 0;
  for (int i = 0; i < static_cast<int>(seconds / DT); ++i) {
    const double t = i * DT, yaw = seed * 0.7 + w * t;
    std::vector<std::pair<Vector3d, double>> seen;
    for (const auto & [pos, yk] : true_panels(centre, yaw)) {
      const Vector3d to_cam = CAMERA - pos;
      if ((std::cos(yk) * to_cam.x() + std::sin(yk) * to_cam.y()) / to_cam.head<2>().norm() >
        std::cos(75.0 * M_PI / 180.0)) {seen.emplace_back(pos, yk);}
    }
    for (const auto & [pos, yk] : seen) {
      const Vector3d meas = pos + noise(rng, NOISE_M);
      std::optional<tp::YawMeasurement> normal;
      if (yaw_noise >= 0.0) {
        const double bearing = std::atan2(CAMERA.y() - pos.y(), CAMERA.x() - pos.x());
        const double measured = u(rng) < flip_p ? 2.0 * bearing - yk : yk;
        normal = tp::YawMeasurement{measured + yaw_n(rng), std::max(yaw_noise, 0.05)};
      }
      if (!tracker) {
        tracker.emplace(meas, CAMERA, t, iso(0.05 * 0.05), tracker_params());
        continue;
      }
      tracker->step(meas, CAMERA, t, iso(0.05 * 0.05), 16.3, 3,
        seen.size() == 1 ? 0.3 : 0.0, normal);
    }
    if (!tracker) {continue;}
    const bool locked = std::abs(tracker->state()[W] - w) < 0.1 * std::abs(w);
    lock_s = locked ? lock_s.value_or(t) : std::optional<double>();
    if (t >= seconds - 1.0) {
      const double e = std::fmod(tracker->state()[YAW] - yaw, M_PI / 2.0);
      yaw_err += std::abs(std::remainder(e, M_PI / 2.0));
      ++n_err;
    }
  }
  return {lock_s.value_or(seconds), yaw_err / n_err, tracker->best().n_normal_rejected};
}

}

TEST(ArmorTracker, MeasuredNormalsLockSpinAndYawFaster)
{
  double lock_without = 0.0, lock_with = 0.0, yaw_without = 0.0, yaw_with = 0.0;
  for (unsigned seed = 0; seed < 8; ++seed) {
    const auto a = normal_run(seed, 10.0, -1.0), b = normal_run(seed, 10.0, 0.1);
    lock_without += a.lock_s / 8.0;
    lock_with += b.lock_s / 8.0;
    yaw_without += a.yaw_err / 8.0;
    yaw_with += b.yaw_err / 8.0;
    EXPECT_LT(b.lock_s, 2.0) << "seed " << seed;
  }
  EXPECT_LT(lock_with, 0.75 * lock_without);
  // Near head-on a normal and its mirror both fit, so those are skipped.
  EXPECT_LT(yaw_with, 0.85 * yaw_without);
  EXPECT_LT(yaw_with, 0.06);
}

TEST(ArmorTracker, FlippedNormalIsGatedOut)
{
  tp::ArmorEKF ekf(Vector3d(2.7, 0.0, 0.3), CAMERA, 0.0, iso(1e-4), ekf_params(0.30));
  ekf.P(YAW, YAW) = 0.05 * 0.05;
  const tp::State before = ekf.state;
  EXPECT_FALSE(ekf.update_yaw({before[YAW] + 80.0 * M_PI / 180.0, 0.1}));
  EXPECT_EQ(ekf.state, before);
  EXPECT_GT(ekf.last_yaw_nis, 10.83);
  EXPECT_TRUE(ekf.update_yaw({before[YAW] + 0.1, 0.1}));
  EXPECT_GT(ekf.state[YAW], before[YAW]);
}

TEST(ArmorTracker, FlippedNormalsAreRejectedAndDoNotDragTheSpin)
{
  int rejected = 0;
  for (unsigned seed = 0; seed < 4; ++seed) {
    const auto r = normal_run(seed, 10.0, 0.1, 0.2);
    rejected += r.rejected;
    EXPECT_LT(r.lock_s, 2.5) << "seed " << seed;
    EXPECT_LT(r.yaw_err, 0.08) << "seed " << seed;
  }
  EXPECT_GT(rejected, 20);
}

TEST(ArmorTracker, NoNormalIsTodaysBehaviour)
{
  auto run_bank = [](bool explicit_none) {
      std::mt19937 rng(3);
      std::optional<tp::ArmorTracker> tracker;
      for (int i = 0; i < static_cast<int>(2.0 / DT); ++i) {
        const auto seen = seen_panel(Vector3d(3.0, 0.0, 0.3), 9.0 * i * DT);
        if (!seen) {continue;}
        const Vector3d meas = *seen + noise(rng, NOISE_M);
        if (!tracker) {
          tracker.emplace(meas, CAMERA, i * DT, iso(0.05 * 0.05), tracker_params());
        } else if (explicit_none) {
          tracker->step(meas, CAMERA, i * DT, iso(0.05 * 0.05), 16.3, 3, 0.3, std::nullopt);
        } else {
          tracker->step(meas, CAMERA, i * DT, iso(0.05 * 0.05), 16.3, 3, 0.3);
        }
      }
      return *tracker;
    };
  const auto a = run_bank(false), b = run_bank(true);
  EXPECT_EQ(a.state(), b.state());
  EXPECT_EQ(a.scores, b.scores);
  EXPECT_EQ(a.best().last_normal, tp::NormalResult::None);
  EXPECT_EQ(a.best().n_normal_rejected, 0);
}

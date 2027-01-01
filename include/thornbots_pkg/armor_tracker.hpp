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

#ifndef THORNBOTS_PKG__ARMOR_TRACKER_HPP_
#define THORNBOTS_PKG__ARMOR_TRACKER_HPP_

#include <array>
#include <optional>
#include <utility>
#include <vector>

#include "Eigen/Dense"

namespace thornbots_pkg
{

constexpr int POS = 0, VEL = 3, ACC = 6;
constexpr int YAW = 9, W = 10, R = 11, DZ = 12;
constexpr int OTHER_R = 13;
constexpr int N_STATE = 14;
constexpr double DZ_MAX = 0.15;  // m
constexpr double BACK_FACING_COS = -0.3;  // at 0, edge-on panels get mis-assigned

using State = Eigen::Matrix<double, N_STATE, 1>;
using Cov = Eigen::Matrix<double, N_STATE, N_STATE>;
using Eigen::Matrix3d;
using Eigen::Vector3d;

Matrix3d ray_covariance(
  const Vector3d & panel_pos, const Vector3d & camera_pos, double depth_std, double lateral_std);

struct Panel
{
  int k;
  double yaw;
  Vector3d pos;
};

std::array<Panel, 4> panel_positions(const State & state, double other_r);

// q_accel m/s^2, q_jerk m/s^3, q_yaw_accel rad/s^2, q_radius and q_still_pos m/sqrt(s).
struct EkfParams
{
  double radius = 0.27;
  double q_accel = 2.0;
  double q_yaw_accel = 10.0;
  double q_radius = 0.02;
  double radius_prior_std = 0.05;
  double r_min = 0.18;
  double r_max = 0.45;
  double spin_prior = 0.0;
  double spin_prior_std = 8.0;
  double q_dz = 0.005;
  double dz_prior_std = 0.05;
  double q_jerk = 0.0;
  double accel_tau_s = 0.5;
  double accel_prior_std = 6.0;
  bool still = false;
  double q_still_pos = 0.02;
  double q_still_yaw = 0.05;
};

enum class StepResult { Update, Outlier, Reacquire };

struct YawMeasurement
{
  double yaw;
  double std;
  double gate_nis = 10.83;
};

enum class NormalResult { None, Accepted, Rejected, Ambiguous };

class ArmorEKF
{
public:
  ArmorEKF(
    const Vector3d & panel_pos, const Vector3d & camera_pos, double t_sec,
    const Matrix3d & pos_var, const EkfParams & params);

  void reacquire(
    const Vector3d & panel_pos, const Vector3d & camera_pos, double t_sec,
    const Matrix3d & pos_var, bool keep_spin = true);
  void pin_still();
  std::pair<State, Cov> predicted(double t_sec) const;
  void predict(double t_sec);
  std::pair<int, double> associate(const Vector3d & panel_pos, const Vector3d & camera_pos);
  StepResult step(
    const Vector3d & panel_pos, const Vector3d & camera_pos, double t_sec,
    const Matrix3d & pos_var, double gate_nis = 16.3, int max_outliers = 3,
    double facing_std = 0.0, const std::optional<YawMeasurement> & normal = std::nullopt);
  void update_facing(const Vector3d & camera_pos, double std);
  bool update_yaw(const YawMeasurement & m);
  // Skips the normal while its mirror about the line of sight (IPPE's other pose) also fits.
  NormalResult update_normal(
    const YawMeasurement & m, const Vector3d & panel_pos, const Vector3d & camera_pos);
  double yaw_innovation(const YawMeasurement & m);
  void update(const Vector3d & panel_pos, const Matrix3d & pos_var);
  double nis(const Vector3d & panel_pos, const Matrix3d & pos_var) const;

  EkfParams p;
  State state;
  Cov P;
  double other_r() const {return state[OTHER_R];}
  double t_sec;
  int n_outliers = 0;
  double last_nis = 0.0;
  double last_logdet = 0.0;
  Vector3d last_residual = Vector3d::Zero();
  int last_association = -1;
  NormalResult last_normal = NormalResult::None;
  double last_yaw_nis = 0.0, last_yaw_logvar = 0.0;
  int n_normal_rejected = 0;

private:
  std::pair<Cov, Cov> transition(double dt) const;
  std::pair<double, double> innovation(const Vector3d & panel_pos, const Matrix3d & pos_var) const;
};

struct TrackerParams
{
  EkfParams ekf;
  std::vector<double> spin_priors{0.0, 7.0, -7.0, 13.0, -13.0};
  double prior_std = 3.0;
  double alpha = 0.03;
  double reseed_margin = 3.0;
  double reseed_after_s = 1.0;
  double switch_margin = 1.0;
  double switch_after_s = 0.5;
  bool still = true;
  double still_margin = 0.25;
  double still_exit_llr = 15.0;
};

class ArmorTracker
{
public:
  ArmorTracker(
    const Vector3d & panel_pos, const Vector3d & camera_pos, double t_sec,
    const Matrix3d & pos_var, const TrackerParams & params);

  StepResult step(
    const Vector3d & panel_pos, const Vector3d & camera_pos, double t_sec,
    const Matrix3d & pos_var, double gate_nis = 16.3, int max_outliers = 3,
    double facing_std = 0.0, const std::optional<YawMeasurement> & normal = std::nullopt);

  const ArmorEKF & best() const {return filters[lead];}
  const State & state() const {return best().state;}
  double other_r() const {return best().other_r();}
  std::pair<State, Cov> predicted(double t_sec) const {return best().predicted(t_sec);}

  TrackerParams p;
  std::vector<ArmorEKF> filters;
  std::vector<double> scores;
  std::vector<std::optional<double>> worse_since;
  size_t lead = 0;

private:
  double still_cusum_ = 0.0;
  std::optional<std::pair<size_t, double>> challenger_;
};

}

#endif

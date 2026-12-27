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

// Track the selected robot as a spinning 4-panel armor model.
// /cv/robot_panels (target_selector's robot, winner first) -> /cv/target_state
// (TargetState, odom), from armor_tracker.hpp's ArmorTracker. Capture time is
// the detection stamp less camera_latency_s; each detection waits (up to
// tf_max_wait_s) for the camera's TF at that time, and the state is predicted
// to its publish time and stamped with it. /cv/tracker/measurement echoes each
// folded-in detection's header, so a bench can pace on the tracker's input.
// See README.md's ### target_tracker.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <numeric>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "dji_serial_bridge/msg/panel_detection.hpp"
#include "dji_serial_bridge/msg/panel_detection_array.hpp"
#include "dji_serial_bridge/msg/target_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "thornbots_pkg/armor_tracker.hpp"
#include "thornbots_pkg/target_confidence.hpp"
#include "thornbots_pkg/target_tracker_node.hpp"

namespace thornbots_pkg
{

using dji_serial_bridge::msg::PanelDetectionArray;
using dji_serial_bridge::msg::TargetState;
using namespace std::chrono_literals;

class TargetTracker : public rclcpp::Node
{
public:
  explicit TargetTracker(const rclcpp::NodeOptions & options)
  : Node("target_tracker", options)
  {
    robot_panels_topic_ = declare_parameter("robot_panels_topic", std::string("/cv/robot_panels"));
    output_topic_ = declare_parameter("output_topic", std::string("/cv/tracker/target_state"));
    measurement_topic_ = declare_parameter(
      "measurement_topic", std::string("/cv/tracker/measurement"));
    odom_frame_ = declare_parameter("odom_frame", std::string("odom"));
    pose_latency_s_ = declare_parameter("pose_latency_s", 0.01);
    // Unmeasured on hardware (../../docs/ROADMAP.md, track B); match the emulator's in sim.
    camera_latency_s_ = declare_parameter("camera_latency_s", 0.0);
    track_max_gap_s_ = declare_parameter("track_max_gap_s", 0.5);
    confidence_tau_s_ = declare_parameter("confidence_decay_tau_s", 0.60);
    decay_confidence(0.0, 0.0, confidence_tau_s_);
    // How long a detection waits for the camera's TF at its capture time
    // before it is dropped; never matched to a newer pose. See README.md.
    tf_max_wait_s_ = declare_parameter("tf_max_wait_s", 0.25);
    // Simulation only (0 = off): wait until TF is this far past the capture query.
    tf_lookahead_s_ = declare_parameter("tf_lookahead_s", 0.0);
    // Lockstep simulation only: model the update as taking process_delay_s of sim time
    // (rounded up to process_align_s), run at that sim time and stamp it so, instead of
    // whenever the TF happens to arrive. Negative keeps the arrival-driven behavior.
    process_delay_s_ = declare_parameter("process_delay_s", -1.0);
    process_align_s_ = declare_parameter("process_align_s", 0.001);
    params_.ekf.radius = declare_parameter("panel_radius_m", 0.27);  // both pairs, initial
    meas_noise_base_m_ = declare_parameter("meas_noise_base_m", 0.03);
    meas_noise_range_coeff_ = declare_parameter("meas_noise_range_coeff", 0.01);  // * range^2
    meas_noise_lateral_m_ = declare_parameter("meas_noise_lateral_m", 0.04);  // across the ray
    params_.ekf.q_accel = declare_parameter("process_noise_accel", 2.0);  // m/s^2, centre
    // White jerk (m/s^3) on a Singer acceleration decaying over
    // accel_time_constant_s; kept well under the spin's bandwidth.
    params_.ekf.q_jerk = declare_parameter("process_noise_jerk", 3.0);
    params_.ekf.accel_tau_s = declare_parameter("accel_time_constant_s", 1.0);
    // A panel seen alone faces the camera within about this (rad).
    single_panel_yaw_std_ = declare_parameter("single_panel_yaw_std", 0.3);
    // Fold in PanelDetection.normal's yaw when has_normal (else the facing update);
    // std = max(normal_yaw_std, floor), chi-square(1) gate against a flipped pose.
    use_measured_normal_ = declare_parameter("use_measured_normal", true);
    normal_yaw_std_floor_ = declare_parameter("normal_yaw_std_floor", 0.05);  // rad
    normal_gate_nis_ = declare_parameter("normal_gate_nis", 10.83);  // 99.9%
    params_.ekf.q_yaw_accel = declare_parameter(
      "process_noise_yaw_accel", params_.ekf.q_yaw_accel);  // rad/s^2
    params_.ekf.q_radius = declare_parameter("process_noise_radius", 0.02);  // m/sqrt(s)
    params_.ekf.radius_prior_std = declare_parameter("radius_prior_std", 0.05);  // m
    log_innovations_ = declare_parameter("log_innovations", false);
    // A parked, non-spinning hypothesis; hands the lead back once the summed
    // log-likelihood ratio passes still_exit_llr. See README.md.
    params_.still = declare_parameter("still_hypothesis", true);
    params_.ekf.q_still_pos = declare_parameter("still_process_noise_pos", 0.02);
    params_.ekf.q_still_yaw = declare_parameter("still_process_noise_yaw", 0.05);
    params_.still_exit_llr = declare_parameter("still_exit_llr", 15.0);
    // chi-square(3) gate; max_outliers in a row re-seed the position.
    gate_nis_ = declare_parameter("gate_nis", 16.3);
    max_outliers_ = static_cast<int>(declare_parameter("max_outliers", 3));

    // The listener's own callback group and thread: a slow update can't back
    // up /tf, and lookups here never block. See README.md.
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this, true);

    pub_ = create_publisher<TargetState>(output_topic_, 10);
    measurement_pub_ = create_publisher<std_msgs::msg::Header>(measurement_topic_, 10);
    // Set by the estimation bench only: echo each /clock update once now()
    // reads it, so a lockstep bench sends detections only after it lands.
    const auto clock_ack_topic = declare_parameter("clock_ack_topic", std::string(""));
    // Lockstep: a Header carrying a detection's stamp when it produces no TargetState
    // (empty frame, or dropped for missing TF); otherwise the bridge's TX ack answers.
    const auto none_topic = declare_parameter("target_state_none_topic", std::string(""));
    if (!none_topic.empty()) {
      none_pub_ = create_publisher<std_msgs::msg::Header>(none_topic, 100);
    }
    if (!clock_ack_topic.empty()) {
      clock_ack_pub_ = create_publisher<std_msgs::msg::Header>(clock_ack_topic, 10);
      rcl_jump_threshold_t every_update{};
      every_update.min_forward.nanoseconds = 1;
      clock_jump_ = get_clock()->create_jump_callback(
        nullptr, [this](const rcl_time_jump_t &) {
          std_msgs::msg::Header h;
          h.stamp = now();
          clock_ack_pub_->publish(h);
        }, every_update);
    }
    sub_ =create_subscription<PanelDetectionArray>(
      robot_panels_topic_, 10, [this](PanelDetectionArray::ConstSharedPtr msg) {
        if (!msg->detections.empty() || process_delay_s_ >= 0.0 || tracker_) {
          // With a processing delay an empty frame waits its turn too, so its none-mark
          // cannot reach a lockstep chain before an earlier frame's TargetState.
          waiting_.emplace_back(msg, now());
          drain();
        } else {
          publish_empty(*msg, now());
        }
      });
    // Wall-clock retries: a bench that holds sim time until this node
    // publishes would never let a sim-time retry fire.
    drain_timer_ = create_wall_timer(5ms, [this]() {drain();});
    log_timer_ = rclcpp::create_timer(this, get_clock(), 5s, [this]() {log_tf_waits();});

    RCLCPP_INFO(
      get_logger(),
      "target_tracker ready (C++)\n  %s -> %s (frame=%s)\n  pose_latency_s=%.3f "
      "camera_latency_s=%.3f track_max_gap_s=%.2f tf_max_wait_s=%.2f\n  panel_radius_m=%.2f",
      robot_panels_topic_.c_str(), output_topic_.c_str(), odom_frame_.c_str(), pose_latency_s_,
      camera_latency_s_, track_max_gap_s_, tf_max_wait_s_, params_.ekf.radius);
  }

private:
  rclcpp::Time capture_time(const PanelDetectionArray & msg) const
  {
    return rclcpp::Time(msg.header.stamp, get_clock()->get_clock_type()) -
           rclcpp::Duration::from_seconds(camera_latency_s_);
  }

  // Process waiting detections, oldest first, once TF covers each capture time.
  void drain()
  {
    while (!waiting_.empty()) {
      const auto & [msg, arrival] = waiting_.front();
      std::optional<rclcpp::Time> due;
      if (process_delay_s_ >= 0.0) {
        const int64_t align = std::max<int64_t>(
          static_cast<int64_t>(process_align_s_ * 1e9), 1);
        const int64_t at = capture_time(*msg).nanoseconds() +
          static_cast<int64_t>(process_delay_s_ * 1e9);
        due = rclcpp::Time((at + align - 1) / align * align, get_clock()->get_clock_type());
        if (now() < *due) {
          return;
        }
      }
      if (msg->detections.empty()) {
        publish_empty(*msg, due.value_or(now()));
        waiting_.pop_front();
        continue;
      }
      const double waited_s = (now() - arrival).seconds();
      const std::string camera_frame =
        msg->header.frame_id.empty() ? "camera" : msg->header.frame_id;
      const rclcpp::Time query = capture_time(*msg) +
        rclcpp::Duration::from_seconds(pose_latency_s_);
      std::string error;
      // A sample exactly at the query is interpolated at ratio 0 (1 ulp off) once a newer one
      // has arrived, so a lockstep run waits until one has.
      if (tf_lookahead_s_ > 0.0 && waited_s <= tf_max_wait_s_ &&
        tf_behind(camera_frame, query + rclcpp::Duration::from_seconds(tf_lookahead_s_)))
      {
        return;
      }
      auto tf = lookup(camera_frame, query, error);
      if (!tf) {
        if (waited_s <= tf_max_wait_s_ && tf_behind(camera_frame, query)) {
          return;  // TF hasn't reached the capture time yet
        }
        // The listener thread may have caught up since the first lookup.
        tf = lookup(camera_frame, query, error);
      }
      if (!tf) {
        ++tf_drops_;
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "TF %s<-%s at capture %.3f unavailable after %.3f s (tf_max_wait_s=%.2f) -- "
          "dropping: %s", odom_frame_.c_str(), camera_frame.c_str(), query.seconds(), waited_s,
          tf_max_wait_s_, error.c_str());
        const auto stamp = capture_time(*msg);
        const auto id = msg->detections.front().robot_track_id;
        if (!track_id_ || id != *track_id_ || (last_stamp_ &&
          (stamp < *last_stamp_ || (stamp - *last_stamp_).seconds() > track_max_gap_s_)))
        {
          TargetState status;
          status.header.stamp = due.value_or(now());
          status.header.frame_id = odom_frame_;
          status.detection_stamp = stamp;
          status.input_stamp = msg->header.stamp;
          status.robot_track_id = id;
          status.reset = true;
          tracker_.reset(); track_id_.reset(); last_output_.reset();
          confidence_.reset(); detection_stamp_.reset(); n_updates_ = 0;
          pub_->publish(status);
        } else {
          mark_none(msg->header);
        }
        waiting_.pop_front();
        continue;
      }
      const auto next = msg;
      waiting_.pop_front();
      tf_waits_.push_back(waited_s);
      update(*next, *tf, due);
    }
  }

  void mark_none(const std_msgs::msg::Header & header)
  {
    if (none_pub_) {none_pub_->publish(header);}
  }

  void publish_empty(const PanelDetectionArray & msg, const rclcpp::Time & at)
  {
    auto out = last_output_.value_or(TargetState{});
    if (!last_output_) {
      out.header.stamp = at;
      out.header.frame_id = odom_frame_;
      out.detection_stamp = capture_time(msg);
      out.selected_track = false;
    }
    out.reset = false;
    out.input_stamp = msg.header.stamp;
    // Empty input carries the held model's true time; it is not new evidence.
    if (last_stamp_ && ((at - *last_stamp_).seconds() > track_max_gap_s_ ||
      at < rclcpp::Time(out.header.stamp, at.get_clock_type())))
    {
      out.selected_track = false;
      out.valid = false;
      out.reset = true;
      out.header.stamp = at;
      out.detection_stamp = capture_time(msg);
      tracker_.reset();
      confidence_.reset();
      detection_stamp_.reset();
      track_id_.reset();
      last_output_.reset();
    }
    pub_->publish(out);
  }

  std::optional<geometry_msgs::msg::TransformStamped> lookup(
    const std::string & camera_frame, const rclcpp::Time & query, std::string & error) const
  {
    try {
      return tf_buffer_->lookupTransform(odom_frame_, camera_frame, query);
    } catch (const tf2::TransformException & ex) {
      error = ex.what();
      return std::nullopt;
    }
  }

  // True if the newest camera TF is older than query (worth waiting for).
  bool tf_behind(const std::string & camera_frame, const rclcpp::Time & query) const
  {
    try {
      const auto newest = tf_buffer_->lookupTransform(
        odom_frame_, camera_frame, tf2::TimePointZero);
      return rclcpp::Time(newest.header.stamp, query.get_clock_type()) < query;
    } catch (const tf2::TransformException &) {
      return true;  // no TF yet at all: the tree may still be coming up
    }
  }

  void log_tf_waits()
  {
    if (normals_accepted_ + normals_rejected_ > 0) {
      RCLCPP_INFO(
        get_logger(), "measured normals: %d accepted, %d rejected by normal_gate_nis",
        normals_accepted_, normals_rejected_);
      normals_accepted_ = normals_rejected_ = 0;
    }
    if (tf_waits_.empty() && tf_drops_ == 0) {
      return;
    }
    auto mean = [](const std::vector<double> & v) {
        return v.empty() ? 0.0 : std::accumulate(v.begin(), v.end(), 0.0) / v.size();
      };
    auto max = [](const std::vector<double> & v) {
        return v.empty() ? 0.0 : *std::max_element(v.begin(), v.end());
      };
    RCLCPP_INFO(
      get_logger(), "camera TF wait over %zu detections: mean %.3f s, max %.3f s; dropped %d; "
      "capture to update mean %.3f s, max %.3f s", tf_waits_.size(), mean(tf_waits_),
      max(tf_waits_), tf_drops_, mean(lags_), max(lags_));
    tf_waits_.clear();
    lags_.clear();
    tf_drops_ = 0;
  }

  // The panel normal's yaw in odom; none when unusable or near vertical.
  std::optional<YawMeasurement> measured_normal(
    const dji_serial_bridge::msg::PanelDetection & det, const Eigen::Matrix3d & rot) const
  {
    if (!use_measured_normal_ || !det.has_normal || !std::isfinite(det.normal_yaw_std)) {
      return std::nullopt;
    }
    const Vector3d n = rot * Vector3d(det.normal.x, det.normal.y, det.normal.z);
    if (!n.allFinite() || n.head<2>().norm() < 0.3 * n.norm()) {
      return std::nullopt;
    }
    return YawMeasurement{std::atan2(n.y(), n.x()),
      std::max<double>(det.normal_yaw_std, normal_yaw_std_floor_), normal_gate_nis_};
  }

  void update(
    const PanelDetectionArray & msg, const geometry_msgs::msg::TransformStamped & tf,
    const std::optional<rclcpp::Time> & due)
  {
    const auto & first = msg.detections.front();
    const rclcpp::Time stamp = capture_time(msg);
    bool reset = !track_id_ || first.robot_track_id != *track_id_ ||
      (last_stamp_ && (stamp < *last_stamp_ ||
      (stamp - *last_stamp_).seconds() > track_max_gap_s_));
    if (reset)
    {
      track_id_ = first.robot_track_id;
      tracker_.reset();
      n_updates_ = 0;
      confidence_.reset();
      detection_stamp_.reset();
    }
    last_stamp_ = stamp;

    const auto & t = tf.transform.translation;
    const auto & q = tf.transform.rotation;
    const Eigen::Matrix3d rot = Eigen::Quaterniond(q.w, q.x, q.y, q.z).toRotationMatrix();
    const Vector3d T(t.x, t.y, t.z);
    const double t_sec = stamp.seconds();
    const double facing_std = msg.detections.size() == 1 ? single_panel_yaw_std_ : 0.0;
    std::optional<Vector3d> first_panel;
    bool accepted_capture = false;
    for (const auto & det : msg.detections) {
      if (det.robot_track_id != first.robot_track_id || !std::isfinite(det.confidence)) {continue;}
      const Vector3d panel_cam(det.center.x, det.center.y, det.center.z);
      if (!panel_cam.allFinite()) {continue;}
      const Vector3d panel = rot * panel_cam + T;
      const double range = panel_cam.norm();
      const double stddev = meas_noise_base_m_ + meas_noise_range_coeff_ * range * range;
      const Matrix3d R_meas = ray_covariance(panel, T, stddev, meas_noise_lateral_m_);
      if (!tracker_) {
        tracker_.emplace(panel, T, t_sec, R_meas, params_);
        first_panel = panel;
        confidence_.accept(det.confidence, t_sec, confidence_tau_s_);
        accepted_capture = true;
        continue;
      }
      const auto normal = measured_normal(det, rot);
      const auto result =
        tracker_->step(panel, T, t_sec, R_meas, gate_nis_, max_outliers_, facing_std, normal);
      if (normal) {
        const auto seen = tracker_->best().last_normal;
        normals_accepted_ += seen == NormalResult::Accepted;
        normals_rejected_ += seen == NormalResult::Rejected;
      }
      if (result == StepResult::Reacquire) {
        reset = true;
        n_updates_ = 0;
        confidence_.reset();
        first_panel = panel;
      }
      if (result != StepResult::Outlier) {
        confidence_.accept(det.confidence, t_sec, confidence_tau_s_);
        accepted_capture = true;
        if (!first_panel) {first_panel = panel;}
      }
      if (log_innovations_) {
        const auto & f = tracker_->best();
        RCLCPP_INFO(
          get_logger(),
          "innovation t=%.6f track=%u panels=%zu lead=%zu k=%d result=%d "
          "residual=[%.6f,%.6f,%.6f] nis=%.6f logdet=%.6f "
          "w=%.6f radius=[%.6f,%.6f] radius_var=%.6f score=%.6f",
          t_sec, *track_id_, msg.detections.size(), tracker_->lead, f.last_association,
          static_cast<int>(result), f.last_residual.x(), f.last_residual.y(),
          f.last_residual.z(), f.last_nis, f.last_logdet, f.state[W], f.state[R],
          f.other_r(), f.P(R, R), tracker_->scores[tracker_->lead]);
      }
      if (result == StepResult::Reacquire) {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "track %u: %d outliers in a row, re-seeding position (spin estimate kept)",
          *track_id_, max_outliers_);
      }
    }
    if (accepted_capture) {
      ++n_updates_;
      detection_stamp_ = stamp;
    }
    if (!tracker_) {
      TargetState status;
      status.header.stamp = due.value_or(now());
      status.header.frame_id = odom_frame_;
      status.detection_stamp = stamp;
      status.robot_track_id = first.robot_track_id;
      status.selected_track = true;
      status.reset = reset;
      status.input_stamp = msg.header.stamp;
      pub_->publish(status);
      measurement_pub_->publish(msg.header);
      return;
    }

    // TargetState describes the target now: predict to the publish time.
    const rclcpp::Time now_t = due ? std::max(*due, stamp) : std::max(now(), stamp);
    lags_.push_back((now_t - stamp).seconds());
    const auto [s, P] = tracker_->predicted(now_t.seconds());
    TargetState out;
    out.header.stamp = now_t;
    out.detection_stamp = detection_stamp_.value_or(stamp);
    out.header.frame_id = odom_frame_;
    out.robot_track_id = first.robot_track_id;
    out.confidence = static_cast<float>(confidence_.at(now_t.seconds(), confidence_tau_s_));
    out.center.x = s[POS];
    out.center.y = s[POS + 1];
    out.center.z = s[POS + 2];
    out.velocity.x = s[VEL];
    out.velocity.y = s[VEL + 1];
    out.velocity.z = s[VEL + 2];
    out.acceleration.x = s[ACC];
    out.acceleration.y = s[ACC + 1];
    out.acceleration.z = s[ACC + 2];
    for (int i = 0; i < 3; ++i) {
      out.variance[i] = static_cast<float>(P(POS + i, POS + i));
      out.variance[3 + i] = static_cast<float>(P(VEL + i, VEL + i));
    }
    const auto measured = first_panel.value_or(last_panel_);
    out.panel.x = measured.x();
    out.panel.y = measured.y();
    out.panel.z = measured.z();
    last_panel_ = measured;
    out.yaw = static_cast<float>(s[YAW]);
    out.yaw_rate = static_cast<float>(s[W]);
    out.yaw_rate_variance = static_cast<float>(P(W, W));
    out.radius = {static_cast<float>(s[R]), static_cast<float>(tracker_->other_r())};
    out.z_offset = {static_cast<float>(s[DZ]), static_cast<float>(-s[DZ])};
    out.valid = s.allFinite() && P.allFinite();
    out.selected_track = true;
    out.reset = reset;
    out.update_count = n_updates_;
    out.input_stamp = msg.header.stamp;
    last_output_ = out;
    pub_->publish(out);
    measurement_pub_->publish(msg.header);
  }

  std::string robot_panels_topic_, output_topic_, measurement_topic_, odom_frame_;
  double pose_latency_s_, camera_latency_s_, track_max_gap_s_, tf_max_wait_s_, tf_lookahead_s_;
  double process_delay_s_, process_align_s_;
  double confidence_tau_s_;
  TargetConfidence confidence_;
  Vector3d last_panel_ = Vector3d::Zero();
  std::optional<TargetState> last_output_;
  std::optional<rclcpp::Time> detection_stamp_;
  double meas_noise_base_m_, meas_noise_range_coeff_, meas_noise_lateral_m_;
  double single_panel_yaw_std_, gate_nis_;
  bool use_measured_normal_;
  double normal_yaw_std_floor_, normal_gate_nis_;
  int normals_accepted_ = 0, normals_rejected_ = 0;  // since the last log line (lead filter)
  int max_outliers_;
  bool log_innovations_;
  TrackerParams params_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<TargetState>::SharedPtr pub_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr measurement_pub_, clock_ack_pub_, none_pub_;
  rclcpp::JumpHandler::SharedPtr clock_jump_;
  rclcpp::Subscription<PanelDetectionArray>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr drain_timer_, log_timer_;

  std::deque<std::pair<PanelDetectionArray::ConstSharedPtr, rclcpp::Time>> waiting_;
  std::vector<double> tf_waits_, lags_;  // s: TF wait, capture to update
  int tf_drops_ = 0;
  std::optional<uint32_t> track_id_;
  std::optional<rclcpp::Time> last_stamp_;
  std::optional<ArmorTracker> tracker_;
  int n_updates_ = 0;
};

std::shared_ptr<rclcpp::Node> make_target_tracker(const rclcpp::NodeOptions & options)
{
  return std::make_shared<TargetTracker>(options);
}
}  // namespace thornbots_pkg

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

use std::sync::Arc;
use std::time::Duration;

use rclrs::*;
use ros_env::dji_serial_bridge::msg::{CVTarget, Ping, RefSysStatus, TargetState};
use ros_env::geometry_msgs::msg::PointStamped;
use ros_env::nav_msgs::msg::Odometry;
use ros_env::std_msgs::msg::Header;
use thornbots_nodes::relocalizer::{Fix, Params, Relocalizer};
use thornbots_ros::node::{self, Result};

struct Relay {
    node: Node,
    clock: Clock,
    relocalizer: Relocalizer,
    navigation_frame: String,
    red_start: (f64, f64),
    blue_start: (f64, f64),
    start_selected: bool,
    message_clock: bool,
    navigation: Publisher<Odometry>,
    relocalize: Publisher<PointStamped>,
    relocalize_none: Option<Publisher<Header>>,
    odom_ack: Option<Publisher<Header>>,
}

impl Relay {
    fn on_ref_sys(&mut self, message: &RefSysStatus) {
        if !self.start_selected && message.robot_id != 0 {
            self.set_start(message.is_on_blue_team);
            self.start_selected = true;
        }
    }

    fn set_start(&mut self, blue: bool) {
        let (x, y) = if blue {
            self.blue_start
        } else {
            self.red_start
        };
        self.relocalizer.set_start(x, y);
    }

    fn on_raw_odom(&mut self, message: Odometry) {
        let t = node::seconds(&message.header.stamp);
        let (p, v) = (&message.pose.pose.position, &message.twist.twist.linear);
        // Twist is in the child frame, which reads as odom because the chassis frame is heading-fixed.
        self.relocalizer.add_odom(t, p.x, p.y, v.x, v.y);
        if let Some((x, y)) = self.relocalizer.navigation_at(t) {
            let mut out = message.clone();
            out.header.frame_id = self.navigation_frame.clone();
            out.child_frame_id = "mcb_navigation".into();
            out.pose.covariance[0] = f64::INFINITY;
            out.pose.covariance[7] = f64::INFINITY;
            out.pose.pose.position.x = x;
            out.pose.pose.position.y = y;
            node::publish(&self.node, &self.navigation, out);
        }
        if let Some(ack) = &self.odom_ack {
            node::publish(&self.node, ack, message.header);
        }
    }

    fn on_localization(&mut self, message: Odometry) {
        let cov = &message.pose.covariance;
        let xy = 0.5 * (cov[1] + cov[6]);
        let var = 0.5 * (cov[0] + cov[7] + (cov[0] - cov[7]).hypot(2.0 * xy));
        let q = &message.pose.pose.orientation;
        let valid = message.header.frame_id == self.navigation_frame
            && [cov[0], cov[7], xy].iter().all(|v| v.is_finite())
            && cov[0] >= 0.0
            && cov[7] >= 0.0
            && cov[0] * cov[7] >= xy * xy;
        let t = node::seconds(&message.header.stamp);
        let fix = Fix {
            t,
            x: message.pose.pose.position.x,
            y: message.pose.pose.position.y,
            var_xy: if valid { var } else { f64::INFINITY },
            yaw: (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z)),
            yaw_var: cov[35],
        };
        let now = if self.message_clock {
            t
        } else {
            self.clock.now().nsec as f64 / 1e9
        };
        let Some(out) = self.relocalizer.decide(&fix, now) else {
            if let Some(none) = &self.relocalize_none {
                node::publish(&self.node, none, message.header);
            }
            return;
        };
        let mut point = PointStamped::default();
        point.header.stamp = node::stamp((out.apply_t * 1e9) as i64);
        point.header.frame_id = self.navigation_frame.clone();
        point.point.x = out.x;
        point.point.y = out.y;
        node::publish(&self.node, &self.relocalize, point);
        log_info!(
            (&*self.node)
                .throttle(Duration::from_secs(1))
                .throttle_clock(ThrottleClock::Clock(&self.clock)),
            "Localization {:.3}m (std {:.3}m) from estimated MCB navigation - sent relocalize \
             x={:.3} y={:.3}",
            out.error_m,
            out.std_m,
            out.x,
            out.y
        );
    }
}

fn main() -> Result {
    let executor = Context::default_from_env()?.create_basic_executor();
    let node = node::create(&executor, "mcb_relay")?;
    let topic = |name, default| node::string_param(&node, name, default);
    let number = |name, default: f64| node::param(&node, name, default);
    let flag = |name| node::param(&node, name, false);

    let localization_topic = topic("localization_odom_topic", "/localization/map_odom")?;
    let raw_odom_topic = topic("raw_odom_topic", "/odom")?;
    let relocalize_topic = topic("relocalize_output_topic", "/dji_serial_bridge/relocalize")?;
    let cv_target_in = topic("cv_target_input_topic", "/cv/target")?;
    let cv_target_out = topic("cv_target_output_topic", "/dji_serial_bridge/cv_target")?;
    let target_state_in = topic("target_state_input_topic", "/cv/target_state")?;
    let target_state_out = topic(
        "target_state_output_topic",
        "/dji_serial_bridge/target_state",
    )?;
    // false stops firmware patrol.
    let type_c_based_patrol = flag("type_c_based_patrol")?;

    let absolute_policy = node::param(&node, "absolute_pose", true)?;
    let by_policy = |absolute, relative| if absolute_policy { absolute } else { relative };
    let params = Params {
        absolute_policy,
        error_threshold_m: number("error_threshold_meters", by_policy(0.10, 0.05))?,
        n_sigma: number("n_sigma", by_policy(0.5, 3.0))?,
        max_std_m: number("max_std_m", by_policy(0.35, 0.15))?,
        // Unmeasured placeholders.
        uart_latency_s: number("uart_latency_s", 0.005)?,
        mcb_read_delay_s: number("mcb_read_delay_s", 0.002)?,
        latency_std_s: number("latency_std_s", 0.003)?,
        hold_off_s: number("hold_off_s", 0.3)?,
        max_pose_age_s: number("max_pose_age_s", 0.2)?,
        max_jump_m: number("max_jump_m", 1.0)?,
        max_step_m: number("max_step_m", 0.3)?,
        max_start_error_m: number("max_start_error_m", 1.0)?,
        recover_after_reboot: flag("recover_after_reboot")?,
        max_reboot_error_m: number("max_reboot_error_m", 0.5)?,
        reboot_coast_s: number("reboot_coast_s", 0.0)?,
        startup_span_s: number("startup_span_s", 0.1)?,
        startup_spread_m: number("startup_spread_m", 0.15)?,
        refresh_s: number("refresh_s", 1.0)?,
        ..Params::default()
    };
    if !params.reboot_coast_s.is_finite() || params.reboot_coast_s < 0.0 {
        return Err("reboot_coast_s must be finite and nonnegative".into());
    }
    log_info!(
        &*node,
        "mcb_relay ready\n  {localization_topic} vs {raw_odom_topic} -> {relocalize_topic} \
         (threshold={}m, max_std={}m)\n  {cv_target_in} -> {cv_target_out} (idle look)\n  \
         {target_state_in} -> {target_state_out} (target state), \
         type_c_based_patrol={type_c_based_patrol}",
        params.error_threshold_m,
        params.max_std_m
    );

    // Lockstep simulation only.
    let header_publisher = |name| -> Result<Option<Publisher<Header>>> {
        let topic = node::string_param(&node, name, "")?;
        if topic.is_empty() {
            return Ok(None);
        }
        Ok(Some(node.create_publisher(topic.keep_last(100))?))
    };
    let mut relay = Relay {
        node: Arc::clone(&node),
        clock: node.get_clock(),
        relocalizer: Relocalizer::new(params),
        navigation_frame: topic("navigation_frame", "map")?,
        red_start: (number("red_start_x", -5.25)?, number("red_start_y", -3.0)?),
        blue_start: (number("blue_start_x", 5.25)?, number("blue_start_y", -3.0)?),
        start_selected: false,
        message_clock: flag("message_clock")?,
        navigation: node.create_publisher("/mcb/navigation_odom".keep_last(10))?,
        relocalize: node.create_publisher(relocalize_topic.keep_last(10))?,
        relocalize_none: header_publisher("relocalize_none_topic")?,
        odom_ack: header_publisher("raw_odom_ack_topic")?,
    };
    match topic("explicit_team", "")?.as_str() {
        "" => {}
        "red" => relay.set_start(false),
        "blue" => relay.set_start(true),
        _ => return Err("explicit_team must be empty, red or blue".into()),
    }

    let worker = node.create_worker(relay);
    let _ref_sys = worker.create_subscription(
        "/dji_serial_bridge/ref_sys".sensor_data_qos(),
        |relay: &mut Relay, message: RefSysStatus| relay.on_ref_sys(&message),
    )?;
    let _ping = worker.create_subscription(
        "/dji_serial_bridge/ping_from_mcb".keep_last(10),
        |relay: &mut Relay, message: Ping| {
            if message.number == 7 {
                let t = node::seconds(&message.header.stamp);
                relay.relocalizer.acknowledge(t);
            }
        },
    )?;
    let _raw_odom = worker.create_subscription(
        raw_odom_topic.keep_last(10),
        |relay: &mut Relay, message: Odometry| relay.on_raw_odom(message),
    )?;
    let _localization = worker.create_subscription(
        localization_topic.keep_last(10),
        |relay: &mut Relay, message: Odometry| relay.on_localization(message),
    )?;

    let cv_target = node.create_publisher::<CVTarget>(cv_target_out.sensor_data_qos())?;
    let log = Arc::clone(&node);
    let _cv_target = worker.create_subscription(
        cv_target_in.sensor_data_qos(),
        move |mut message: CVTarget| {
            message.type_c_based_patrol = type_c_based_patrol;
            node::publish(&log, &cv_target, message);
        },
    )?;
    let target_state = node.create_publisher::<TargetState>(target_state_out.sensor_data_qos())?;
    let log = Arc::clone(&node);
    let _target_state = worker.create_subscription(
        target_state_in.sensor_data_qos(),
        move |mut message: TargetState| {
            message.type_c_based_patrol = type_c_based_patrol;
            node::publish(&log, &target_state, message);
        },
    )?;
    node::spin(executor)
}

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

use rclrs::*;
use ros_env::dji_serial_bridge::msg::RobotPose;
use ros_env::nav_msgs::msg::Odometry;
use ros_env::sensor_msgs::msg::JointState;
use thornbots_nodes::pose_translator::PoseTranslator;
use thornbots_ros::node::{self, Result};

fn main() -> Result {
    let executor = Context::default_from_env()?.create_basic_executor();
    let node = node::create(&executor, "pose_translator")?;
    // Read on every pose: both can be changed while running.
    let frame = |name, default: &str| {
        let default: Arc<str> = default.into();
        node.declare_parameter(name).default(default).mandatory()
    };
    let odom_frame = frame("odom_frame", "odom")?;
    let base_frame = frame("base_frame", "root")?;
    let translator = PoseTranslator::new(node::param(&node, "dead_odom_std", 0.0)?)?;
    let odom_pub = node.create_publisher::<Odometry>("/odom".keep_last(10))?;
    let joint_pub = node.create_publisher::<JointState>("/joint_states".keep_last(10))?;
    let worker = node.create_worker(());
    let log = node.clone();
    let _pose = worker.create_subscription(
        "/dji_serial_bridge/pose".keep_last(10).best_effort(),
        move |pose: RobotPose| {
            let (odom, joints) = translator.translate(&pose, &odom_frame.get(), &base_frame.get());
            node::publish(&log, &odom_pub, odom);
            node::publish(&log, &joint_pub, joints);
        },
    )?;
    node::spin(executor)
}

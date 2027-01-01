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
use ros_env::builtin_interfaces::msg::Time as Stamp;
use ros_env::geometry_msgs::msg::{Quaternion, TransformStamped};
use ros_env::nav_msgs::msg::Odometry;
use ros_env::tf2_msgs::msg::TFMessage;
use thornbots_nodes::aim_frames::{AimFrames, Position};
use thornbots_ros::node::{self, Result};

struct Broadcaster {
    frames: AimFrames,
    aim_frame: String,
    navigation_frame: String,
    base_frame: String,
    tf: Publisher<TFMessage>,
    node: Node,
}

fn position(odom: &Odometry) -> Position {
    let p = &odom.pose.pose.position;
    [p.x, p.y, p.z]
}

/// A default-constructed quaternion means no rotation.
fn unit(q: &Quaternion) -> Quaternion {
    let norm = (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w).sqrt();
    if norm == 0.0 {
        return Quaternion {
            w: 1.0,
            ..Default::default()
        };
    }
    Quaternion {
        x: q.x / norm,
        y: q.y / norm,
        z: q.z / norm,
        w: q.w / norm,
    }
}

impl Broadcaster {
    fn on_raw(&mut self, odom: &Odometry) {
        let stamp = &odom.header.stamp;
        self.frames.add_raw(node::seconds(stamp), position(odom));
        self.send(
            stamp.clone(),
            (&self.aim_frame, &self.base_frame),
            position(odom),
            unit(&odom.pose.pose.orientation),
        );
        self.flush_navigation();
    }

    fn on_navigation(&mut self, odom: &Odometry) {
        self.frames
            .add_navigation(node::nanoseconds(&odom.header.stamp), position(odom));
        self.flush_navigation();
    }

    fn flush_navigation(&mut self) {
        for (stamp_ns, correction) in self.frames.take_navigation() {
            self.send(
                node::stamp(stamp_ns),
                (&self.navigation_frame, &self.aim_frame),
                correction,
                unit(&Quaternion::default()),
            );
        }
    }

    fn send(
        &self,
        stamp: Stamp,
        (parent, child): (&str, &str),
        at: Position,
        rotation: Quaternion,
    ) {
        let mut t = TransformStamped::default();
        t.header.stamp = stamp;
        t.header.frame_id = parent.into();
        t.child_frame_id = child.into();
        [
            t.transform.translation.x,
            t.transform.translation.y,
            t.transform.translation.z,
        ] = at;
        t.transform.rotation = rotation;
        node::publish(
            &self.node,
            &self.tf,
            TFMessage {
                transforms: vec![t],
            },
        );
    }
}

fn main() -> Result {
    let executor = Context::default_from_env()?.create_basic_executor();
    let node = node::create(&executor, "odom_tf_broadcaster")?;
    let broadcaster = Broadcaster {
        frames: AimFrames::default(),
        aim_frame: node::string_param(&node, "aim_frame", "odom")?,
        navigation_frame: node::string_param(&node, "odom_frame", "nav_odom")?,
        base_frame: node::string_param(&node, "base_frame", "root")?,
        tf: node.create_publisher("/tf".keep_last(100))?,
        node: Arc::clone(&node),
    };
    if broadcaster.aim_frame == broadcaster.navigation_frame {
        return Err("raw aim and navigation frames must differ".into());
    }
    let worker = node.create_worker(broadcaster);
    let _raw = worker.create_subscription(
        "/odom".keep_last(10),
        |broadcaster: &mut Broadcaster, odom: Odometry| broadcaster.on_raw(&odom),
    )?;
    let _navigation = worker.create_subscription(
        "/localization/odom".keep_last(10),
        |broadcaster: &mut Broadcaster, odom: Odometry| broadcaster.on_navigation(&odom),
    )?;
    node::spin(executor)
}

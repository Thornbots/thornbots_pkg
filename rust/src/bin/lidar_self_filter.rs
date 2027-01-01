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

use rclrs::*;
use ros_env::sensor_msgs::msg::LaserScan;
use thornbots_nodes::self_filter::blank_sector;
use thornbots_ros::node::{self, Result};

fn main() -> Result {
    let executor = Context::default_from_env()?.create_basic_executor();
    let node = node::create(&executor, "lidar_self_filter")?;
    // Read on every scan: both can be changed while running.
    let angle = |name, default: f64| node.declare_parameter(name).default(default).mandatory();
    let start = angle("blind_angle_start", -0.5585)?;
    let end = angle("blind_angle_end", 1.0123)?;
    // latched: lockstep simulation only.
    let scan = if node::param(&node, "latched", false)? {
        "scan".keep_last(10).reliable().transient_local()
    } else {
        "scan".keep_last(10)
    };
    let filtered = node.create_publisher::<LaserScan>(scan)?;
    let worker = node.create_worker(());
    let log = node.clone();
    let _raw =
        worker.create_subscription("scan_raw".keep_last(10), move |mut scan: LaserScan| {
            blank_sector(&mut scan, start.get(), end.get());
            node::publish(&log, &filtered, scan);
        })?;
    node::spin(executor)
}

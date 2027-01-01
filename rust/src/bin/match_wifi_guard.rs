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

use std::path::PathBuf;

use rclrs::*;
use ros_env::dji_serial_bridge::msg::RefSysStatus;
use thornbots_nodes::match_wifi_guard::{write_wifi_off_request, MatchWifiGuard};
use thornbots_ros::node::{self, Result};

fn main() -> Result {
    let executor = Context::default_from_env()?.create_basic_executor();
    let node = node::create(&executor, "match_wifi_guard")?;
    let request = PathBuf::from(node::string_param(
        &node,
        "request_file",
        "/run/thornbots-net/wifi-off.request",
    )?);
    let worker = node.create_worker(MatchWifiGuard::default());
    let log = node.clone();
    let _ref_sys = worker.create_subscription(
        "/dji_serial_bridge/ref_sys".sensor_data_qos(),
        move |guard: &mut MatchWifiGuard, message: RefSysStatus| {
            if !guard.observe(message.game_stage) {
                return;
            }
            match write_wifi_off_request(&request) {
                Ok(()) => log_warn!(&*log, "Battle confirmed: host Wi-Fi disconnect requested"),
                Err(error) => log_error!(
                    &*log,
                    "Wi-Fi request failed: {error} (check host request mount)"
                ),
            }
        },
    )?;
    node::spin(executor)
}

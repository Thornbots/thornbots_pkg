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
//! Lockstep start: node-clock timers that begin on the simulation's first /clock, which must be
//! zero, and are then reported ready.

use std::sync::Arc;

use rclrs::*;
use ros_env::rosgraph_msgs::msg::Clock as ClockMessage;
use ros_env::std_msgs::msg::Header;
use thornbots_ros::node::{self, Result};

/// Dropping this stops the timers.
pub struct Timers<N: Send + Sync + 'static> {
    _started: Vec<WorkerTimer<N>>,
    _epoch: Option<WorkerSubscription<ClockMessage, N>>,
}

/// Creates the timers now, or at epoch zero if `deterministic_epoch_zero` is set.
pub fn start_timers<N: Send + Sync + 'static>(
    node: &Node,
    worker: &Worker<N>,
    create: impl Fn(&Worker<N>) -> std::result::Result<Vec<WorkerTimer<N>>, RclrsError>
        + Send
        + Sync
        + 'static,
) -> Result<Timers<N>> {
    if !node::param(node, "deterministic_epoch_zero", false)? {
        return Ok(Timers {
            _started: create(worker)?,
            _epoch: None,
        });
    }
    let clock = node.get_clock();
    if !matches!(clock.clock_type(), ClockType::RosTime) {
        return Err("deterministic_epoch_zero requires use_sim_time".into());
    }
    let ready: Publisher<Header> = node.create_publisher(
        "~/epoch_zero_ready"
            .keep_last(1)
            .reliable()
            .transient_local(),
    )?;
    let (log, name) = (Arc::clone(node), node.name());
    let owner = Arc::clone(worker);
    let mut done = false;
    let mut timers = Vec::new();
    let epoch = worker.create_subscription(
        "/clock".qos(QOS_PROFILE_CLOCK),
        move |_: &mut N, message: ClockMessage| {
            if done {
                return;
            }
            done = true;
            if node::nanoseconds(&message.clock) != 0 || clock.now().nsec != 0 {
                log_error!(&*log, "{name} missed epoch zero");
                return;
            }
            match create(&owner) {
                Ok(created) => timers.extend(created),
                Err(error) => {
                    log_error!(&*log, "{name} cannot start its timers: {error}");
                    return;
                }
            }
            if clock.now().nsec != 0 {
                // Not dropped: that would race the clock's thread over its jump callbacks.
                for timer in &timers {
                    if let Err(error) = timer.cancel() {
                        log_error!(&*log, "cancelling a timer: {error}");
                    }
                }
                log_error!(&*log, "clock advanced while initializing {name}");
                return;
            }
            node::publish(&log, &ready, Header::default());
        },
    )?;
    Ok(Timers {
        _started: Vec::new(),
        _epoch: Some(epoch),
    })
}

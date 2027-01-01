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
//! Runs a node and a peer in this process, apart from every other test.

use std::time::{Duration, Instant};

use rclrs::*;
use ros_env::rosgraph_msgs::msg::Clock as ClockMessage;
use thornbots_ros::node;

pub struct Ros {
    executor: Executor,
    namespace: &'static str,
    pub node: Node,
    pub peer: Node,
}

impl Ros {
    /// `parameters` are `name:=value`, in YAML.
    pub fn new(name: &str, namespace: &'static str, parameters: &[&str]) -> Self {
        let mut args = vec![
            "--ros-args".to_string(),
            "-r".into(),
            format!("__ns:=/{namespace}"),
            "-r".into(),
            format!("/clock:=/{namespace}/clock"),
        ];
        for parameter in parameters {
            args.extend(["-p".into(), parameter.to_string()]);
        }
        let executor = Context::new(args, InitOptions::default())
            .unwrap()
            .create_basic_executor();
        let node = executor.create_node(name).unwrap();
        let peer = executor.create_node("peer").unwrap();
        Self {
            executor,
            namespace,
            node,
            peer,
        }
    }

    pub fn spin(&mut self, duration: Duration) {
        // Ending on the timeout is reported as an error.
        self.executor.spin(SpinOptions::default().timeout(duration));
    }

    pub fn spin_until(&mut self, mut ready: impl FnMut() -> bool) -> bool {
        let end = Instant::now() + Duration::from_secs(5);
        while !ready() {
            if Instant::now() > end {
                return false;
            }
            self.spin(Duration::from_millis(5));
        }
        true
    }

    pub fn clock(&self) -> impl Fn(i64) {
        let clock = self
            .peer
            .create_publisher::<ClockMessage>("/clock".qos(QOS_PROFILE_CLOCK))
            .unwrap();
        move |nanoseconds| {
            clock
                .publish(ClockMessage {
                    clock: node::stamp(nanoseconds),
                })
                .unwrap();
        }
    }

    pub fn topic(&self, name: &str) -> String {
        format!("/{}/{name}", self.namespace)
    }
}

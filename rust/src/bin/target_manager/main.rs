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
use std::collections::VecDeque;
use std::sync::Arc;
use std::time::Duration;

use rclrs::*;
use ros_env::builtin_interfaces::msg::Time as Stamp;
use ros_env::dji_serial_bridge::msg::TargetState;
use ros_env::geometry_msgs::msg::{Point, Vector3};
use ros_env::std_msgs::msg::Header;
use thornbots_nodes::epoch_zero::{self, Timers};
use thornbots_nodes::target_manager::{ManagedModel, ManagerParams, TargetEvent, TargetManager};
use thornbots_ros::node::{self, Result};

/// ns
const TICK_PERIOD: i64 = 5_000_000;
const RESTART_AFTER: i64 = 1_000_000_000;

#[derive(Clone, Debug, PartialEq)]
enum Output {
    State(TargetState),
    Skipped(Header),
    InputAck(Header),
    TickAck(Header),
}

struct PendingAck {
    after_emitted: u64,
    ack: Output,
}

/// Runs the manager on a fixed tick grid, whatever order its callbacks run in. Times are ns.
struct Gate {
    manager: TargetManager,
    odom_frame: String,
    /// Acks wait until the consumer has acknowledged every state sent before them.
    await_consumer: bool,
    candidate: Option<TargetState>,
    pending_acks: VecDeque<PendingAck>,
    emitted: u64,
    consumed: u64,
    next_tick: Option<i64>,
    out: Vec<Output>,
}

fn is_valid(stamp: &Stamp) -> bool {
    stamp.sec >= 0 && stamp.nanosec < 1_000_000_000
}

// Divides, unlike `node::seconds`, so a stamp equal to the decision time compares equal.
fn seconds(nanoseconds: i64) -> f64 {
    nanoseconds as f64 / 1e9
}

fn point(p: &Point) -> [f64; 3] {
    [p.x, p.y, p.z]
}

fn vector(v: &Vector3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

impl Gate {
    fn new(manager: TargetManager, odom_frame: String, await_consumer: bool) -> Self {
        Self {
            manager,
            odom_frame,
            await_consumer,
            candidate: None,
            pending_acks: VecDeque::new(),
            emitted: 0,
            consumed: 0,
            next_tick: None,
            out: Vec::new(),
        }
    }

    fn model(&self, m: &TargetState) -> ManagedModel {
        ManagedModel {
            state_s: seconds(node::nanoseconds(&m.header.stamp)),
            detection_s: seconds(node::nanoseconds(&m.detection_stamp)),
            confidence: m.confidence.into(),
            track_id: m.robot_track_id,
            center: point(&m.center),
            velocity: vector(&m.velocity),
            acceleration: vector(&m.acceleration),
            panel: point(&m.panel),
            yaw: m.yaw.into(),
            yaw_rate: m.yaw_rate.into(),
            yaw_rate_variance: m.yaw_rate_variance.into(),
            radius: m.radius.map(f64::from),
            z_offset: m.z_offset.map(f64::from),
            variance: m.variance.map(f64::from),
            selected: m.selected_track,
            reset: m.reset,
            usable: m.valid
                && !m.clear
                && m.header.frame_id == self.odom_frame
                && is_valid(&m.header.stamp)
                && is_valid(&m.detection_stamp),
        }
    }

    fn consume(&mut self, message: TargetState, now: i64) {
        let model = self.model(&message);
        // Not before the input's own time: this node's clock can trail the publisher's.
        let at = if is_valid(&message.header.stamp) {
            now.max(node::nanoseconds(&message.header.stamp))
        } else {
            now
        };
        // Ticks due by this input's time decide first, on the model they would have seen had
        // the timer run first: a refresh there forwards the previous input, not this one.
        self.tick(at);
        let mut ack = message.header.clone();
        ack.stamp = if message.input_stamp == Stamp::default() {
            message.detection_stamp.clone()
        } else {
            message.input_stamp.clone()
        };
        self.candidate = Some(message);
        let event = self.manager.consume(model, seconds(at));
        if event == TargetEvent::Assign && self.manager.clear_before_assign() {
            self.emit(TargetEvent::Clear, at);
        }
        self.emit(event, at);
        if event == TargetEvent::None {
            self.out.push(Output::Skipped(ack.clone()));
        }
        self.acknowledge(Output::InputAck(ack));
    }

    fn consumer_ack(&mut self) {
        if self.consumed < self.emitted {
            self.consumed += 1;
        }
        self.flush_acks();
    }

    /// Runs every tick of the grid that is due.
    fn tick(&mut self, until: i64) {
        // Restart the grid after the clock goes back or stalls for over a second.
        let mut next = self
            .next_tick
            .filter(|&next| until >= next - 2 * TICK_PERIOD && until - next <= RESTART_AFTER)
            .unwrap_or(until / TICK_PERIOD * TICK_PERIOD);
        while next <= until {
            let event = self.manager.tick(seconds(next));
            self.emit(event, next);
            self.acknowledge(Output::TickAck(Header {
                stamp: node::stamp(next),
                ..Header::default()
            }));
            next += TICK_PERIOD;
        }
        self.next_tick = Some(next);
    }

    fn acknowledge(&mut self, ack: Output) {
        self.pending_acks.push_back(PendingAck {
            after_emitted: self.emitted,
            ack,
        });
        self.flush_acks();
    }

    fn flush_acks(&mut self) {
        while let Some(pending) = self.pending_acks.front() {
            if pending.after_emitted > self.consumed {
                break;
            }
            self.out
                .extend(self.pending_acks.pop_front().map(|p| p.ack));
        }
    }

    fn emit(&mut self, event: TargetEvent, at: i64) {
        let state = match (event, &self.candidate) {
            (TargetEvent::None, _) => return,
            (TargetEvent::Clear, _) => TargetState {
                header: Header {
                    stamp: node::stamp(at),
                    frame_id: self.odom_frame.clone(),
                },
                robot_track_id: self.manager.released_track(),
                clear: true,
                selected_track: false,
                ..TargetState::default()
            },
            (_, Some(candidate)) => TargetState {
                valid: true,
                clear: false,
                reset: false,
                ..candidate.clone()
            },
            (_, None) => return,
        };
        self.out.push(Output::State(state));
        if self.await_consumer {
            self.emitted += 1;
        }
    }
}

struct Manager {
    node: Node,
    clock: Clock,
    gate: Gate,
    state: Publisher<TargetState>,
    skipped: Option<Publisher<Header>>,
    input_ack: Option<Publisher<Header>>,
    tick_ack: Option<Publisher<Header>>,
}

impl Manager {
    fn run(&mut self, step: impl FnOnce(&mut Gate, i64)) {
        step(&mut self.gate, self.clock.now().nsec);
        for output in self.gate.out.drain(..) {
            let (publisher, header) = match output {
                Output::State(state) => {
                    node::publish(&self.node, &self.state, state);
                    continue;
                }
                Output::Skipped(header) => (&self.skipped, header),
                Output::InputAck(header) => (&self.input_ack, header),
                Output::TickAck(header) => (&self.tick_ack, header),
            };
            if let Some(publisher) = publisher {
                node::publish(&self.node, publisher, header);
            }
        }
    }
}

struct Running {
    _states: WorkerSubscription<TargetState, Manager>,
    _consumer: Option<WorkerSubscription<Header, Manager>>,
    _timers: Timers<Manager>,
}

fn start(node: &Node) -> Result<Running> {
    let topic = |name, default| node::string_param(node, name, default);
    let number = |name, default: f64| node::param(node, name, default);
    // Threshold equality uses the carried confidence's float32 precision.
    let threshold = |name, default| number(name, default).map(|v| f64::from(v as f32));

    let manager = TargetManager::new(ManagerParams {
        tau_s: number("confidence_decay_tau_s", 0.60)?,
        assign_confidence: threshold("assign_confidence", 0.60)?,
        clear_confidence: threshold("clear_confidence", 0.40)?,
        drift_m: number("drift_tolerance_m", 0.020)?,
        horizon_s: number("drift_horizon_s", 0.200)?,
        refresh_s: number("refresh_period_s", 0.200)?,
    })?;
    let odom_frame = topic("odom_frame", "odom")?;
    let input = topic("input_topic", "/cv/tracker/target_state")?;
    let output = topic("output_topic", "/cv/target_state")?;
    let consumer_ack = topic("consumer_ack_topic", "")?;
    // Empty topics are off.
    let ack = |name| -> Result<Option<Publisher<Header>>> {
        let topic = topic(name, "")?;
        Ok(match topic.as_str() {
            "" => None,
            topic => Some(node.create_publisher(topic.keep_last(100))?),
        })
    };

    let worker = node.create_worker(Manager {
        node: Arc::clone(node),
        clock: node.get_clock(),
        gate: Gate::new(manager, odom_frame, !consumer_ack.is_empty()),
        state: node.create_publisher(output.keep_last(10))?,
        skipped: ack("target_state_none_topic")?,
        input_ack: ack("state_ack_topic")?,
        // Lockstep simulation only.
        tick_ack: ack("tick_ack_topic")?,
    });
    let consumer = if consumer_ack.is_empty() {
        None
    } else {
        Some(node::subscribe(
            &worker,
            consumer_ack.keep_last(100),
            |manager: &mut Manager, _: Header| manager.run(|gate, _| gate.consumer_ack()),
        )?)
    };
    let states = node::subscribe(
        &worker,
        input.keep_last(10),
        |manager: &mut Manager, message: TargetState| {
            manager.run(|gate, now| gate.consume(message, now));
        },
    )?;
    let timers = epoch_zero::start_timers(node, &worker, |worker| {
        let period = Duration::from_nanos(TICK_PERIOD as u64);
        let timer = node::timer(worker, period.node_time(), |manager: &mut Manager| {
            manager.run(Gate::tick);
        })?;
        Ok(vec![timer])
    })?;
    Ok(Running {
        _states: states,
        _consumer: consumer,
        _timers: timers,
    })
}

fn main() -> Result {
    let executor = Context::default_from_env()?.create_basic_executor();
    let node = node::create(&executor, "target_manager")?;
    let _running = start(&node)?;
    node::spin(executor)
}

#[cfg(test)]
mod tests;

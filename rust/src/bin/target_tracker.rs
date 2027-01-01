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

use std::sync::{Arc, OnceLock};
use std::time::{Duration, Instant};

use rclrs::*;
use ros_env::dji_serial_bridge::msg::{PanelDetectionArray, TargetState};
use ros_env::rosgraph_msgs::msg::Clock as ClockMessage;
use ros_env::std_msgs::msg::Header;
use thornbots_nodes::armor_tracker::{EkfParams, Gate, TrackerParams};
use thornbots_nodes::target_tracker::{Io, Params, TargetTracker};
use thornbots_ros::node::{self, Result};
use thornbots_ros::tf::{At, TfError, TfListener, Transform};

struct RosIo {
    node: Node,
    clock: Clock,
    tf: TfListener,
    use_measured_normal: MandatoryParameter<bool>,
    state: Publisher<TargetState>,
    measurement: Publisher<Header>,
    no_state: Option<Publisher<Header>>,
}

impl Io for RosIo {
    fn now(&self) -> i64 {
        self.clock.now().nsec
    }

    fn lookup(
        &self,
        target: &str,
        source: &str,
        at: At,
    ) -> std::result::Result<(Transform, i64), TfError> {
        self.tf.lookup(target, source, at)
    }

    fn use_measured_normal(&self) -> bool {
        self.use_measured_normal.get()
    }

    fn state(&mut self, message: TargetState) {
        node::publish(&self.node, &self.state, message);
    }

    fn measurement(&mut self, header: Header) {
        node::publish(&self.node, &self.measurement, header);
    }

    fn no_state(&mut self, header: Header) {
        if let Some(publisher) = &self.no_state {
            node::publish(&self.node, publisher, header);
        }
    }

    fn info(&self, text: &str) {
        log_info!(&*self.node, "{text}");
    }

    fn dropped(&self, text: &str) {
        log_error!(
            (&*self.node)
                .throttle(Duration::from_secs(1))
                .throttle_clock(ThrottleClock::Clock(&self.clock)),
            "{text}"
        );
    }

    fn reseeded(&self, text: &str) {
        log_info!(
            (&*self.node)
                .throttle(Duration::from_secs(1))
                .throttle_clock(ThrottleClock::Clock(&self.clock)),
            "{text}"
        );
    }
}

struct Tracker {
    core: TargetTracker,
    io: RosIo,
}

/// Echoes each step forward of the sim clock once this node's clock shows it, so a lockstep
/// bench knows what `now()` reads here. Its own worker, as it waits for the clock's.
fn acknowledge_clock(
    node: &Node,
    topic: &str,
) -> Result<(Worker<i64>, WorkerSubscription<ClockMessage, i64>)> {
    let publisher = node.create_publisher::<Header>(topic.keep_last(10))?;
    let (log, clock) = (Arc::clone(node), node.get_clock());
    let worker = node.create_worker(0i64);
    let subscription = worker.create_subscription(
        "/clock".qos(QOS_PROFILE_CLOCK),
        move |last: &mut i64, message: ClockMessage| {
            let shown = node::nanoseconds(&message.clock);
            if shown <= *last {
                *last = shown;
                return;
            }
            // The bench waits for this ack, so give up only when the clock is clearly stuck.
            let give_up = Instant::now() + Duration::from_secs(2);
            while clock.now().nsec < shown {
                if Instant::now() > give_up {
                    return;
                }
                std::thread::sleep(Duration::from_micros(20));
            }
            *last = shown;
            let header = Header {
                stamp: node::stamp(clock.now().nsec),
                ..Header::default()
            };
            node::publish(&log, &publisher, header);
        },
    )?;
    Ok((worker, subscription))
}

fn main() -> Result {
    let executor = Context::default_from_env()?.create_basic_executor();
    let node = node::create(&executor, "target_tracker")?;
    let text = |name, default: &str| node::string_param(&node, name, default);
    let number = |name, default: f64| node::param(&node, name, default);
    let flag = |name, default: bool| node::param(&node, name, default);

    let d = Params::default();
    let robot_panels_topic = text("robot_panels_topic", "/cv/robot_panels")?;
    let output_topic = text("output_topic", "/cv/tracker/target_state")?;
    let measurement_topic = text("measurement_topic", "/cv/tracker/measurement")?;
    let ekf = EkfParams {
        radius: number("panel_radius_m", d.tracker.ekf.radius)?,
        q_accel: number("process_noise_accel", d.tracker.ekf.q_accel)?,
        q_jerk: number("process_noise_jerk", d.tracker.ekf.q_jerk)?,
        accel_tau_s: number("accel_time_constant_s", d.tracker.ekf.accel_tau_s)?,
        q_yaw_accel: number("process_noise_yaw_accel", d.tracker.ekf.q_yaw_accel)?,
        q_radius: number("process_noise_radius", d.tracker.ekf.q_radius)?,
        radius_prior_std: number("radius_prior_std", d.tracker.ekf.radius_prior_std)?,
        q_still_pos: number("still_process_noise_pos", d.tracker.ekf.q_still_pos)?,
        q_still_yaw: number("still_process_noise_yaw", d.tracker.ekf.q_still_yaw)?,
        ..d.tracker.ekf
    };
    let params = Params {
        odom_frame: text("odom_frame", &d.odom_frame)?,
        pose_latency_s: number("pose_latency_s", d.pose_latency_s)?,
        camera_latency_s: number("camera_latency_s", d.camera_latency_s)?,
        track_max_gap_s: number("track_max_gap_s", d.track_max_gap_s)?,
        confidence_decay_tau_s: number("confidence_decay_tau_s", d.confidence_decay_tau_s)?,
        tf_max_wait_s: number("tf_max_wait_s", d.tf_max_wait_s)?,
        tf_lookahead_s: number("tf_lookahead_s", d.tf_lookahead_s)?,
        process_delay_s: number("process_delay_s", d.process_delay_s)?,
        process_align_s: number("process_align_s", d.process_align_s)?,
        meas_noise_base_m: number("meas_noise_base_m", d.meas_noise_base_m)?,
        meas_noise_range_coeff: number("meas_noise_range_coeff", d.meas_noise_range_coeff)?,
        meas_noise_lateral_m: number("meas_noise_lateral_m", d.meas_noise_lateral_m)?,
        single_panel_yaw_std: number("single_panel_yaw_std", d.single_panel_yaw_std)?,
        normal_yaw_std_floor: number("normal_yaw_std_floor", d.normal_yaw_std_floor)?,
        normal_gate_nis: number("normal_gate_nis", d.normal_gate_nis)?,
        log_innovations: flag("log_innovations", d.log_innovations)?,
        gate: Gate {
            nis: number("gate_nis", d.gate.nis)?,
            max_outliers: node::param(&node, "max_outliers", i64::from(d.gate.max_outliers))?
                as i32,
        },
        tracker: TrackerParams {
            still: flag("still_hypothesis", d.tracker.still)?,
            still_exit_llr: number("still_exit_llr", d.tracker.still_exit_llr)?,
            ekf,
            ..d.tracker
        },
    };
    let clock_ack_topic = text("clock_ack_topic", "")?;
    let no_state_topic = text("target_state_none_topic", "")?;
    let no_state = (!no_state_topic.is_empty())
        .then(|| node.create_publisher(no_state_topic.keep_last(100)))
        .transpose()?;
    let io = RosIo {
        node: Arc::clone(&node),
        clock: node.get_clock(),
        tf: TfListener::new(&node)?,
        use_measured_normal: node
            .declare_parameter("use_measured_normal")
            .default(true)
            .mandatory()?,
        state: node.create_publisher(output_topic.keep_last(10))?,
        measurement: node.create_publisher(measurement_topic.keep_last(10))?,
        no_state,
    };
    let sim_time = matches!(io.clock.clock_type(), ClockType::RosTime);
    let _clock_ack = (sim_time && !clock_ack_topic.is_empty())
        .then(|| acknowledge_clock(&node, &clock_ack_topic))
        .transpose()?;

    let ready = format!(
        "target_tracker ready\n  {robot_panels_topic} -> {output_topic} (frame={})\n  \
         pose_latency_s={:.3} camera_latency_s={:.3} track_max_gap_s={:.2} tf_max_wait_s={:.2}\n  \
         panel_radius_m={:.2}",
        params.odom_frame,
        params.pose_latency_s,
        params.camera_latency_s,
        params.track_max_gap_s,
        params.tf_max_wait_s,
        params.tracker.ekf.radius,
    );
    let worker = node.create_worker(Tracker {
        core: TargetTracker::new(params)?,
        io,
    });
    // Runs only while a detection waits for TF. Wall clock: a lockstep bench holds sim time until
    // this node publishes.
    let drain = Arc::new(OnceLock::<WorkerTimer<Tracker>>::new());
    let timer = Arc::clone(&drain);
    let _ = drain.set(node::timer(
        &worker,
        Duration::from_millis(1),
        move |t: &mut Tracker| {
            t.core.drain(&mut t.io);
            if !t.core.is_waiting() {
                let _ = timer.get().map(|timer| timer.cancel());
            }
        },
    )?);
    let _panels = node::subscribe(
        &worker,
        robot_panels_topic.keep_last(10),
        move |t: &mut Tracker, message: PanelDetectionArray| {
            t.core.on_panels(message, &mut t.io);
            let Some(timer) = drain.get() else { return };
            if t.core.is_waiting() && timer.is_canceled().unwrap_or(true) {
                let _ = timer.reset();
            }
        },
    )?;
    let _log = node::timer(
        &worker,
        Duration::from_secs(5).node_time(),
        |t: &mut Tracker| t.core.log_tf_waits(&t.io),
    )?;
    log_info!(&*node, "{ready}");
    node::spin(executor)
}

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
use std::sync::{Arc, OnceLock};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};
use std::{fs, io};

use rclrs::*;
use ros_env::builtin_interfaces::msg::Time as Stamp;
use ros_env::dji_serial_bridge::msg::{Ping, RefSysStatus};
use ros_env::nav_msgs::msg::Odometry;
use ros_env::sensor_msgs::msg::{JointState, LaserScan};
use ros_env::sentry_localization::srv::{SaveMap, SaveMap_Request, SaveMap_Response};
use ros_env::slam_toolbox::srv::{Reset, Reset_Request, Reset_Response};
use thornbots_nodes::mmm::{
    create_session, decide_save, finalize_save, near_raw_start, wrap, write_host_request, Action,
    Boot, Pose, Protocol, SaveDecision, SaveGuard, ScanGate, SpawnCheck, StartGate, Workflow,
};
use thornbots_ros::node::{self, Result};
use thornbots_ros::tf::{At, TfListener};

/// ns
const MAX_AGE: i64 = 500_000_000;
const MIN_BOOT_SAMPLES: usize = 20;
/// rad and m
const BOOT_TOLERANCE: f64 = 0.03;

struct Settings {
    mode: String,
    save_dir: PathBuf,
    room: bool,
    explicit_team: String,
    shutdown: bool,
    request_file: PathBuf,
    /// s
    timeout: f64,
}

#[derive(Clone, Copy, PartialEq)]
enum ResetStep {
    Wanted,
    Sent,
    /// ROS s
    Done(f64),
}

#[derive(Clone, Copy, PartialEq)]
enum Session {
    Idle,
    SettingUp { reset: ResetStep, deadline: f64 },
    Ready,
}

/// The parked window that a boot pose is taken from.
struct Capture {
    gate: StartGate,
    root: Pose,
    chassis_yaw: f64,
    raw_odom: [f64; 2],
    samples: usize,
    last_stamp: f64,
}

struct RawStart {
    /// m
    odom: [f64; 2],
    /// None in a room.
    team: Option<&'static str>,
}

/// The pose every later "at start" is measured against.
struct Parked {
    gate: StartGate,
    chassis_yaw: f64,
    stamp: Stamp,
}

struct Save {
    validated: bool,
    deadline: f64,
    finalizing: Option<JoinHandle<io::Result<()>>>,
}

struct Mmm {
    node: Node,
    clock: Clock,
    started: Instant,
    tf: TfListener,
    /// Service replies go back through the worker, so that they run one at a time with the rest.
    worker: Arc<OnceLock<Worker<Mmm>>>,
    settings: Settings,
    pings: Publisher<Ping>,
    reset: Client<Reset>,
    save_map: Client<SaveMap>,
    protocol: Protocol,
    workflow: Workflow,
    session: Session,
    session_dir: PathBuf,
    session_generation: u64,
    finished: bool,
    scan_gate: ScanGate,
    capture: Option<Capture>,
    parked: Option<Parked>,
    odom: Option<Odometry>,
    joints: Option<JointState>,
    referee: Option<RefSysStatus>,
    save: Option<Save>,
    save_guard: SaveGuard,
    save_generation: u64,
    save_index: u64,
    output: PathBuf,
}

fn to_seconds(ns: i64) -> f64 {
    ns as f64 / 1e9
}

impl Mmm {
    /// Monotonic, s
    fn wall_now(&self) -> f64 {
        self.started.elapsed().as_secs_f64()
    }

    /// ROS, s
    fn now(&self) -> f64 {
        to_seconds(self.clock.now().nsec)
    }

    fn is_fresh(&self, stamp: &Stamp) -> bool {
        (0..=MAX_AGE).contains(&(self.clock.now().nsec - node::nanoseconds(stamp)))
    }

    fn act(&mut self) {
        while let Some(action) = self.protocol.next_action() {
            match action {
                Action::Send(number) => {
                    let mut ping = Ping::default();
                    ping.header.stamp = node::stamp(self.clock.now().nsec);
                    ping.number = number;
                    node::publish(&self.node, &self.pings, ping);
                }
                Action::Dispatch(1) => self.start_session(),
                Action::Dispatch(_) => self.start_save(),
                Action::Warn(text) => log_error!(&*self.node, "{text}"),
            }
        }
    }

    fn on_ping(&mut self, message: &Ping) {
        self.protocol.receive(message.number, self.wall_now());
        self.act();
    }

    fn start_session(&mut self) {
        self.workflow.start_session(&mut self.protocol);
        let wall = self.wall_now();
        if self.save.is_some() {
            self.workflow.setup_result(false, false);
            self.workflow.tick(&mut self.protocol, false, wall);
            log_error!(
                &*self.node,
                "MMM new start rejected while save is in progress; sending 6"
            );
            return;
        }
        self.session_generation += 1;
        self.finished = false;
        self.scan_gate = ScanGate::default();
        self.parked = None;
        self.capture = None;
        self.odom = None;
        self.joints = None;
        self.referee = None;
        if self.settings.mode != "mapping" {
            self.setup_failed("running localization mode is not mapping");
            return;
        }
        let id = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos();
        self.session_dir = self.settings.save_dir.join(format!("mmm-{id}"));
        match create_session(&self.session_dir) {
            Ok(()) => {
                self.session = Session::SettingUp {
                    reset: ResetStep::Wanted,
                    deadline: wall + self.settings.timeout,
                };
                log_info!(&*self.node, "MMM SESSION: {}", self.session_dir.display());
            }
            Err(error) => self.setup_failed(&error.to_string()),
        }
    }

    fn setup_failed(&mut self, why: &str) {
        self.session = Session::Idle;
        let mapping = self.settings.mode == "mapping";
        self.workflow.setup_result(mapping, false);
        log_error!(&*self.node, "MMM SETUP FAILED: {why}; sending 6");
    }

    fn on_scan(&mut self, message: &LaserScan) {
        let setting_up = match self.session {
            Session::SettingUp {
                reset: ResetStep::Done(_),
                ..
            } => true,
            Session::Ready => false,
            _ => return,
        };
        let geometry = [
            message.ranges.len() as f64,
            message.angle_min.into(),
            message.angle_max.into(),
            message.angle_increment.into(),
        ];
        let stamp = to_seconds(node::nanoseconds(&message.header.stamp));
        if !self.scan_gate.update(geometry, stamp, self.now()) && setting_up {
            self.capture = None;
            if self.scan_gate.geometry_failed() {
                self.setup_failed("lidar geometry changed during setup");
            }
        }
    }

    /// The robot in the map, and when, s.
    fn current_pose(&self) -> Option<(Pose, f64)> {
        let (root, t) = self.tf.lookup("map", "root", At::Latest).ok()?;
        let [x, y, _] = root.translation;
        let yaw = root.yaw();
        Some((Pose { x, y, yaw }, to_seconds(t)))
    }

    fn chassis_yaw(&self) -> Option<f64> {
        let joints = self.joints.as_ref()?;
        if !self.is_fresh(&joints.header.stamp) {
            return None;
        }
        let mut named = joints.name.iter().zip(&joints.position);
        named
            .find(|(name, yaw)| *name == "chassis_yaw" && yaw.is_finite())
            .map(|(_, yaw)| *yaw)
    }

    /// Some when every input is fresh and the MCB places us near the start.
    fn raw_start(&self, check: SpawnCheck) -> Option<RawStart> {
        let odom = self.odom.as_ref()?;
        if !self.is_fresh(&odom.header.stamp) || !self.scan_gate.ready(self.now()) {
            return None;
        }
        let p = &odom.pose.pose.position;
        if !p.x.is_finite() || !p.y.is_finite() {
            return None;
        }
        let odom = [p.x, p.y];
        if self.settings.room {
            return Some(RawStart { odom, team: None });
        }
        let team = Some(self.team()?);
        near_raw_start(p.x, p.y, check).then_some(RawStart { odom, team })
    }

    /// None when unknown, or when the referee contradicts the configured team.
    fn team(&self) -> Option<&'static str> {
        let observed = self
            .referee
            .as_ref()
            .filter(|referee| referee.robot_id != 0 && self.is_fresh(&referee.header.stamp))
            .map(|referee| {
                if referee.is_on_blue_team {
                    "blue"
                } else {
                    "red"
                }
            });
        let configured = ["red", "blue"]
            .into_iter()
            .find(|team| *team == self.settings.explicit_team);
        match (observed, configured) {
            (Some(observed), Some(configured)) if observed != configured => None,
            (observed, configured) => observed.or(configured),
        }
    }

    /// One step of the boot capture. None restarts it.
    fn capture_step(&mut self, reset_at: f64) -> Option<Capture> {
        let (pose, stamp) = self.current_pose()?;
        let yaw = self.chassis_yaw()?;
        let raw = self.raw_start(SpawnCheck::Boot)?;
        if stamp < reset_at {
            return None;
        }
        let mut capture = self.capture.take().unwrap_or_else(|| Capture {
            gate: StartGate::new(pose),
            root: pose,
            chassis_yaw: yaw,
            raw_odom: raw.odom,
            samples: 0,
            last_stamp: -1.0,
        });
        let [x, y] = capture.raw_odom;
        if wrap(yaw - capture.chassis_yaw).abs() > BOOT_TOLERANCE
            || (raw.odom[0] - x).hypot(raw.odom[1] - y) > BOOT_TOLERANCE
        {
            return None;
        }
        if stamp > capture.last_stamp {
            capture.samples += 1;
            capture.last_stamp = stamp;
        }
        if capture.gate.update(Some(pose), stamp, self.now()) && capture.samples >= MIN_BOOT_SAMPLES
        {
            self.finish_setup(capture, raw.team, yaw, stamp);
            return None;
        }
        Some(capture)
    }

    fn finish_setup(
        &mut self,
        capture: Capture,
        team: Option<&'static str>,
        chassis_yaw: f64,
        stamp: f64,
    ) {
        let boot = Boot {
            stamp,
            root: capture.root,
            chassis_yaw,
            geometry: self.scan_gate.geometry().copied().unwrap_or_default(),
            team,
            raw_odom: capture.raw_odom,
        };
        if let Err(error) = boot.write(&self.session_dir) {
            self.setup_failed(&error.to_string());
            return;
        }
        self.parked = Some(Parked {
            gate: capture.gate,
            chassis_yaw,
            stamp: node::stamp((stamp * 1e9) as i64),
        });
        self.session = Session::Ready;
        self.workflow.setup_result(true, true);
        log_info!(&*self.node, "MMM boot capture complete; sending ready");
    }

    fn at_start(&mut self) -> bool {
        let (pose, now) = (self.current_pose(), self.now());
        let Some(parked) = &mut self.parked else {
            return false;
        };
        let (pose, stamp) = pose.unzip();
        parked.gate.update(pose, stamp.unwrap_or_default(), now)
    }

    fn is_parked(&mut self) -> bool {
        self.at_start()
            && self.raw_start(SpawnCheck::Save).is_some()
            && self
                .chassis_yaw()
                .zip(self.parked.as_ref())
                .is_some_and(|(yaw, parked)| wrap(yaw - parked.chassis_yaw).abs() <= BOOT_TOLERANCE)
    }

    fn start_save(&mut self) {
        let at_start = self.at_start();
        let decision = decide_save(
            self.session == Session::Ready,
            self.save.is_some(),
            at_start,
            self.protocol.completed_even(),
        );
        self.workflow.save_requested(&self.protocol, decision);
        if decision == SaveDecision::Ignore {
            log_error!(
                &*self.node,
                "MMM save ignored: setup incomplete or save busy"
            );
            return;
        }
        let validated = decision == SaveDecision::Ready;
        // An early failure must not quarantine an earlier save's directory.
        self.output = PathBuf::new();
        if validated && !self.is_parked() {
            self.save_failed(validated, "Ready save lost fresh parked input evidence");
            return;
        }
        if !self.save_map.service_is_ready().unwrap_or(false) || self.scan_gate.geometry_failed() {
            self.save_failed(
                validated,
                "save service unavailable or lidar geometry invalid",
            );
            return;
        }
        self.save_index += 1;
        let kind = if validated { "candidate" } else { "incomplete" };
        self.output = self.session_dir.join(format!("{kind}-{}", self.save_index));
        let request = SaveMap_Request {
            directory: self.output.to_string_lossy().into_owned(),
            // Readiness is committed only after the parked guard passes on the reply.
            validated: false,
            minimum_stamp: self
                .parked
                .as_ref()
                .map(|parked| parked.stamp.clone())
                .unwrap_or_default(),
        };
        self.save = Some(Save {
            validated,
            deadline: self.wall_now() + self.settings.timeout,
            finalizing: None,
        });
        self.save_guard.begin(validated);
        self.save_generation += 1;
        log_warn!(&*self.node, "MMM SAVE STARTING: DO NOT POWER OFF");
        let (worker, generation) = (Arc::clone(&self.worker), self.save_generation);
        let sent = self
            .save_map
            .call_then(request, move |response: SaveMap_Response| {
                if let Some(worker) = worker.get() {
                    drop(worker.run(move |mmm| mmm.on_saved(generation, &response)));
                }
            });
        if let Err(error) = sent {
            self.save_failed(validated, &error.to_string());
        }
    }

    fn on_saved(&mut self, generation: u64, response: &SaveMap_Response) {
        if generation != self.save_generation || self.save.is_none() {
            return;
        }
        let parked = self.is_parked();
        self.save_guard.observe(parked);
        let Some(save) = &mut self.save else {
            return;
        };
        let validated = save.validated;
        if !self.save_guard.accept(response.success) {
            self.save_failed(validated, &response.message);
            return;
        }
        let (candidate, session) = (self.output.clone(), self.session_dir.clone());
        let snapshot = validated.then(|| session.join("snapshot"));
        if let Some(snapshot) = &snapshot {
            self.output.clone_from(snapshot);
        }
        // fsync can take seconds.
        let finalizing = thread::Builder::new()
            .spawn(move || finalize_save(&candidate, &session, snapshot.as_deref()));
        match finalizing {
            Ok(thread) => save.finalizing = Some(thread),
            Err(error) => self.save_failed(validated, &error.to_string()),
        }
    }

    fn save_failed(&mut self, validated: bool, message: &str) {
        self.save = None;
        log_error!(&*self.node, "MMM SAVE FAILED: {message}");
        if validated && self.output.exists() {
            self.quarantine();
        }
        self.workflow.save_result(validated, false);
    }

    fn quarantine(&mut self) {
        // The rename below is what keeps it from being used.
        let _ = fs::write(self.output.join("save.json"), "{\"validated\":false}\n");
        self.save_index += 1;
        let name = format!("incomplete-failed-{}", self.save_index);
        if fs::rename(&self.output, self.session_dir.join(name)).is_err() {
            log_error!(&*self.node, "MMM cannot quarantine failed candidate");
        }
    }

    fn save_succeeded(&mut self, validated: bool) {
        self.save = None;
        log_info!(&*self.node, "MMM SAVE COMPLETE: {}", self.output.display());
        if !validated {
            return;
        }
        self.finished = true;
        if !self.settings.shutdown {
            log_info!(
                &*self.node,
                "MMM Ready save complete; host shutdown request disabled"
            );
            return;
        }
        match write_host_request(&self.settings.request_file) {
            Ok(()) => log_warn!(&*self.node, "MMM host shutdown requested"),
            Err(error) => log_error!(
                &*self.node,
                "MMM saved, but host shutdown request failed: {error}"
            ),
        }
    }

    fn tick(&mut self) {
        let wall = self.wall_now();
        self.protocol.tick(wall);
        self.act();
        if let Session::SettingUp { reset, deadline } = self.session {
            self.set_up(reset, wall >= deadline);
        }
        if self.save.is_some() {
            self.watch_save(wall);
        }
        if self.finished || self.save.is_some() {
            return;
        }
        let at_start = self.session == Session::Ready && self.at_start();
        self.workflow.tick(&mut self.protocol, at_start, wall);
        self.act();
    }

    fn set_up(&mut self, reset: ResetStep, timed_out: bool) {
        if timed_out {
            self.setup_failed("reset/boot capture timeout");
            return;
        }
        match reset {
            ResetStep::Wanted if self.reset.service_is_ready().unwrap_or(false) => {
                self.send_reset()
            }
            ResetStep::Done(at) => self.capture = self.capture_step(at),
            _ => {}
        }
    }

    fn send_reset(&mut self) {
        self.set_reset(ResetStep::Sent);
        let (worker, generation) = (Arc::clone(&self.worker), self.session_generation);
        let request = Reset_Request {
            pause_new_measurements: false,
        };
        let sent = self
            .reset
            .call_then(request, move |response: Reset_Response| {
                if let Some(worker) = worker.get() {
                    drop(worker.run(move |mmm| mmm.on_reset(generation, &response)));
                }
            });
        if let Err(error) = sent {
            self.setup_failed(&error.to_string());
        }
    }

    fn set_reset(&mut self, to: ResetStep) {
        if let Session::SettingUp { reset, .. } = &mut self.session {
            *reset = to;
        }
    }

    fn on_reset(&mut self, generation: u64, response: &Reset_Response) {
        if generation != self.session_generation
            || !matches!(self.session, Session::SettingUp { .. })
        {
            return;
        }
        if response.result == Reset_Response::RESULT_SUCCESS {
            self.set_reset(ResetStep::Done(self.now()));
        } else {
            self.setup_failed("slam_toolbox reset rejected");
        }
    }

    fn watch_save(&mut self, wall: f64) {
        let validated = self.save.as_ref().is_some_and(|save| save.validated);
        if validated && !self.is_parked() {
            self.save_guard.observe(false);
        }
        let Some(save) = &mut self.save else {
            return;
        };
        if let Some(thread) = save.finalizing.take_if(|thread| thread.is_finished()) {
            let result = thread
                .join()
                .unwrap_or_else(|_| Err(io::Error::other("save finalization panicked")));
            let parked = self.is_parked();
            self.save_guard.observe(parked);
            match result {
                Err(error) => self.save_failed(validated, &error.to_string()),
                Ok(()) if self.save_guard.accept(true) => self.save_succeeded(validated),
                Ok(()) => {
                    self.save_failed(validated, "parked guard lost during save completion");
                }
            }
        } else if wall >= save.deadline && save.finalizing.is_none() {
            self.save_generation += 1;
            self.save_failed(
                validated,
                "save service timeout; output may still finish as recovery material",
            );
        } else {
            log_warn!(
                (&*self.node)
                    .throttle(Duration::from_secs(1))
                    .throttle_clock(ThrottleClock::Clock(&self.clock)),
                "MMM SAVE STILL RUNNING: DO NOT POWER OFF"
            );
        }
    }
}

impl Drop for Mmm {
    /// Finishes a save that shutdown interrupted.
    fn drop(&mut self) {
        let finalizing = self.save.as_mut().and_then(|save| save.finalizing.take());
        if let Some(thread) = finalizing {
            let _ = thread.join();
        }
    }
}

fn settings(node: &Node) -> Result<Settings> {
    let text = |name, default| node::string_param(node, name, default);
    let settings = Settings {
        mode: text("localization_mode", "mapping")?,
        save_dir: text("map_save_dir", "/workspaces/isaac_ros-dev/maps")?.into(),
        room: node::param(node, "room", false)?,
        explicit_team: text("explicit_team", "")?,
        shutdown: node::param(node, "shutdown_after_save", false)?,
        request_file: text(
            "shutdown_request_file",
            "/run/thornbots-mmm/poweroff.request",
        )?
        .into(),
        timeout: node::param(node, "timeout_s", 60.0)?,
    };
    if !settings.timeout.is_finite()
        || settings.timeout <= 0.0
        || !["", "red", "blue"].contains(&settings.explicit_team.as_str())
    {
        return Err("MMM timeout/team parameters invalid".into());
    }
    Ok(settings)
}

fn main() -> Result {
    let executor = Context::default_from_env()?.create_basic_executor();
    let node = node::create(&executor, "mmm")?;
    let handle = Arc::new(OnceLock::new());
    let worker = node.create_worker(Mmm {
        node: Arc::clone(&node),
        clock: node.get_clock(),
        started: Instant::now(),
        tf: TfListener::new(&node)?,
        worker: Arc::clone(&handle),
        settings: settings(&node)?,
        pings: node.create_publisher("/dji_serial_bridge/ping_to_mcb".keep_last(10))?,
        reset: node.create_client("/slam_toolbox/reset")?,
        save_map: node.create_client("/map_autosaver/save_now")?,
        protocol: Protocol::default(),
        workflow: Workflow::default(),
        session: Session::Idle,
        session_dir: PathBuf::new(),
        session_generation: 0,
        finished: false,
        scan_gate: ScanGate::default(),
        capture: None,
        parked: None,
        odom: None,
        joints: None,
        referee: None,
        save: None,
        save_guard: SaveGuard::default(),
        save_generation: 0,
        save_index: 0,
        output: PathBuf::new(),
    });
    let _ = handle.set(Arc::clone(&worker));
    let _ping = worker.create_subscription(
        "/dji_serial_bridge/ping_from_mcb".keep_last(10),
        |mmm: &mut Mmm, message: Ping| mmm.on_ping(&message),
    )?;
    let _odom = worker.create_subscription(
        "/odom".sensor_data_qos(),
        |mmm: &mut Mmm, message: Odometry| mmm.odom = Some(message),
    )?;
    let _joints = worker.create_subscription(
        "/joint_states".sensor_data_qos(),
        |mmm: &mut Mmm, message: JointState| mmm.joints = Some(message),
    )?;
    let _referee = worker.create_subscription(
        "/dji_serial_bridge/ref_sys".sensor_data_qos(),
        |mmm: &mut Mmm, message: RefSysStatus| mmm.referee = Some(message),
    )?;
    let _scan = worker.create_subscription(
        "/scan".sensor_data_qos(),
        |mmm: &mut Mmm, message: LaserScan| mmm.on_scan(&message),
    )?;
    let _timer = worker.create_timer_repeating(Duration::from_millis(50), Mmm::tick)?;
    node::spin(executor)
}

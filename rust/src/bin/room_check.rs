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

use std::any::Any;
use std::collections::BTreeMap;
use std::fmt::Display;
use std::fs::{self, File};
use std::io::{self, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use rclrs::*;
use ros_env::builtin_interfaces::msg::Time as Stamp;
use ros_env::diagnostic_msgs::msg::DiagnosticArray;
use ros_env::dji_serial_bridge::msg::{
    ArmorKeypointsArray, CVTarget, RefSysStatus, RobotPose, TargetState,
};
use ros_env::geometry_msgs::msg::{Pose, PoseWithCovarianceStamped};
use ros_env::nav_msgs::msg::Odometry;
use ros_env::rcl_interfaces::msg::Log;
use ros_env::sensor_msgs::msg::{Image, LaserScan};
use ros_env::std_msgs::msg::Header;
use ros_env::tf2_msgs::msg::TFMessage;
use ros_env::vision_msgs::msg::Detection2DArray;
use rosidl_runtime_rs::Message;
use rustix::time::{clock_gettime, ClockId};
use signal_hook::consts::{SIGINT, SIGTERM};
use thornbots_nodes::number_format::general;
use thornbots_nodes::room_check::{
    detector_cadence, is_drop_report, latency_score, number, Cadence, Check, Drift, Geometry, Scan,
    StaleCv, Status, Stream,
};
use thornbots_ros::node::{self, Result};
use thornbots_ros::tf::{self, At, TfListener};

/// CLOCK_MONOTONIC, s
fn wall_now() -> f64 {
    let t = clock_gettime(ClockId::Monotonic);
    (t.tv_sec * 1_000_000_000 + t.tv_nsec) as f64 / 1e9
}

fn seconds(stamp: &Stamp) -> f64 {
    f64::from(stamp.sec) + f64::from(stamp.nanosec) * 1e-9
}

fn csv(value: &str) -> String {
    format!("\"{}\"", value.replace('"', "\"\""))
}

fn row(values: &[f64]) -> String {
    let values: Vec<_> = values.iter().map(|v| general(*v, 17)).collect();
    values.join(",")
}

/// UTC, as `%Y%m%dT%H%M%SZ`
fn utc_name(unix: u64) -> String {
    let (days, s) = (unix / 86_400, unix % 86_400);
    // Gregorian calendar with years starting in March, so that the leap day comes last.
    let days = days + 719_468;
    let (era, day_of_era) = (days / 146_097, days % 146_097);
    let year_of_era =
        (day_of_era - day_of_era / 1_460 + day_of_era / 36_524 - day_of_era / 146_096) / 365;
    let day_of_year = day_of_era - (365 * year_of_era + year_of_era / 4 - year_of_era / 100);
    let shifted_month = (5 * day_of_year + 2) / 153;
    let day = day_of_year - (153 * shifted_month + 2) / 5 + 1;
    let month = (shifted_month + 2) % 12 + 1;
    let year = era * 400 + year_of_era + u64::from(month <= 2);
    format!(
        "{year:04}{month:02}{day:02}T{:02}{:02}{:02}Z",
        s / 3_600,
        s / 60 % 60,
        s % 60
    )
}

/// A file whose errors are checked once, when it is finished.
struct Evidence(io::Result<BufWriter<File>>);

impl Evidence {
    fn create(path: &Path) -> Self {
        Self(File::create(path).map(BufWriter::new))
    }

    fn write(&mut self, text: impl Display) {
        if let Ok(file) = &mut self.0 {
            if let Err(error) = write!(file, "{text}") {
                self.0 = Err(error);
            }
        }
    }

    fn finish(&mut self) -> bool {
        self.0.as_mut().is_ok_and(|file| file.flush().is_ok())
    }
}

struct Parameters {
    node: Node,
    values: BTreeMap<&'static str, String>,
}

impl Parameters {
    fn positive(&mut self, name: &'static str, default: f64) -> Result<f64> {
        let value = node::param(&self.node, name, default)?;
        if !value.is_finite() || value <= 0.0 {
            return Err(format!("{name} must be positive").into());
        }
        self.values.insert(name, format!("{value:.6}"));
        Ok(value)
    }

    fn flag(&mut self, name: &'static str) -> Result<bool> {
        let value = node::param(&self.node, name, false)?;
        self.values.insert(name, value.to_string());
        Ok(value)
    }

    fn text(&mut self, name: &'static str, default: &str) -> Result<String> {
        let value = node::string_param(&self.node, name, default)?;
        self.values.insert(name, value.clone());
        Ok(value)
    }
}

struct Settings {
    duration: f64,
    warmup: f64,
    stale_limit: f64,
    future_limit: f64,
    raw_xy: f64,
    localization_xy: f64,
    yaw: f64,
    pose_hz: f64,
    camera_hz: f64,
    yolo_hz: f64,
    latency: f64,
    camera: bool,
    stale_cv: bool,
    require_referee: bool,
    require_rf2o: bool,
    require_localization: bool,
}

#[derive(Default)]
struct Reports {
    rf2o_failed: usize,
    rf2o_no_increment: usize,
    rf2o: usize,
    slam: usize,
    amcl: usize,
}

#[derive(Clone, Copy, PartialEq)]
enum Phase {
    Warmup,
    Recording,
    Done,
}

struct RoomCheck {
    node: Node,
    clock: Clock,
    tf: TfListener,
    interrupted: Arc<AtomicBool>,
    settings: Settings,
    directory: PathBuf,
    events: Evidence,
    logs: Evidence,
    phase: Phase,
    /// wall s
    begin: f64,
    /// ROS s
    start: f64,
    wall_start: f64,
    previous: (f64, f64),
    last_clock_progress: f64,
    last_map_poll: f64,
    clock_jumps: usize,
    streams: BTreeMap<String, Stream>,
    drifts: BTreeMap<String, Drift>,
    publishers: BTreeMap<String, usize>,
    geometry: Geometry,
    stale_cv: StaleCv,
    latencies: Vec<f64>,
    tracker_states: usize,
    referee_assigned: bool,
    reports: Reports,
    slam_running: bool,
    amcl_running: bool,
}

impl RoomCheck {
    fn now(&self) -> f64 {
        self.clock.now().nsec as f64 / 1e9
    }

    fn simulated(&self) -> bool {
        matches!(self.clock.clock_type(), ClockType::RosTime)
    }

    fn running(&self) -> bool {
        !self.interrupted.load(Ordering::Relaxed)
    }

    fn observe(&mut self, key: &str, header: &Header) {
        self.observe_ahead(key, header, self.settings.future_limit);
    }

    fn observe_ahead(&mut self, key: &str, header: &Header, future_limit: f64) {
        let (now, t) = (self.now(), seconds(&header.stamp));
        self.streams.entry(key.into()).or_default().add(
            now,
            wall_now(),
            t,
            self.settings.stale_limit,
            future_limit,
        );
        self.event(key, t, [0.0; 3]);
    }

    fn event(&mut self, key: &str, t: f64, [a, b, c]: [f64; 3]) {
        let now = self.now();
        let values = row(&[wall_now(), now, t, self.now() - t, a, b, c]);
        self.events.write(format_args!("{},{values}\n", csv(key)));
    }

    fn pose(&mut self, key: &str, pose: &Pose) {
        let (p, q) = (&pose.position, tf::rotation(&pose.orientation));
        let norm: f64 = q.iter().map(|v| v * v).sum();
        let (now, yaw) = (self.now(), tf::yaw(q));
        let drift = self.drifts.entry(key.into()).or_default();
        if !norm.is_finite() || (norm - 1.0).abs() > 0.01 {
            drift.invalidate();
        }
        drift.add(now, p.x, p.y, yaw);
        self.event(&format!("{key} position"), now, [p.x, p.y, yaw]);
    }

    fn on_odometry(&mut self, key: &str, message: &Odometry) {
        self.observe(key, &message.header);
        self.pose(key, &message.pose.pose);
    }

    fn on_scan(&mut self, m: &LaserScan) {
        self.observe("scan", &m.header);
        let scan = Scan {
            bins: m.ranges.len(),
            increment: m.angle_increment.into(),
            angle_min: m.angle_min.into(),
            angle_max: m.angle_max.into(),
        };
        self.geometry.add(scan);
        self.event(
            "scan_geometry",
            seconds(&m.header.stamp),
            [scan.bins as f64, scan.increment, scan.angle_min],
        );
    }

    fn on_tf(&mut self, message: &TFMessage) {
        for t in &message.transforms {
            match (t.header.frame_id.as_str(), t.child_frame_id.as_str()) {
                (_, "head") => self.observe("head TF", &t.header),
                ("map", "nav_odom") => self.observe_ahead("map TF", &t.header, 1.1),
                ("nav_odom", "odom") => self.observe("nav TF", &t.header),
                _ => {}
            }
        }
    }

    fn on_rf2o_quality(&mut self, message: &DiagnosticArray) {
        self.observe("rf2o quality", &message.header);
        for status in &message.status {
            if status.level == 2 {
                self.reports.rf2o_failed += 1;
            }
            self.reports.rf2o_no_increment += status
                .values
                .iter()
                .filter(|kv| kv.key == "increment" && kv.value == "none")
                .count();
        }
    }

    fn on_log(&mut self, message: &Log) {
        let times = row(&[wall_now(), self.now()]);
        self.logs.write(format_args!(
            "{times},{},{},{}\n",
            csv(&message.name),
            message.level,
            csv(&message.msg)
        ));
        if !is_drop_report(&message.msg) {
            return;
        }
        for (name, reports) in [
            ("rf2o", &mut self.reports.rf2o),
            ("slam", &mut self.reports.slam),
            ("amcl", &mut self.reports.amcl),
        ] {
            if message.name.contains(name) {
                *reports += 1;
            }
        }
    }

    fn on_tracker_state(&mut self, message: &TargetState) {
        self.observe("tracker state", &message.header);
        if !message.valid || message.clear {
            return;
        }
        self.tracker_states += 1;
        let capture = seconds(&message.input_stamp);
        if capture <= 0.0 {
            return;
        }
        let latency = self.now() - capture;
        self.latencies.push(latency);
        self.event("capture-state latency", capture, [latency, 0.0, 0.0]);
    }

    fn map_pose(&mut self, wall: f64) {
        if wall - self.last_map_poll < 0.05 {
            return;
        }
        self.last_map_poll = wall;
        // Missing coverage is scored at the end.
        let Ok((root, t)) = self.tf.lookup("map", "root", At::Latest) else {
            return;
        };
        let (now, t) = (self.now(), seconds(&node::stamp(t)));
        if now - t < -self.settings.future_limit || now - t > self.settings.stale_limit {
            return;
        }
        let ([x, y, _], yaw) = (root.translation, root.yaw());
        self.drifts
            .entry("map root".into())
            .or_default()
            .add(now, x, y, yaw);
        self.event("map root position", t, [x, y, yaw]);
    }

    fn graph(&mut self, file: &str) -> Result {
        let mut out = Evidence::create(&self.directory.join(file));
        if !self.running() {
            return Err("interrupted before recording".into());
        }
        let topics: BTreeMap<_, _> = self.node.get_topic_names_and_types()?.into_iter().collect();
        for (topic, types) in topics {
            let n = self.node.count_publishers(&topic)?;
            out.write(format_args!("{topic} publishers={n}"));
            for kind in types {
                out.write(format_args!(" {kind}"));
            }
            out.write('\n');
            let most = self.publishers.entry(topic).or_default();
            *most = n.max(*most);
        }
        for node in self.node.get_node_names()? {
            let name = format!("{}/{}", node.namespace.trim_end_matches('/'), node.name);
            out.write(format_args!("node {name}\n"));
            self.slam_running |= name.contains("slam");
            self.amcl_running |= name.contains("amcl");
        }
        if !out.finish() {
            return Err("graph write failed".into());
        }
        Ok(())
    }

    /// Some once the check is over: whether it passed.
    fn step(&mut self) -> Result<Option<bool>> {
        let wall = wall_now();
        match self.phase {
            Phase::Warmup => {
                let (waited, warmup) = (wall - self.begin, self.settings.warmup);
                let no_clock = self.simulated() && self.clock.now().nsec == 0;
                if self.running() && (waited < warmup || (no_clock && waited < warmup + 10.0)) {
                    return Ok(None);
                }
                self.graph("graph-start.txt")?;
                self.start = self.now();
                self.wall_start = wall_now();
                self.previous = (self.start, self.wall_start);
                self.phase = Phase::Recording;
            }
            Phase::Recording
                if self.running() && wall - self.wall_start < self.settings.duration =>
            {
                self.watch_clock();
                self.map_pose(wall);
            }
            Phase::Recording => {
                self.phase = Phase::Done;
                return self.finish().map(Some);
            }
            Phase::Done => {}
        }
        Ok(None)
    }

    fn watch_clock(&mut self) {
        let (wall, now) = (wall_now(), self.now());
        let (previous_now, previous_wall) = self.previous;
        let skew = (now - previous_now) - (wall - previous_wall);
        if now < previous_now || (skew.abs() > 0.1 && !self.simulated()) {
            self.clock_jumps += 1;
        }
        if now != previous_now {
            self.last_clock_progress = wall;
        }
        self.previous = (now, wall);
    }

    fn finish(&mut self) -> Result<bool> {
        let end = self.now();
        if self.running() {
            self.graph("graph-end.txt")?;
        }
        let mut metrics = Evidence::create(&self.directory.join("metrics.csv"));
        let checks = self.score(end, &mut metrics);
        let mut summary = Evidence::create(&self.directory.join("summary.txt"));
        let failed = checks.iter().any(|check| check.status == Status::Fail);
        let mut report = String::new();
        for check in &checks {
            let status = check.status.name();
            report += &format!("{status} {}: {}\n", check.name, check.detail);
        }
        report += &format!(
            "{} observed checks (SKIP is unverified); evidence: {}\n",
            if failed { "FAIL" } else { "PASS" },
            self.directory.display()
        );
        let _ = io::stdout().write_all(report.as_bytes());
        summary.write(&report);
        let files = [&mut self.events, &mut self.logs, &mut summary, &mut metrics];
        if !files
            .map(Evidence::finish)
            .into_iter()
            .all(|written| written)
        {
            return Err("evidence write failed".into());
        }
        Ok(!failed)
    }

    fn published(&self, topic: &str) -> bool {
        self.publishers.get(topic).is_some_and(|n| *n > 0)
    }

    fn score(&mut self, end: f64, metrics: &mut Evidence) -> Vec<Check> {
        // These have a metrics row even when nothing arrived.
        for key in ["POSE", "head TF", "REF_SYS", "scan", "rf2o"] {
            self.streams.entry(key.into()).or_default();
        }
        let window = (self.start, end);
        let span = end - self.start;
        let mut checks = vec![Check::verdict(
            "clock",
            end > self.start
                && self.start > 0.0
                && self.clock_jumps == 0
                && wall_now() - self.last_clock_progress < 0.5
                && self.running(),
            format!(
                "ROS span {} s; wall {} s; jumps={}",
                number(span),
                number(wall_now() - self.wall_start),
                self.clock_jumps
            ),
        )];
        let settings = &self.settings;
        for key in ["POSE", "head TF"] {
            let limits = Cadence::required(settings.pose_hz, 0.2, 0.1);
            checks.push(self.streams[key].cadence(key, window, &limits));
        }
        let referee = &self.streams["REF_SYS"];
        let limits = Cadence {
            required: settings.require_referee,
            ..Cadence::required(10.0, 0.3, 0.35)
        };
        checks.push(referee.cadence("REF_SYS", window, &limits));
        if referee.count > 0 && !self.referee_assigned {
            let status = if settings.require_referee {
                Status::Fail
            } else {
                Status::Skip
            };
            let detail = "robot_id=0 (no referee)";
            checks.push(Check::new("referee assignment", status, detail));
        }
        checks.push(self.geometry.score());
        let scan = &self.streams["scan"];
        let limits = Cadence::required(10.0, 0.5, 0.5);
        checks.push(scan.cadence("scan delivery", window, &limits));
        checks.push(self.score_rf2o(window));
        checks.push(if self.slam_running || self.amcl_running {
            let (slam, amcl) = (self.reports.slam, self.reports.amcl);
            Check::verdict(
                "SLAM/AMCL drop reports",
                slam == 0 && amcl == 0,
                format!("SLAM={slam} AMCL={amcl} (log reports; throttled, lower bound)"),
            )
        } else {
            let detail = "neither backend discovered";
            Check::new("SLAM/AMCL drop reports", Status::Skip, detail)
        });
        checks.push(self.score_stamps(window, metrics));

        let settings = &self.settings;
        let drift = |key, name, xy, required| {
            let drift = self.drifts.get(key).cloned().unwrap_or_default();
            drift.score(name, span, xy, settings.yaw, required)
        };
        let map_seen = self.streams.contains_key("map TF");
        let (localized, xy) = (settings.require_localization, settings.localization_xy);
        checks.extend([
            drift("raw odom", "raw odom parked", settings.raw_xy, true),
            drift(
                "navigation",
                "navigation parked",
                xy,
                localized || self.published("/localization/odom"),
            ),
            drift(
                "map root",
                "map localization parked",
                xy,
                localized || map_seen,
            ),
        ]);
        if settings.camera {
            let stream = |key| self.streams.get(key).cloned().unwrap_or_default();
            let limits = Cadence::required(settings.camera_hz, 0.2, 0.2);
            checks.extend([
                stream("camera").cadence("camera delivered fps", window, &limits),
                detector_cadence(&stream("YOLO"), &stream("YOLO26"), window, settings.yolo_hz),
                latency_score(
                    self.latencies.clone(),
                    self.tracker_states,
                    settings.future_limit,
                    settings.latency,
                ),
            ]);
        }
        if settings.stale_cv {
            checks.push(self.stale_cv.score(wall_now()).diagnostic());
        }
        checks
    }

    fn score_rf2o(&self, window: (f64, f64)) -> Check {
        let name = "rf2o accepts scans";
        let (scan, rf2o) = (&self.streams["scan"], &self.streams["rf2o"]);
        let required = self.settings.require_rf2o || self.published("/scan_odom");
        if rf2o.count == 0 {
            return rf2o.availability(name, required);
        }
        let reports = &self.reports;
        Check::verdict(
            name,
            scan.count > 0
                && rf2o.count as f64 >= 0.8 * scan.count as f64
                && rf2o.gap(window.0, window.1) <= 0.5
                && reports.rf2o_no_increment == 0
                && reports.rf2o == 0,
            format!(
                "{}/{} outputs/scans; failed-quality={} no-increment={} skip/drop reports={}",
                rf2o.count,
                scan.count,
                reports.rf2o_failed,
                reports.rf2o_no_increment,
                reports.rf2o
            ),
        )
    }

    fn score_stamps(&mut self, (start, end): (f64, f64), metrics: &mut Evidence) -> Check {
        metrics.write(
            "stream,count,hz,receipt_max_gap_s,source_max_gap_s,wall_max_gap_s,\
             future,stale,zero,backwards,max_age_s\n",
        );
        let (mut stamped, mut errors) = (0, 0);
        for (key, s) in &self.streams {
            let rates = row(&[
                s.rate(start, end),
                s.gap(start, end),
                s.max_source_gap,
                s.max_wall_gap,
            ]);
            metrics.write(format_args!(
                "{},{},{rates},{},{},{},{},{}\n",
                csv(key),
                s.count,
                s.future,
                s.stale,
                s.invalid,
                s.backwards,
                general(s.max_age, 17)
            ));
            self.events.write(format_args!(
                "{},0,0,0,0,{},{},{}\n",
                csv(&format!("stamp totals {key}")),
                s.future,
                s.stale,
                s.invalid + s.backwards
            ));
            stamped += s.count;
            errors += s.stamp_errors();
        }
        let detail = if stamped > 0 {
            format!("{errors} future/stale/zero/backwards events (metrics.csv)")
        } else {
            "missing stamped messages".into()
        };
        Check::verdict("stamps", stamped > 0 && errors == 0, detail)
    }
}

/// Subscribes best effort, and ignores what arrives outside the recording.
fn record<M: Message>(
    worker: &Worker<RoomCheck>,
    topic: &str,
    depth: u32,
    callback: impl Fn(&mut RoomCheck, M) + Send + Sync + 'static,
) -> Result<Box<dyn Any>> {
    let subscription = worker.create_subscription(
        topic.keep_last(depth).best_effort(),
        move |check: &mut RoomCheck, message: M| {
            if check.phase == Phase::Recording {
                callback(check, message);
            }
        },
    )?;
    Ok(Box::new(subscription))
}

fn run() -> Result<bool> {
    let executor = Context::default_from_env()?.create_basic_executor();
    let interrupted = Arc::new(AtomicBool::new(false));
    for signal in [SIGINT, SIGTERM] {
        signal_hook::flag::register(signal, Arc::clone(&interrupted))?;
    }
    let node = node::create(&executor, "room_check")?;
    let mut parameters = Parameters {
        node: Arc::clone(&node),
        values: BTreeMap::new(),
    };
    let p = &mut parameters;
    let (duration, warmup) = (
        p.positive("duration_s", 30.0)?,
        p.positive("warmup_s", 3.0)?,
    );
    let settings = Settings {
        duration,
        warmup,
        stale_limit: p.positive("max_stamp_age_s", 0.5)?,
        future_limit: p.positive("max_future_s", 0.05)?,
        raw_xy: p.positive("raw_drift_m", 0.03)?,
        localization_xy: p.positive("localization_drift_m", 0.15)?,
        yaw: p.positive("drift_rad", 0.03)?,
        pose_hz: p.positive("pose_hz", 90.0)?,
        camera_hz: p.positive("camera_hz", 60.0)?,
        yolo_hz: p.positive("yolo_hz", 60.0)?,
        latency: p.positive("latency_s", 0.2)?,
        camera: p.flag("camera")?,
        stale_cv: p.flag("stale_cv")?,
        require_referee: p.flag("require_referee")?,
        require_rf2o: p.flag("require_rf2o")?,
        require_localization: p.flag("require_localization")?,
    };
    let bins = node::param(&node, "scan_bins", 720_i64)?;
    if bins < 2 {
        return Err("scan_bins must be >=2".into());
    }
    p.values.insert("scan_bins", bins.to_string());
    let parent = PathBuf::from(p.text("output_dir", "room-evidence")?);
    let (camera, stale_cv) = (settings.camera, settings.stale_cv);
    let mut stale = StaleCv::default();
    let mut detectors = None;
    if camera || stale_cv {
        detectors = Some((
            p.text("yolo_topic", "/detections_output")?,
            p.text("keypoints_topic", "/cv/armor_keypoints")?,
        ));
        let tau = p.positive("confidence_decay_tau_s", 0.60)?;
        stale.limit = tau * (1.0 / p.positive("clear_confidence", 0.40)?).ln() + 0.05;
    }
    let camera_topic = camera
        .then(|| p.text("camera_topic", "/color/image_raw"))
        .transpose()?;

    let unix = SystemTime::now().duration_since(UNIX_EPOCH)?.as_secs();
    let steady_us = (wall_now() * 1e6) as u64;
    let directory = parent.join(format!("{}-{steady_us}", utc_name(unix)));
    fs::create_dir_all(&parent)
        .and_then(|()| fs::create_dir(&directory))
        .map_err(|e| format!("cannot create evidence directory: {e}"))?;
    let mut events = Evidence::create(&directory.join("observations.csv"));
    let mut logs = Evidence::create(&directory.join("rosout.csv"));
    if events.0.is_err() || logs.0.is_err() {
        return Err("cannot open evidence files".into());
    }
    events.write("event,steady_s,ros_s,stamp_s,age_s,value1,value2,value3\n");
    logs.write("steady_s,ros_s,node,level,message\n");
    let clock = node.get_clock();
    let simulated = matches!(clock.clock_type(), ClockType::RosTime);
    p.values.insert("use_sim_time", simulated.to_string());

    let worker = node.create_worker(RoomCheck {
        node: Arc::clone(&node),
        clock,
        tf: TfListener::new(&node)?,
        interrupted,
        settings,
        directory: directory.clone(),
        events,
        logs,
        phase: Phase::Warmup,
        begin: wall_now(),
        start: 0.0,
        wall_start: 0.0,
        previous: (0.0, 0.0),
        last_clock_progress: 0.0,
        last_map_poll: 0.0,
        clock_jumps: 0,
        streams: BTreeMap::new(),
        drifts: BTreeMap::new(),
        publishers: BTreeMap::new(),
        geometry: Geometry::new(bins as usize),
        stale_cv: stale,
        latencies: Vec::new(),
        tracker_states: 0,
        referee_assigned: false,
        reports: Reports::default(),
        slam_running: false,
        amcl_running: false,
    });
    let mut subscriptions = vec![
        record(
            &worker,
            "/dji_serial_bridge/pose",
            1000,
            |check, m: RobotPose| {
                check.observe("POSE", &m.header);
                check.event(
                    "POSE position/status",
                    seconds(&m.header.stamp),
                    [m.x.into(), m.y.into(), m.odom_status.into()],
                );
            },
        )?,
        record(
            &worker,
            "/dji_serial_bridge/ref_sys",
            1000,
            |check, m: RefSysStatus| {
                check.observe("REF_SYS", &m.header);
                check.referee_assigned |= m.robot_id != 0;
                check.event(
                    "REF_SYS assignment",
                    seconds(&m.header.stamp),
                    [m.robot_id.into(), m.is_on_blue_team.into(), 0.0],
                );
            },
        )?,
        record(&worker, "/scan", 1000, |check, m| check.on_scan(&m))?,
        record(
            &worker,
            "/amcl_pose",
            1000,
            |check, m: PoseWithCovarianceStamped| {
                check.observe("AMCL", &m.header);
                check.pose("AMCL", &m.pose.pose);
            },
        )?,
        record(&worker, "/tf", 5, |check, m| check.on_tf(&m))?,
        record(&worker, "/scan_odom/quality", 1000, |check, m| {
            check.on_rf2o_quality(&m)
        })?,
        record(&worker, "/rosout", 1000, |check, m| check.on_log(&m))?,
    ];
    for (topic, key) in [
        ("/odom", "raw odom"),
        ("/scan_odom", "rf2o"),
        ("/localization/odom", "navigation"),
    ] {
        subscriptions.push(record(&worker, topic, 1000, move |check, m| {
            check.on_odometry(key, &m);
        })?);
    }
    if let Some((boxes, keypoints)) = detectors {
        subscriptions.extend([
            record(&worker, &boxes, 1000, |check, m: Detection2DArray| {
                check.observe("YOLO", &m.header);
                check.stale_cv.detection(wall_now());
            })?,
            record(
                &worker,
                &keypoints,
                1000,
                |check, m: ArmorKeypointsArray| {
                    check.observe("YOLO26", &m.header);
                    check.stale_cv.detection(wall_now());
                },
            )?,
            record(
                &worker,
                "/cv/target_state",
                1000,
                |check, m: TargetState| {
                    check.observe("CV states", &m.header);
                    check.stale_cv.decision(wall_now(), !m.clear);
                },
            )?,
            record(&worker, "/cv/target", 1000, |check, m: CVTarget| {
                check.observe("CV idle looks", &m.header);
                check.stale_cv.decision(wall_now(), false);
            })?,
        ]);
    }
    if let Some(topic) = camera_topic {
        subscriptions.extend([
            record(&worker, &topic, 5, |check, m: Image| {
                check.observe("camera", &m.header);
            })?,
            // Not /cv/target_state: target_manager also sends timer refreshes and clears.
            record(&worker, "/cv/tracker/target_state", 1000, |check, m| {
                check.on_tracker_state(&m);
            })?,
        ]);
    }

    let mut config = Evidence::create(&directory.join("config.txt"));
    for (name, value) in &parameters.values {
        config.write(format_args!("{name}={value}\n"));
    }
    for name in [
        "ROS_DOMAIN_ID",
        "RMW_IMPLEMENTATION",
        "FASTRTPS_DEFAULT_PROFILES_FILE",
    ] {
        let value = std::env::var_os(name).unwrap_or_else(|| "(unset)".into());
        config.write(format_args!("{name}={}\n", value.to_string_lossy()));
    }
    if !config.finish() {
        return Err("configuration write failed".into());
    }
    let mut stdout = io::stdout();
    let _ = writeln!(
        stdout,
        "Park chassis and head for {} wall seconds after {} s discovery. Evidence: {}",
        general(duration, 6),
        general(warmup, 6),
        directory.display()
    );
    if stale_cv {
        let _ = writeln!(
            stdout,
            "STALE CV: show a tracked target, then stop YOLO in its terminal; leave consumers running."
        );
    }

    let (sender, outcome) = mpsc::channel();
    let commands = Arc::clone(executor.commands());
    let _timer =
        worker.create_timer_repeating(Duration::from_millis(1), move |check: &mut RoomCheck| {
            let outcome = match check.step() {
                Ok(None) => return,
                Ok(Some(passed)) => Ok(passed),
                Err(error) => Err(error.to_string()),
            };
            check.phase = Phase::Done;
            let _ = sender.send(outcome);
            commands.halt_spinning();
        })?;
    let mut executor = executor;
    let errors = executor.spin(SpinOptions::default());
    match outcome.try_recv() {
        Ok(outcome) => Ok(outcome?),
        Err(_) => Err(errors.into_iter().next().map_or_else(
            || "stopped before the check finished".into(),
            |error| error.into(),
        )),
    }
}

fn main() -> ExitCode {
    match run() {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(1),
        Err(error) => {
            eprintln!("FAIL room check: {error}");
            ExitCode::from(2)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::utc_name;

    #[test]
    fn utc_names() {
        for (unix, name) in [
            (0, "19700101T000000Z"),
            (951_827_696, "20000229T123456Z"),
            (1_798_761_599, "20261231T235959Z"),
            (1_798_761_600, "20270101T000000Z"),
        ] {
            assert_eq!(utc_name(unix), name);
        }
    }
}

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

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use nix::sched::{sched_getaffinity, CpuSet};
use nix::sys::signal::Signal;
use nix::time::{clock_getcpuclockid, ClockId};
use nix::unistd::{mkdtemp, Pid};
use rclrs::*;
use ros_env::dji_serial_bridge::msg::{
    PanelDetection, PanelDetectionArray, RefSysStatus, TargetState,
};
use ros_env::geometry_msgs::msg::TransformStamped;
use ros_env::tf2_msgs::msg::TFMessage;
use rosbag_tools::process::{Child, Interrupt, Spinner};
use rosbag_tools::{ament, args, bag, cdr, Result};
use thornbots_ros::node::{nanoseconds, stamp};

const DETECTIONS: &str = "/cv/panel_detections";
const ROBOT_PANELS: &str = "/cv/robot_panels";
const TRACKED: &str = "/cv/tracker/target_state";
const MANAGED: &str = "/cv/target_state";
const REF_SYS: &str = "/dji_serial_bridge/ref_sys";

const USAGE: &str = "\
usage: chain_benchmark (--bag DIR | --synthetic SECONDS) [--domain N]
  --save-bag DIR   write the synthetic input as a rosbag and exit
  self-check: --drop-every N   withhold every Nth frame but count it as published
              --delay-ms X     sleep X ms in target_selector's detection callback
";

struct Options {
    bag: String,
    save_bag: String,
    synthetic_s: f64,
    delay_ms: f64,
    drop_every: usize,
    domain: u32,
}

fn parse(mut arguments: impl Iterator<Item = String>) -> Result<Options> {
    let (mut bag, mut save_bag) = (String::new(), String::new());
    let (mut synthetic_s, mut delay_ms) = (0.0, 0.0);
    let (mut drop_every, mut domain) = (0, 99);
    while let Some(key) = arguments.next() {
        let value = arguments.next().ok_or(USAGE)?;
        match key.as_str() {
            "--bag" => bag = value,
            "--save-bag" => save_bag = value,
            "--synthetic" => synthetic_s = args::real(&value)?,
            "--drop-every" => drop_every = args::integer(&value)?,
            "--delay-ms" => delay_ms = args::real(&value)?,
            "--domain" => domain = args::integer(&value)?,
            _ => return Err(USAGE.into()),
        }
    }
    let synthetic = synthetic_s > 0.0;
    if bag.is_empty() != synthetic || (!save_bag.is_empty() && !synthetic) || delay_ms < 0.0 {
        return Err(USAGE.into());
    }
    Ok(Options {
        bag,
        save_bag,
        synthetic_s,
        delay_ms,
        drop_every: usize::try_from(drop_every).map_err(|_| USAGE)?,
        domain: u32::try_from(domain).map_err(|_| USAGE)?,
    })
}

fn steady_ns() -> Result<i64> {
    Ok(Duration::from(ClockId::CLOCK_MONOTONIC.now()?).as_nanos() as i64)
}

fn epoch_ns(time: SystemTime) -> i64 {
    time.duration_since(UNIX_EPOCH)
        .map_or(0, |since| since.as_nanos() as i64)
}

fn system_ns() -> i64 {
    epoch_ns(SystemTime::now())
}

enum Payload {
    Detections(PanelDetectionArray),
    RefSys(RefSysStatus),
    Tf(TFMessage),
}

struct Event {
    at: i64, // ns
    payload: Payload,
}

#[derive(Default)]
struct Input {
    events: Vec<Event>,
    statics: TFMessage,
}

fn add_robot(
    frame: &mut PanelDetectionArray,
    (cx, cy): (f64, f64),
    yaw: f64,
    confidence: f32,
    class_id: i32,
) {
    const RADIUS: f64 = 0.27;
    const HALF_WIDTH: f64 = 0.0675;
    const HALF_HEIGHT: f64 = 0.0275;
    for k in 0..4 {
        let a = yaw + f64::from(k) * PI / 2.0;
        let (nx, ny) = (a.cos(), a.sin());
        let (x, y) = (cx + RADIUS * nx, cy + RADIUS * ny);
        if -(nx * x + ny * y) < 0.4 * x.hypot(y) {
            continue;
        }
        let mut d = PanelDetection {
            header: frame.header.clone(),
            depth_m: x as f32,
            confidence,
            class_id,
            has_normal: true,
            normal_yaw_std: 0.1,
            ..Default::default()
        };
        d.center.x = x as f32;
        d.center.y = y as f32;
        d.normal.x = nx;
        d.normal.y = ny;
        // TL, TR, BR, BL
        for (c, corner) in d.corners.iter_mut().enumerate() {
            let side = if c == 0 || c == 3 {
                HALF_WIDTH
            } else {
                -HALF_WIDTH
            };
            corner.x = (x + side * ny) as f32;
            corner.y = (y - side * nx) as f32;
            corner.z = (if c < 2 { HALF_HEIGHT } else { -HALF_HEIGHT }) as f32;
        }
        frame.detections.push(d);
    }
}

fn synthesize(seconds: f64) -> Input {
    // ns; FRAME_AGE matches sim's publish_latency_s
    const FRAME_AGE: i64 = 60_000_000;
    const TF_AGE: i64 = 5_000_000;
    const EPOCH: i64 = 1_000_000_000;
    let mut input = Input::default();
    for i in 0..(seconds * 60.0).round() as i64 {
        let t = i as f64 / 60.0;
        let at = EPOCH + (t * 1e9).round() as i64;
        let mut frame = PanelDetectionArray::default();
        frame.header.stamp = stamp(at);
        frame.header.frame_id = "camera".into();
        add_robot(&mut frame, (3.0, 0.5 * t.sin()), 4.0 * t, 0.9, 6);
        add_robot(&mut frame, (4.5, -1.5), 2.8, 0.7, 5);
        input.events.push(Event {
            at: at + FRAME_AGE,
            payload: Payload::Detections(frame),
        });
    }
    let transform = |at, parent: &str, child: &str| {
        let mut tf = TransformStamped {
            child_frame_id: child.into(),
            ..Default::default()
        };
        tf.header.stamp = stamp(at);
        tf.header.frame_id = parent.into();
        tf.transform.rotation.w = 1.0;
        tf
    };
    for i in 0..(seconds * 100.0).round() as i64 + 10 {
        let at = EPOCH + i * 10_000_000;
        input.events.push(Event {
            at: at + TF_AGE,
            payload: Payload::Tf(TFMessage {
                transforms: vec![transform(at, "odom", "head")],
            }),
        });
    }
    for i in 0..(seconds * 10.0).ceil() as i64 {
        let at = EPOCH + i * 100_000_000;
        let mut ref_sys = RefSysStatus {
            robot_id: 107,
            is_on_blue_team: true,
            ..Default::default()
        };
        ref_sys.header.stamp = stamp(at);
        input.events.push(Event {
            at,
            payload: Payload::RefSys(ref_sys),
        });
    }
    let mut mount = transform(EPOCH, "head", "camera");
    mount.transform.translation.z = 0.4;
    input.statics.transforms.push(mount);
    input.events.sort_by_key(|event| event.at);
    input
}

fn save(input: &Input, path: &str) -> Result {
    let mut writer = bag::Writer::create(path, BTreeMap::new())?;
    let first = input.events.first().map_or(0, |event| event.at);
    writer.write("/tf_static", &input.statics, first)?;
    for event in &input.events {
        match &event.payload {
            Payload::Detections(m) => writer.write(DETECTIONS, m, event.at)?,
            Payload::RefSys(m) => writer.write(REF_SYS, m, event.at)?,
            Payload::Tf(m) => writer.write("/tf", m, event.at)?,
        }
    }
    writer.finish()
}

fn load(path: &str) -> Result<Input> {
    let mut input = Input::default();
    let mut dynamic_tf = false;
    for raw in bag::read(path, &[DETECTIONS, REF_SYS, "/tf", "/tf_static"])?.messages {
        let payload = match raw.topic.as_str() {
            DETECTIONS => Payload::Detections(cdr::deserialize(&raw.data)?),
            REF_SYS => Payload::RefSys(cdr::deserialize(&raw.data)?),
            "/tf" => {
                dynamic_tf = true;
                Payload::Tf(cdr::deserialize(&raw.data)?)
            }
            _ => {
                let message: TFMessage = cdr::deserialize(&raw.data)?;
                input.statics.transforms.extend(message.transforms);
                continue;
            }
        };
        input.events.push(Event {
            at: raw.received,
            payload,
        });
    }
    if !dynamic_tf {
        return Err("bag has no /tf; target_tracker needs odom->camera".into());
    }
    input.events.sort_by_key(|event| event.at);
    Ok(input)
}

/// The number of frames, and a summary of them.
fn describe(input: &Input) -> Result<(usize, String)> {
    let mut times = Vec::new();
    for event in &input.events {
        let Payload::Detections(m) = &event.payload else {
            continue;
        };
        times.push(event.at);
        if (event.at - nanoseconds(&m.header.stamp)).abs() > 5_000_000_000 {
            return Err("detection stamps are over 5 s from their record time; \
                        record a sim bag with --use-sim-time"
                .into());
        }
    }
    let [first, .., last] = times[..] else {
        return Err(format!("input has no frames on {DETECTIONS}").into());
    };
    let frames = times.len();
    let span = (last - first) as f64 * 1e-9;
    let rate = (frames - 1) as f64 / span;
    Ok((
        frames,
        format!("{frames} frames at {rate:.1} Hz over {span:.1} s"),
    ))
}

struct Chain {
    child: Child,
    trace: PathBuf,
}

fn start(
    name: &str,
    prefix: &Path,
    scratch: &Path,
    environment: &[(&str, String)],
) -> Result<Chain> {
    let library = prefix.join("lib/thornbots_pkg");
    let trace = scratch.join(format!("{name}.trace"));
    let mut command = Command::new(library.join(name));
    command
        .envs(environment.iter().map(|(key, value)| (key, value)))
        .env("LD_PRELOAD", library.join("libcallback_timer.so"))
        .env("CHAIN_BENCHMARK_TRACE", &trace);
    // SIGINT, so the node leaves spin() and writes its trace.
    let child = Child::start(
        name,
        &mut command,
        &scratch.join(format!("{name}.log")),
        Signal::SIGINT,
        Duration::from_secs(5),
    )?;
    Ok(Chain { child, trace })
}

struct MachineCpu {
    busy: f64,
    total: f64,
}

impl MachineCpu {
    fn now() -> Self {
        let text = fs::read_to_string("/proc/stat").unwrap_or_default();
        let mut out = Self {
            busy: 0.0,
            total: 0.0,
        };
        let values = text.split_whitespace().skip(1).take(8);
        for (i, value) in values.map_while(|v| v.parse::<f64>().ok()).enumerate() {
            out.total += value;
            // idle, iowait
            if i != 3 && i != 4 {
                out.busy += value;
            }
        }
        out
    }
}

/// Highest one-second CPU use: each process in cores, and the machine as a fraction.
struct PeakCpu {
    nodes: Vec<f64>,
    machine: f64,
}

fn sample_cpu(clocks: &[ClockId], done: &AtomicBool) -> PeakCpu {
    let now = || -> Vec<f64> {
        clocks
            .iter()
            .map(|clock| clock.now().map_or(0.0, |t| Duration::from(t).as_secs_f64()))
            .collect()
    };
    let mut peak = PeakCpu {
        nodes: vec![0.0; clocks.len()],
        machine: 0.0,
    };
    let (mut last, mut machine) = (now(), MachineCpu::now());
    let mut begin = std::time::Instant::now();
    while !done.load(Ordering::Relaxed) {
        thread::sleep(Duration::from_millis(50));
        let wall = begin.elapsed().as_secs_f64();
        if wall < 1.0 {
            continue;
        }
        begin = std::time::Instant::now();
        let cpu = now();
        for ((peak, cpu), last) in peak.nodes.iter_mut().zip(&cpu).zip(&last) {
            *peak = peak.max((cpu - last) / wall);
        }
        last = cpu;
        let next = MachineCpu::now();
        if next.total > machine.total {
            peak.machine = peak
                .machine
                .max((next.busy - machine.busy) / (next.total - machine.total));
        }
        machine = next;
    }
    peak
}

/// Input stamp to source timestamp, ns.
type Outputs = Arc<Mutex<BTreeMap<i64, i64>>>;

fn lock(outputs: &Outputs) -> MutexGuard<'_, BTreeMap<i64, i64>> {
    outputs.lock().unwrap_or_else(PoisonError::into_inner)
}

struct Bench {
    node: Node,
    interrupt: Interrupt,
    tracked: Outputs,
    managed: Outputs,
    detections: Publisher<PanelDetectionArray>,
    ref_sys: Publisher<RefSysStatus>,
    tf: Publisher<TFMessage>,
    tf_static: Publisher<TFMessage>,
    _subscriptions: [WorkerSubscription<TargetState, ()>; 2],
}

struct Replayed {
    published: BTreeSet<i64>, // ns
    input_age_ms: Vec<f64>,
    worst_late_ms: f64,
}

impl Bench {
    fn new(executor: &Executor, interrupt: Interrupt) -> Result<Self> {
        let node = executor.create_node("chain_benchmark")?;
        let worker = node.create_worker(());
        let (tracked, managed) = (Outputs::default(), Outputs::default());
        let observe = |topic: &str, outputs: &Outputs| {
            let outputs = Arc::clone(outputs);
            worker.create_subscription(
                topic.keep_last(1000),
                move |_: &mut (), m: TargetState, info: MessageInfo| {
                    // Invalid but still selected: the tracker dropped the frame (no TF).
                    if m.clear || (!m.valid && m.selected_track) {
                        return;
                    }
                    lock(&outputs)
                        .entry(nanoseconds(&m.input_stamp))
                        .or_insert(info.source_timestamp.map_or(0, epoch_ns));
                },
            )
        };
        Ok(Self {
            _subscriptions: [observe(TRACKED, &tracked)?, observe(MANAGED, &managed)?],
            detections: node.create_publisher(DETECTIONS.keep_last(10))?,
            ref_sys: node.create_publisher(REF_SYS.sensor_data_qos())?,
            tf: node.create_publisher("/tf".keep_last(100))?,
            tf_static: node.create_publisher("/tf_static".keep_last(1).transient_local())?,
            node,
            interrupt,
            tracked,
            managed,
        })
    }

    fn check(&self, nodes: &mut [Chain]) -> Result {
        self.interrupt.check()?;
        for node in nodes {
            if !node.child.running() {
                return Err(format!("{} exited", node.child.name()).into());
            }
        }
        Ok(())
    }

    fn connected(&self) -> Result<bool> {
        Ok(!lock(&self.tracked).is_empty()
            && self.node.count_publishers(MANAGED)? > 0
            && self.tf.get_subscription_count()? > 0
            && self.ref_sys.get_subscription_count()? > 0
            && self.node.count_subscriptions(TRACKED)? == 2)
    }

    fn warm_up(&self, nodes: &mut [Chain], statics: &TFMessage) -> Result {
        self.tf_static.publish(statics)?;
        let begin = std::time::Instant::now();
        let mut settled = None;
        while settled.is_none_or(|at| std::time::Instant::now() < at) {
            if begin.elapsed() > Duration::from_secs(15) {
                return Err("the chain did not come up in 15 s".into());
            }
            self.check(nodes)?;
            let mut empty = PanelDetectionArray::default();
            empty.header.stamp = stamp(system_ns());
            empty.header.frame_id = "camera".into();
            self.detections.publish(empty)?;
            if settled.is_none() && self.connected()? {
                settled = Some(std::time::Instant::now() + Duration::from_secs(1));
            }
            thread::sleep(Duration::from_millis(16));
        }
        thread::sleep(Duration::from_millis(300));
        lock(&self.tracked).clear();
        lock(&self.managed).clear();
        Ok(())
    }

    fn replay(&self, input: Input, drop_every: usize, nodes: &mut [Chain]) -> Result<Replayed> {
        let mut out = Replayed {
            published: BTreeSet::new(),
            input_age_ms: Vec::new(),
            worst_late_ms: 0.0,
        };
        let first = input.events.first().map_or(0, |event| event.at);
        let steady_start = steady_ns()? + 100_000_000;
        let shift = system_ns() + 100_000_000 - first;
        let restamp = |t: &mut ros_env::builtin_interfaces::msg::Time| {
            let ns = nanoseconds(t);
            if ns != 0 {
                *t = stamp(ns + shift);
            }
        };
        let mut frame = 0;
        for event in input.events {
            let due = steady_start + event.at - first;
            let early = due - steady_ns()?;
            thread::sleep(Duration::from_nanos(u64::try_from(early).unwrap_or(0)));
            out.worst_late_ms = out.worst_late_ms.max((steady_ns()? - due) as f64 * 1e-6);
            self.check(nodes)?;
            match event.payload {
                Payload::Detections(mut m) => {
                    restamp(&mut m.header.stamp);
                    for d in &mut m.detections {
                        restamp(&mut d.header.stamp);
                    }
                    let stamped = nanoseconds(&m.header.stamp);
                    out.published.insert(stamped);
                    out.input_age_ms.push((system_ns() - stamped) as f64 * 1e-6);
                    frame += 1;
                    if drop_every != 0 && frame % drop_every == 0 {
                        continue;
                    }
                    self.detections.publish(m)?;
                }
                Payload::Tf(mut m) => {
                    for t in &mut m.transforms {
                        restamp(&mut t.header.stamp);
                    }
                    self.tf.publish(m)?;
                }
                Payload::RefSys(mut m) => {
                    restamp(&mut m.header.stamp);
                    self.ref_sys.publish(m)?;
                }
            }
        }
        thread::sleep(Duration::from_secs(1));
        self.check(nodes)?;
        Ok(out)
    }
}

/// ms from stamp to publish, for the frames the replay published.
fn latencies(outputs: &Outputs, published: &BTreeSet<i64>) -> Vec<f64> {
    lock(outputs)
        .iter()
        .filter(|(stamp, _)| published.contains(stamp))
        .map(|(stamp, sent)| (sent - stamp) as f64 * 1e-6)
        .collect()
}

#[derive(Default)]
struct Trace {
    calls: BTreeMap<String, Vec<f64>>, // ms
    publishes: BTreeMap<String, usize>,
}

fn read_trace(node: &Chain, since: i64) -> Result<Trace> {
    let name = node.child.name();
    let text =
        fs::read_to_string(&node.trace).map_err(|_| format!("{name} wrote no callback trace"))?;
    parse_trace(&text, since).ok_or_else(|| {
        format!(
            "{name} timed no callbacks; a Rust node needs thornbots_ros::node::subscribe and timer"
        )
        .into()
    })
}

/// None when no callback was ever timed, even before `since`.
fn parse_trace(text: &str, since: i64) -> Option<Trace> {
    let mut out = Trace::default();
    let mut timed = false;
    for line in text.lines() {
        let mut fields = line.splitn(4, ' ');
        let (Some(kind), Some(start), Some(duration), Some(name)) =
            (fields.next(), fields.next(), fields.next(), fields.next())
        else {
            break;
        };
        let (Ok(start), Ok(duration)) = (start.parse::<i64>(), duration.parse::<i64>()) else {
            break;
        };
        timed |= kind == "call";
        if start < since {
            continue;
        }
        if kind == "publish" {
            *out.publishes.entry(name.into()).or_default() += 1;
        } else {
            let calls = out.calls.entry(name.into()).or_default();
            calls.push(duration as f64 * 1e-6);
        }
    }
    timed.then_some(out)
}

fn dropped(published: usize, processed: usize) -> String {
    let lost = published as i64 - processed as i64;
    let percent = if published > 0 {
        100.0 * lost as f64 / published as f64
    } else {
        0.0
    };
    format!("{lost}/{published} ({percent:.2}%)")
}

fn row(name: &str, ms: &[f64], drops: &str, cpu: &str) {
    let mut ms = ms.to_vec();
    ms.sort_by(f64::total_cmp);
    print!("| {name} | {}", ms.len());
    for q in [0.50, 0.95, 0.99, 1.0] {
        match ms.get((q * ms.len().saturating_sub(1) as f64) as usize) {
            Some(value) => print!(" | {value:.3}"),
            None => print!(" | -"),
        }
    }
    println!(" | {drops} | {cpu} |");
}

struct Measured {
    replayed: Replayed,
    peak: PeakCpu,
    /// In chain order.
    traces: Vec<(String, Trace)>,
}

fn measure(
    options: &Options,
    input: Input,
    executor: Executor,
    bench: &Bench,
    prefix: &Path,
    scratch: &Path,
) -> Result<Measured> {
    let config = prefix.join("share/thornbots_pkg/config");
    let udp = [
        (
            "FASTRTPS_DEFAULT_PROFILES_FILE",
            config
                .join("fastdds_udp_only_local.xml")
                .display()
                .to_string(),
        ),
        ("ROS_AUTOMATIC_DISCOVERY_RANGE", "SYSTEM_DEFAULT".into()),
    ];
    let delay = [
        ("CHAIN_BENCHMARK_DELAY_TOPIC", DETECTIONS.into()),
        (
            "CHAIN_BENCHMARK_DELAY_MS",
            format!("{:.6}", options.delay_ms),
        ),
    ];
    let selector: &[_] = if options.delay_ms > 0.0 { &delay } else { &[] };
    let mut nodes = vec![
        start("target_selector", prefix, scratch, selector)?,
        start("target_tracker", prefix, scratch, &udp)?,
        start("target_manager", prefix, scratch, &udp)?,
    ];
    let clocks = nodes
        .iter()
        .map(|node| Ok(clock_getcpuclockid(node.child.pid())?))
        .collect::<Result<Vec<_>>>()?;

    let spinner = Spinner::start(executor);
    bench.warm_up(&mut nodes, &input.statics)?;
    let since = steady_ns()?;
    let done = AtomicBool::new(false);
    let (replayed, peak) = thread::scope(|scope| {
        let sampler = scope.spawn(|| sample_cpu(&clocks, &done));
        let replayed = bench.replay(input, options.drop_every, &mut nodes);
        done.store(true, Ordering::Relaxed);
        (replayed, sampler.join())
    });
    let replayed = replayed?;
    let peak = peak.map_err(|_| "the CPU sampler failed")?;
    drop(spinner);
    let mut traces = Vec::new();
    for node in &mut nodes {
        node.child.stop();
    }
    for node in &nodes {
        traces.push((node.child.name().to_owned(), read_trace(node, since)?));
    }
    Ok(Measured {
        replayed,
        peak,
        traces,
    })
}

fn cores() -> usize {
    sched_getaffinity(Pid::from_raw(0)).map_or(0, |set| {
        (0..CpuSet::count())
            .filter(|&cpu| set.is_set(cpu) == Ok(true))
            .count()
    })
}

fn run(options: &Options) -> Result {
    let input = if options.bag.is_empty() {
        synthesize(options.synthetic_s)
    } else {
        load(&options.bag)?
    };
    let (frames, summary) = describe(&input)?;
    if !options.save_bag.is_empty() {
        save(&input, &options.save_bag)?;
        println!("wrote synthetic input, {summary}, to {}", options.save_bag);
        return Ok(());
    }

    let prefix = ament::prefix("thornbots_pkg")?;
    std::env::set_var("ROS_DOMAIN_ID", options.domain.to_string());
    std::env::set_var(
        "FASTRTPS_DEFAULT_PROFILES_FILE",
        prefix.join("share/thornbots_pkg/config/fastdds_local.xml"),
    );
    std::env::remove_var("ROS_AUTOMATIC_DISCOVERY_RANGE");

    let executor = Context::new([], InitOptions::new())?.create_basic_executor();
    let bench = Bench::new(&executor, Interrupt::install()?)?;
    thread::sleep(Duration::from_secs(1));
    for other in bench.node.get_node_names()? {
        let name = format!("{}/{}", other.namespace.trim_end_matches('/'), other.name);
        if name != "/chain_benchmark" && !name.starts_with("/_") {
            return Err(format!(
                "ROS domain {} is in use by {name}; pick an empty one with --domain",
                options.domain
            )
            .into());
        }
    }

    let scratch = mkdtemp(&std::env::temp_dir().join("chain_benchmark-XXXXXX"))?;
    let logs = scratch.display().to_string();
    let Measured {
        replayed,
        peak,
        mut traces,
    } = measure(options, input, executor, &bench, &prefix, &scratch)
        .map_err(|e| format!("{e}; node logs: {logs}"))?;

    let mut label = if options.bag.is_empty() {
        "SYNTHETIC input".to_owned()
    } else {
        format!("bag {}", options.bag)
    };
    if options.drop_every != 0 {
        label += &format!(", INJECTED drop 1 in {}", options.drop_every);
    }
    if options.delay_ms > 0.0 {
        label += &format!(", INJECTED delay {:.1} ms", options.delay_ms);
    }
    println!(
        "package prefix: {}\nhost: {}, {} cores\ninput: {summary}; replay at most {:.3} ms late",
        prefix.display(),
        nix::sys::utsname::uname()?.machine().to_string_lossy(),
        cores(),
        replayed.worst_late_ms
    );
    if replayed.worst_late_ms > 1000.0 / 60.0 {
        println!(
            "WARNING: replay fell over a 60 Hz frame behind and caught up in a burst; \
             drops and tail latency include host contention"
        );
    }
    println!(
        "\n| {label} | n | p50 ms | p95 ms | p99 ms | max ms | dropped/published | peak CPU |\n\
         | --- | --- | --- | --- | --- | --- | --- | --- |"
    );
    let inputs = [DETECTIONS, ROBOT_PANELS, TRACKED];
    let mut sent = frames;
    for (i, (name, trace)) in traces.iter_mut().enumerate() {
        let calls = trace.calls.remove(inputs[i]).unwrap_or_default();
        row(
            &format!("{name} {}", inputs[i]),
            &calls,
            &dropped(sent, calls.len()),
            &format!("{:.1}% of a core", 100.0 * peak.nodes[i]),
        );
        for (topic, ms) in &trace.calls {
            if topic != "/parameter_events" {
                row(&format!("{name} {topic}"), ms, "", "");
            }
        }
        if let Some(next) = inputs.get(i + 1) {
            sent = trace.publishes.get(*next).copied().unwrap_or(0);
        }
    }
    let tracked = latencies(&bench.tracked, &replayed.published);
    row(
        "header stamp -> replay publish",
        &replayed.input_age_ms,
        "",
        "",
    );
    row(
        &format!("header stamp -> {TRACKED}"),
        &tracked,
        &dropped(frames, tracked.len()),
        "",
    );
    row(
        &format!("header stamp -> {MANAGED}"),
        &latencies(&bench.managed, &replayed.published),
        "",
        "",
    );
    println!(
        "| whole machine |  |  |  |  |  |  | {:.1}% of all cores |",
        100.0 * peak.machine
    );
    if tracked.is_empty() {
        return Err(format!(
            "no frame reached {TRACKED} (does the input's TF link odom to the camera frame?); \
             node logs: {logs}"
        )
        .into());
    }
    fs::remove_dir_all(scratch)?;
    Ok(())
}

fn main() -> ExitCode {
    match parse(std::env::args().skip(1)).and_then(|options| run(&options)) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("chain_benchmark: {error}");
            ExitCode::from(2)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_trace_is_split_by_kind_and_start_time() {
        let text = "call 5 1000000 /old\npublish 10 0 /out\ncall 11 2500000 timer 5 ms\n";
        let trace = parse_trace(text, 10).unwrap();
        assert_eq!(trace.publishes["/out"], 1);
        assert_eq!(trace.calls["timer 5 ms"], [2.5]);
        assert!(!trace.calls.contains_key("/old"));
        assert!(parse_trace("call 5 1 /old\n", 10).is_some());
    }

    #[test]
    fn a_node_that_times_nothing_is_not_reported_as_dropping_everything() {
        assert!(parse_trace("publish 10 0 /out\n", 0).is_none());
        assert!(parse_trace("", 0).is_none());
    }

    #[test]
    fn drops_are_counted_against_what_was_published() {
        assert_eq!(dropped(240, 216), "24/240 (10.00%)");
        assert_eq!(dropped(0, 0), "0/0 (0.00%)");
        assert_eq!(dropped(2, 3), "-1/2 (-50.00%)");
    }
}

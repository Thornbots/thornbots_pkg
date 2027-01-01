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

//! The steps that read the running robot.

use std::cell::{Cell, RefCell};
use std::collections::{BTreeSet, VecDeque};
use std::fs;
use std::os::unix::fs::DirBuilderExt;
use std::path::{Path, PathBuf};
use std::rc::Rc;
use std::time::{Duration, Instant};

use rclrs::*;
use ros_env::dji_serial_bridge::msg::RefSysStatus;
use ros_env::geometry_msgs::msg::PoseWithCovarianceStamped;
use ros_env::nav_msgs::msg::{OccupancyGrid, Odometry};
use ros_env::rcl_interfaces::srv::{GetParameters, GetParameters_Request};
use ros_env::sensor_msgs::msg::{JointState, LaserScan};
use ros_env::slam_toolbox::srv::{
    Pause, Pause_Request, SerializePoseGraph, SerializePoseGraph_Request,
};
use ros_env::std_msgs::msg::String as StringMsg;
use ros_env::std_srvs::srv::{Empty, Empty_Request, Empty_Response};
use serde_json::{Map, Value};
use thornbots_ros::node::nanoseconds;
use thornbots_ros::tf::{self, At, TfListener};

use crate::operator::cli::Gates;
use crate::operator::error::{Error, Result};
use crate::operator::field::{key, numbers, verify_return, verify_start, Pose};
use crate::operator::gates::{
    age, chassis_yaw, geometry_matches, scan_geometry, BootSample, BootSamples, Convergence,
    Geometry, Inputs, ScanCheck,
};
use crate::operator::map::{MapInfo, Raster, FREE, OCCUPIED, UNKNOWN};
use crate::operator::python;
use crate::operator::ros::Runtime;
use crate::operator::say;
use crate::operator::session::{boot_json, create_dirs, read_json, validate_bundle, Metadata};
use crate::operator::stack::Interrupts;
use crate::operator::starts::{Config, Starts, Team};

/// How a step waits for the robot; s.
#[derive(Clone, Copy, Debug)]
pub struct Waiting {
    pub sim_time: bool,
    pub timeout: f64,
    pub max_age: f64,
}

/// Which inputs a step expects.
#[derive(Clone, Copy, Debug)]
pub struct Expect {
    pub room: bool,
    pub no_referee: bool,
    pub team: Option<Team>,
    pub session: bool,
}

pub const SESSION_TOPIC: &str = "/operator_workflow/session";

fn now(clock: &Clock) -> i64 {
    clock.now().nsec
}

pub fn preflight(
    runtime: &mut Runtime,
    interrupts: &mut Interrupts,
    waiting: Waiting,
) -> Result<Geometry> {
    let check = Rc::new(RefCell::new(ScanCheck::default()));
    let (shared, clock) = (Rc::clone(&check), runtime.clock.clone());
    let scans = runtime.subscribe("/scan".sensor_data_qos(), move |scan: LaserScan| {
        shared.borrow_mut().add(&scan, now(&clock), waiting.max_age)
    })?;
    let result = runtime.wait(interrupts, waiting.timeout, || {
        Ok(check.borrow().count >= 20)
    });
    runtime.unsubscribe(scans);
    result?;
    let geometry = check.borrow().geometry.unwrap_or_default();
    say(format!(
        "PREFLIGHT OK: 20 fresh scans, fixed geometry {}",
        python::repr_floats(&geometry)
    ));
    Ok(geometry)
}

/// Waits for the robot's raw inputs. They stay subscribed, so a referee that later disagrees with
/// the operator still ends the step.
pub fn observe_inputs(
    runtime: &mut Runtime,
    interrupts: &mut Interrupts,
    waiting: Waiting,
    expect: Expect,
) -> Result<Map<String, Value>> {
    let inputs = Inputs::new(expect.room, expect.no_referee, expect.team, expect.session)?;
    let inputs = Rc::new(RefCell::new(inputs));
    let (shared, clock) = (Rc::clone(&inputs), runtime.clock.clone());
    runtime.subscribe("/odom".sensor_data_qos(), move |message: Odometry| {
        shared
            .borrow_mut()
            .on_odom(&message, now(&clock), waiting.max_age);
        Ok(())
    })?;
    let shared = Rc::clone(&inputs);
    runtime.subscribe(
        "/dji_serial_bridge/ref_sys".sensor_data_qos(),
        move |message: RefSysStatus| shared.borrow_mut().on_ref_sys(&message),
    )?;
    if expect.session {
        let shared = Rc::clone(&inputs);
        runtime.subscribe(
            SESSION_TOPIC.keep_last(1).transient_local(),
            move |message: StringMsg| {
                shared.borrow_mut().on_session(message.data);
                Ok(())
            },
        )?;
    }
    runtime
        .wait(interrupts, waiting.timeout, || Ok(inputs.borrow().ready()))
        .map_err(|e| e.reworded(|| inputs.borrow().timeout()))?;
    let result = inputs.borrow().result();
    Ok(result)
}

fn root_pose(tf: &TfListener, at: At) -> Option<(Pose, i64)> {
    let (root, stamp) = tf.lookup("map", "root", at).ok()?;
    let [x, y, _] = root.translation;
    Some(([x, y, root.yaw()], stamp))
}

/// Writes `output`, which must not exist.
pub fn capture_boot(
    output: &Path,
    waiting: Waiting,
    metadata: &Metadata,
    config: &Config,
    interrupts: &mut Interrupts,
) -> Result {
    if output.exists() {
        return Err(Error::invalid("boot capture exists; choose a new file"));
    }
    let mut runtime = Runtime::new(waiting.sim_time, interrupts)?;
    let tf = TfListener::new(&runtime.node)?;
    let live = observe_inputs(
        &mut runtime,
        interrupts,
        waiting,
        Expect {
            room: metadata.room,
            no_referee: metadata.no_referee,
            team: metadata.team,
            session: true,
        },
    )?;
    let geometry = preflight(&mut runtime, interrupts, waiting)?;

    let pending = Rc::new(RefCell::new(VecDeque::new()));
    let shared = Rc::clone(&pending);
    runtime.subscribe("/joint_states".keep_last(20), move |message: JointState| {
        let mut pending = shared.borrow_mut();
        if pending.len() == 300 {
            pending.pop_front();
        }
        pending.push_back((nanoseconds(&message.header.stamp), chassis_yaw(&message)));
        Ok(())
    })?;
    let clock = runtime.clock.clone();
    let mut samples = BootSamples::default();
    runtime
        .wait(interrupts, waiting.timeout, || {
            let mut pending = pending.borrow_mut();
            while let Some(&(stamp, yaw)) = pending.front() {
                let age = age(now(&clock), stamp);
                if let Some(chassis_yaw) = yaw.filter(|_| age <= waiting.max_age) {
                    if samples.is_new(stamp) {
                        let root = root_pose(&tf, At::Time(stamp)).filter(|_| age >= 0.0);
                        // Its transform may still arrive.
                        let Some((root, _)) = root else {
                            return Ok(false);
                        };
                        let sample = BootSample {
                            stamp,
                            root,
                            chassis_yaw,
                        };
                        if samples.add(sample) {
                            return Ok(true);
                        }
                    }
                }
                pending.pop_front();
            }
            Ok(false)
        })
        .map_err(|e| {
            e.reworded(|| {
                "boot-pose timeout: need stamped map->root TF and fresh chassis_yaw".into()
            })
        })?;
    let mut boot = boot_json(samples.parked()?, &geometry, live);
    if !metadata.room {
        let starts = match metadata.team_starts {
            Some(starts) => starts,
            None => config.starts(&[], None)?,
        };
        boot["team_starts"] = starts.to_json();
    }
    if let Some(parent) = output.parent() {
        create_dirs(parent)?;
    }
    write_new(output, &python::json_pretty(&boot))?;
    say(format!(
        "BOOT CAPTURE OK: {}: {}",
        output.display(),
        python::repr(&boot)
    ));
    Ok(())
}

fn write_new(path: &Path, text: &str) -> Result {
    use std::io::Write;
    fs::File::create_new(path)
        .and_then(|mut file| file.write_all(text.as_bytes()))
        .map_err(|e| Error::file(&e, path))
}

fn current_root(
    runtime: &mut Runtime,
    interrupts: &mut Interrupts,
    waiting: Waiting,
) -> Result<Pose> {
    let tf = TfListener::new(&runtime.node)?;
    let clock = runtime.clock.clone();
    let mut root = None;
    runtime
        .wait(interrupts, waiting.timeout, || {
            root = root_pose(&tf, At::Latest)
                .filter(|(_, stamp)| age(now(&clock), *stamp).abs() <= waiting.max_age);
            Ok(root.is_some())
        })
        .map_err(|e| {
            e.reworded(|| {
                "timeout waiting for fresh map->root TF; stay parked and check stack".into()
            })
        })?;
    Ok(root.map(|(pose, _)| pose).unwrap_or_default())
}

/// A hidden directory that becomes the snapshot, or is removed.
struct Stage(PathBuf);

impl Stage {
    fn create(parent: &Path) -> Result<Self> {
        let id = new_uuid()?;
        let path = parent.join(format!(".mapping-{}", &id[..8]));
        fs::DirBuilder::new()
            .mode(0o700)
            .create(&path)
            .map_err(|e| Error::file(&e, &path))?;
        Ok(Self(path))
    }
}

impl Drop for Stage {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

pub fn new_uuid() -> Result<String> {
    let path = Path::new("/proc/sys/kernel/random/uuid");
    crate::operator::error::read_text(path).map(|id| id.trim().to_string())
}

fn occupancy_raster(grid: &OccupancyGrid) -> Result<Raster> {
    let (width, height) = (grid.info.width as usize, grid.info.height as usize);
    let size = grid.data.len();
    if width.checked_mul(height) != Some(size) {
        return Err(Error::invalid(format!(
            "cannot reshape array of size {size} into shape ({height},{width})"
        )));
    }
    if size == 0 {
        return Err(Error::invalid("empty occupancy image"));
    }
    let shade = |cell: &i8| match cell {
        0..=20 => FREE,
        65..=100 => OCCUPIED,
        _ => UNKNOWN,
    };
    Ok(Raster {
        width,
        height,
        // The grid starts at the bottom row, the image at the top.
        pixels: grid.data.rchunks(width).flatten().map(shade).collect(),
    })
}

/// Writes the snapshot `output`, which must not exist.
pub fn save(
    output: &Path,
    boot_path: &Path,
    waiting: Waiting,
    metadata: &Metadata,
    interrupts: &mut Interrupts,
) -> Result {
    if output.exists() {
        return Err(Error::invalid(
            "output exists; choose a new snapshot directory",
        ));
    }
    let parent = output.parent().unwrap_or(Path::new("/"));
    create_dirs(parent)?;
    let mut runtime = Runtime::new(waiting.sim_time, interrupts)?;
    let stage = Stage::create(parent)?;
    let geometry = preflight(&mut runtime, interrupts, waiting)?;
    let boot = read_json(boot_path)?;
    let expect = Expect {
        room: metadata.room,
        no_referee: metadata.no_referee,
        team: metadata.team,
        session: true,
    };
    let live = observe_inputs(&mut runtime, interrupts, waiting, expect)?;
    let root = current_root(&mut runtime, interrupts, waiting)?;
    verify_return(&boot, root, &live["session_id"])?;
    if !geometry_matches(&numbers(&boot, "geometry")?, &geometry) {
        return Err(Error::invalid("scan geometry differs from boot capture"));
    }
    let copy = stage.0.join("boot.json");
    fs::copy(boot_path, &copy).map_err(|e| Error::file(&e, boot_path))?;

    let latest: Rc<RefCell<Option<OccupancyGrid>>> = Rc::default();
    let shared = Rc::clone(&latest);
    runtime.subscribe("/map".keep_last(1).transient_local(), move |grid| {
        *shared.borrow_mut() = Some(grid);
        Ok(())
    })?;
    let serialize = runtime
        .node
        .create_client::<SerializePoseGraph>("/slam_toolbox/serialize_map")?;
    runtime.wait(interrupts, waiting.timeout, || {
        Ok(latest.borrow().is_some() && serialize.service_is_ready()?)
    })?;
    let grid = latest.take().unwrap_or_default();
    let stamp = nanoseconds(&grid.header.stamp);
    let map_age = age(now(&runtime.clock), stamp);
    if grid.header.frame_id != "map" || !(0.0..=waiting.max_age).contains(&map_age) {
        return Err(Error::invalid(format!(
            "expected fresh map frame; frame={}, age={}",
            grid.header.frame_id,
            python::float(map_age)
        )));
    }
    let boot_stamp = key(&boot, "stamp_ns")?.as_i64();
    if boot_stamp.is_none_or(|boot| stamp < boot) {
        return Err(Error::invalid(
            "map predates boot capture; wrong session or clock reset",
        ));
    }
    let origin = &grid.info.origin;
    let info = MapInfo::new(
        "map.pgm",
        f64::from(grid.info.resolution),
        [
            origin.position.x,
            origin.position.y,
            tf::yaw(tf::rotation(&origin.orientation)),
        ],
    );
    let base = stage.0.join("map");
    info.write(&occupancy_raster(&grid)?, &base)?;
    let request = SerializePoseGraph_Request {
        filename: base.to_string_lossy().into_owned(),
    };
    let response = runtime.call(interrupts, waiting.timeout, &serialize, request)?;
    if response.result != 0 {
        return Err(Error::runtime(format!(
            "serialize_map failed: slam_toolbox.srv.SerializePoseGraph_Response(result={})",
            response.result
        )));
    }
    validate_bundle(&stage.0)?;
    interrupts.check()?;
    fs::rename(&stage.0, output).map_err(|e| Error::file(&e, output))?;
    say(format!(
        "SAVE OK: {}/map.{{pgm,yaml,posegraph,data}}",
        output.display()
    ));
    Ok(())
}

pub struct Target<'a> {
    pub manifest: &'a Value,
    pub gates: &'a Gates,
    pub no_referee: bool,
    pub team: Option<Team>,
}

/// Waits until AMCL holds the registered root. `starts` is asked only for a field map.
pub fn converge(
    target: &Target,
    waiting: Waiting,
    starts: impl FnOnce() -> Result<Starts>,
    interrupts: &mut Interrupts,
) -> Result {
    let Waiting {
        timeout, max_age, ..
    } = waiting;
    let gates = target.gates;
    let mut runtime = Runtime::new(waiting.sim_time, interrupts)?;
    let tf = TfListener::new(&runtime.node)?;
    let began = Instant::now();
    let clock = runtime.clock.clone();

    let expected = Rc::new(Cell::new(numbers::<3>(target.manifest, "initial_root")?));
    let state = Rc::new(RefCell::new(Convergence::default()));
    let (shared, aim, limits) = (Rc::clone(&state), Rc::clone(&expected), gates.clone());
    let ros = clock.clone();
    runtime.subscribe(
        "/amcl_pose".keep_last(10),
        move |message: PoseWithCovarianceStamped| {
            let mono = began.elapsed().as_secs_f64();
            shared
                .borrow_mut()
                .on_pose(&message, aim.get(), &limits, max_age, now(&ros), mono);
            Ok(())
        },
    )?;

    let reference: Rc<Cell<Option<Geometry>>> = Rc::default();
    let scans: Rc<RefCell<VecDeque<SeenScan>>> = Rc::default();
    let (fixed, shared) = (Rc::clone(&reference), Rc::clone(&scans));
    runtime.subscribe("/scan".sensor_data_qos(), move |scan: LaserScan| {
        let current = scan_geometry(&scan)?;
        if fixed.get().is_some_and(|g| !geometry_matches(&g, &current)) {
            return Err(Error::invalid(
                "VARIABLE LIDAR GEOMETRY: driver repair required; convergence rejected",
            ));
        }
        let mut scans = shared.borrow_mut();
        if scans.len() == 100 {
            scans.pop_front();
        }
        scans.push_back(SeenScan::from(&scan));
        Ok(())
    })?;

    let nudge = runtime
        .node
        .create_client::<Empty>("/request_nomotion_update")?;
    let geometry = preflight(&mut runtime, interrupts, waiting)?;
    let mut shown = key(target.manifest, "initial_root")?.clone();
    if target.manifest.get("frame_mode").and_then(Value::as_str) == Some("field") {
        let expect = Expect {
            room: false,
            no_referee: target.no_referee,
            team: target.team,
            session: false,
        };
        let live = observe_inputs(&mut runtime, interrupts, waiting, expect)?;
        let root = verify_start(&live.into(), &starts()?)?;
        expected.set(root);
        shown = root.to_vec().into();
    }
    reference.set(Some(geometry));

    let mut pending: Option<Promise<Empty_Response>> = None;
    let mut next_request = 0.0;
    let fresh = |stamp: i64| (0.0..=max_age).contains(&age(now(&clock), stamp));
    runtime
        .wait(interrupts, timeout, || {
            let mono = began.elapsed().as_secs_f64();
            let answered = pending
                .as_mut()
                .is_none_or(|promise| !matches!(promise.try_recv(), Ok(None)));
            if answered {
                pending = None;
            }
            if mono >= next_request && answered && nudge.service_is_ready()? {
                pending = Some(nudge.call(Empty_Request::default())?);
                next_request = mono + 1.0;
            }
            let mut state = state.borrow_mut();
            let scans = scans.borrow();
            let Some(latest) = scans.back().filter(|_| state.started()) else {
                return Ok(false);
            };
            if !fresh(latest.stamp) || latest.returns < 10 {
                state.reset();
                return Ok(false);
            }
            let matched = scans.iter().rev().any(|scan| {
                let at = At::Time(scan.stamp);
                fresh(scan.stamp)
                    && tf.lookup("map", "root", at).is_ok()
                    && tf.lookup("root", &scan.frame, at).is_ok()
            });
            Ok(matched && state.held(gates, max_age, mono))
        })
        .map_err(|e| e.reworded(|| state.borrow().timeout(&shown, expected.get(), gates)))?;
    say(
        "CONVERGED: fresh AMCL covariance/pose, scan and TF gates passed; \
         confirm scan-wall agreement in RViz before use. This is not ground-truth accuracy.",
    );
    Ok(())
}

struct SeenScan {
    stamp: i64,
    frame: String,
    /// Beams that hit something.
    returns: usize,
}

impl From<&LaserScan> for SeenScan {
    fn from(scan: &LaserScan) -> Self {
        let hit = |v: &&f32| v.is_finite() && scan.range_min < **v && **v < scan.range_max;
        Self {
            stamp: nanoseconds(&scan.header.stamp),
            frame: scan.header.frame_id.clone(),
            returns: scan.ranges.iter().filter(hit).count(),
        }
    }
}

/// slam_toolbox's service only toggles, so this reads, toggles at most once, and reads again.
/// It touches nothing unless the `live` session is the `recorded` one.
pub fn toggle_insertion(
    (live, recorded): (&str, &Value),
    paused: bool,
    mut state: impl FnMut() -> Result<bool>,
    toggle: impl FnOnce() -> Result<bool>,
) -> Result {
    same_session(live, recorded)?;
    if state()? == paused {
        return Ok(());
    }
    if !toggle()? {
        return Err(Error::runtime("slam_toolbox refused the pause toggle"));
    }
    if state()? != paused {
        return Err(Error::runtime(
            "scan insertion state did not change; check before driving",
        ));
    }
    Ok(())
}

pub fn same_session(live: &str, recorded: &Value) -> Result {
    if recorded.as_str() != Some(live) {
        return Err(Error::invalid(
            "live mapping session differs from this session directory",
        ));
    }
    Ok(())
}

pub fn set_insertion(
    session: &Path,
    paused: bool,
    waiting: Waiting,
    interrupts: &mut Interrupts,
) -> Result {
    let recorded = read_json(&session.join("session.json"))?;
    let recorded = key(&recorded, "session_id")?;
    let mut runtime = Runtime::new(waiting.sim_time, interrupts)?;
    let live: Rc<RefCell<Option<String>>> = Rc::default();
    let shared = Rc::clone(&live);
    runtime.subscribe(
        SESSION_TOPIC.keep_last(1).transient_local(),
        move |message: StringMsg| {
            *shared.borrow_mut() = Some(message.data);
            Ok(())
        },
    )?;
    runtime.wait(interrupts, waiting.timeout, || Ok(live.borrow().is_some()))?;
    let live = live.borrow().clone().unwrap_or_default();
    let getter = runtime
        .node
        .create_client::<GetParameters>("/slam_toolbox/get_parameters")?;
    let pause = runtime
        .node
        .create_client::<Pause>("/slam_toolbox/pause_new_measurements")?;
    let ros = RefCell::new((&mut runtime, interrupts));
    let state = || {
        let (runtime, interrupts) = &mut *ros.borrow_mut();
        let request = GetParameters_Request {
            names: vec!["paused_new_measurements".into()],
        };
        let values = runtime
            .call(interrupts, waiting.timeout, &getter, request)?
            .values;
        match &values[..] {
            // PARAMETER_BOOL
            [value] if value.type_ == 1 => Ok(value.bool_value),
            _ => Err(Error::runtime(
                "slam_toolbox paused_new_measurements is unavailable",
            )),
        }
    };
    let toggle = || {
        let (runtime, interrupts) = &mut *ros.borrow_mut();
        let request = Pause_Request::default();
        Ok(runtime
            .call(interrupts, waiting.timeout, &pause, request)?
            .status)
    };
    toggle_insertion((&live, recorded), paused, state, toggle)?;
    say(if paused {
        "SCAN INSERTION PAUSED: transfer with existing controls, stop on level ground and settle."
    } else {
        "SCAN INSERTION RESUMED: sweep the head parked; check scans stay on mapped walls."
    });
    Ok(())
}

const STACK_NODES: [&str; 9] = [
    "pose_translator",
    "slam_toolbox",
    "amcl",
    "map_server",
    "localization_container",
    "slam_container",
    "ekf_filter_node",
    "passthrough_odom_publisher",
    "mcb_relay",
];

/// Listens for 3 s for another stack's nodes.
pub fn ensure_stack_stopped(interrupts: &mut Interrupts) -> Result {
    let runtime = Runtime::new(false, interrupts)?;
    let start = Instant::now();
    while start.elapsed() < Duration::from_secs(3) {
        std::thread::sleep(Duration::from_millis(100));
        interrupts.check()?;
        let nodes = runtime.node.get_node_names()?;
        let found: BTreeSet<_> = nodes
            .iter()
            .map(|node| node.name.as_str())
            .filter(|name| STACK_NODES.contains(name))
            .collect();
        if !found.is_empty() {
            let found: Vec<_> = found.into_iter().collect();
            return Err(Error::invalid(format!(
                "existing robot stack: {}; stop the robot service/launch first \
                 (README field-day workflow)",
                found.join(", ")
            )));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn insertion_toggle_is_idempotent_and_verified() {
        for (initial, paused, after, error) in [
            (false, true, true, None),
            (true, true, true, None),
            (true, false, false, None),
            (false, true, false, Some("did not change")),
        ] {
            let (value, toggles) = (Cell::new(initial), Cell::new(0));
            let toggle = || {
                toggles.set(toggles.get() + 1);
                value.set(after);
                Ok(true)
            };
            let session = ("live", &"live".into());
            let result = toggle_insertion(session, paused, || Ok(value.get()), toggle);
            match error {
                Some(error) => assert!(result.unwrap_err().to_string().contains(error)),
                None => {
                    result.unwrap();
                    assert_eq!(value.get(), paused);
                }
            }
            assert_eq!(toggles.get(), i32::from(initial != paused));
        }
        let session = ("live", &"live".into());
        assert!(toggle_insertion(session, true, || Ok(false), || Ok(false)).is_err());
        let other = ("other", &"live".into());
        let untouched = || -> Result<bool> { panic!("touched another session") };
        let error = toggle_insertion(other, true, untouched, untouched).unwrap_err();
        assert!(error.to_string().contains("session differs"));
    }

    #[test]
    fn a_saved_map_is_flipped_and_thresholded() {
        let mut grid = OccupancyGrid::default();
        (grid.info.width, grid.info.height) = (4, 2);
        grid.data = vec![-1, 0, 20, 21, 64, 65, 100, 101];
        let raster = occupancy_raster(&grid).unwrap();
        assert_eq!(
            raster.pixels,
            [UNKNOWN, OCCUPIED, OCCUPIED, UNKNOWN, UNKNOWN, FREE, FREE, UNKNOWN]
        );
        grid.data.pop();
        assert!(occupancy_raster(&grid).is_err());
    }
}

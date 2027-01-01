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

//! Runs one command: what it reads and launches, and which step comes next.

use std::cell::Cell;
use std::env;
use std::path::{Path, PathBuf};
use std::rc::Rc;

use rclrs::{IntoPrimitiveOptions, Publisher};
use ros_env::std_msgs::msg::String as StringMsg;
use serde_json::Value;

use crate::operator::cli::{Args, Command, Gates, CONVERGENCE_MAX_AGE};
use crate::operator::error::{write_file, Error, Result};
use crate::operator::field::{key, numbers, verify_start, Pose};
use crate::operator::live::{self, Expect, Target, Waiting};
use crate::operator::python;
use crate::operator::ros::{end_wait, Runtime};
use crate::operator::say;
use crate::operator::session::{
    align, check, create_new_dir, is_room, prepare_room, resolve, Metadata, Survey,
};
use crate::operator::stack::{beside_launch, Interrupts, Stack};
use crate::operator::starts::{is_start_argument, name_of, Config, Starts};

/// Read-only, and open to the robot's network.
const FOXGLOVE: [&str; 11] = [
    "ros2",
    "run",
    "foxglove_bridge",
    "foxglove_bridge",
    "--ros-args",
    "-p",
    "port:=8765",
    "-p",
    "address:=0.0.0.0",
    "-p",
    "capabilities:=[connectionGraph, assets]",
];

/// THORNBOTS_FOXGLOVE; unset means on.
fn foxglove_enabled(value: Option<&str>) -> bool {
    let value = value.unwrap_or("true").trim().to_lowercase();
    ["1", "true", "yes", "on"].contains(&value.as_str())
}

const LAUNCH: [&str; 4] = ["ros2", "launch", "thornbots_pkg", "auto.launch.py"];

/// Launch arguments that the workflow sets.
const PROTECTED: [&str; 15] = [
    "localization_mode",
    "load_map",
    "autosave_map",
    "map_file",
    "initial_x",
    "initial_y",
    "use_rf2o",
    "amcl_initial_x",
    "amcl_initial_y",
    "amcl_initial_yaw",
    "seed_from_raw_odom",
    "seed_require_team",
    "seed_explicit_team",
    "operator_inputs_only",
    "map_save_dir",
];

fn command(parts: &[&str]) -> Vec<String> {
    parts.iter().map(|part| part.to_string()).collect()
}

/// A room has one start: wherever the robot booted.
fn room_launch_args(launch_args: &[String], x: &str, y: &str) -> Vec<String> {
    let mut args: Vec<String> = launch_args
        .iter()
        .filter(|arg| !is_start_argument(arg))
        .cloned()
        .collect();
    for team in ["red", "blue"] {
        args.push(format!("{team}_start_x:={x}"));
        args.push(format!("{team}_start_y:={y}"));
    }
    // The idle zone look is the enemy start, which is now the robot's own spot.
    if !args.iter().any(|arg| arg.starts_with("idle_direction:=")) {
        args.push("idle_direction:=hold".into());
    }
    args
}

/// The robot, as `mapping` and `localize` use it.
trait Robot {
    fn ensure_stack_stopped(&mut self) -> Result;
    fn field_start(&mut self, args: &Args, extra: &[String], starts: &Starts) -> Result<Pose>;
    fn run_stack(&mut self, run: &Run) -> Result;
}

struct Run<'a> {
    args: &'a Args,
    session: &'a Path,
    /// A room, by `--room` or by the deployment.
    room: bool,
    starts: Starts,
    launch: Vec<String>,
}

fn launch(args: &Args, session: &Path, config: &Config, robot: &mut dyn Robot) -> Result {
    let starts = config.starts(&args.launch_args, None)?;
    let mut extra = args.launch_args.clone();
    extra.extend(starts.launch_args());
    if args.rf2o && args.room {
        return Err(Error::invalid(
            "room mode always uses raw wheel passthrough; drop --rf2o",
        ));
    }
    if args.no_referee && (args.room || args.team.is_none()) {
        return Err(Error::invalid(
            "--no-referee requires --team red|blue in field mode",
        ));
    }
    if extra.iter().any(|arg| PROTECTED.contains(&name_of(arg))) {
        return Err(Error::invalid(
            "workflow-owned launch arguments cannot be overridden",
        ));
    }
    robot.ensure_stack_stopped()?;
    let mut launch = command(&LAUNCH);
    let room = if args.command == Command::Mapping {
        if !args.room {
            robot.field_start(args, &extra, &starts)?;
        }
        create_new_dir(session)?;
        launch.extend(command(&[
            "localization_mode:=mapping",
            "load_map:=false",
            "autosave_map:=true",
        ]));
        launch.push(format!(
            "map_save_dir:={}",
            session.join("backup").display()
        ));
        launch.push("seed_from_raw_odom:=true".into());
        launch.push(format!("use_rf2o:={}", args.rf2o));
        args.room
    } else {
        let directory = session.join("deployment");
        let manifest = check(&directory)?;
        let room = is_room(&manifest);
        if args.rf2o && room {
            return Err(Error::invalid(
                "room bundles always use raw wheel passthrough; drop --rf2o",
            ));
        }
        let root = if room {
            numbers::<3>(&manifest, "initial_root")?;
            let root = key(&manifest, "initial_root")?;
            let root = [0, 1, 2].map(|i| python::repr(&root[i]));
            extra = room_launch_args(&args.launch_args, &root[0], &root[1]);
            root
        } else {
            robot.field_start(args, &extra, &starts)?.map(python::float)
        };
        launch.extend(command(&["localization_mode:=amcl", "autosave_map:=false"]));
        let map = resolve(&directory)?.join("field");
        launch.push(format!("map_file:={}", map.display()));
        launch.push("seed_from_raw_odom:=true".into());
        launch.push(format!("use_rf2o:={}", args.rf2o));
        for (axis, value) in ["x", "y", "yaw"].iter().zip(root) {
            launch.push(format!("amcl_initial_{axis}:={value}"));
        }
        room
    };
    launch.push(format!("seed_require_team:={}", !(room || args.no_referee)));
    if let Some(team) = args.team.filter(|_| args.no_referee) {
        launch.push(format!("seed_explicit_team:={}", team.name()));
    }
    robot.ensure_stack_stopped()?;
    launch.extend(extra);
    robot.run_stack(&Run {
        args,
        session,
        room,
        starts,
        launch,
    })
}

/// Said once, if mapping stops before a save.
struct UnsavedWarning {
    session: Option<PathBuf>,
    said: Cell<bool>,
}

impl UnsavedWarning {
    fn new(run: &Run) -> Self {
        let mapping = run.args.command == Command::Mapping;
        Self {
            session: mapping.then(|| run.session.to_path_buf()),
            said: Cell::new(false),
        }
    }

    fn take(&self) -> Option<String> {
        let session = self.session.as_ref()?;
        if session.join("snapshot/map.posegraph").exists() || self.said.replace(true) {
            return None;
        }
        Some(format!(
            "WARNING: UNSAVED mapping stop. Backup: {}; explicit save has not passed.",
            session.join("backup").display()
        ))
    }

    fn say(&self) {
        if let Some(text) = self.take() {
            say(text);
        }
    }
}

/// `announce` publishes the mapping session's ID for as long as its result lives.
fn run_stack<T>(
    run: &Run,
    bridge: Option<&[String]>,
    interrupts: &mut Interrupts,
    announce: impl FnOnce(&str, &mut Interrupts) -> Result<T>,
    converge: impl FnOnce(&Gates, f64, &mut Interrupts) -> Result,
) -> Result {
    let Run { args, session, .. } = *run;
    let warning = Rc::new(UnsavedWarning::new(run));
    let shared = Rc::clone(&warning);
    let stack = Stack {
        launch: &run.launch,
        bridge,
        before_stop: Rc::new(move || shared.say()),
    };
    let mapping = args.command == Command::Mapping;
    let body = |interrupts: &mut Interrupts| {
        let mut announced = None;
        if mapping {
            let id = live::new_uuid()?;
            let metadata = Metadata {
                room: run.room,
                no_referee: args.no_referee,
                team: args.team,
                team_starts: Some(run.starts),
            };
            let text = python::json_line(&metadata.to_json(&id));
            announced = Some(announce(&id, interrupts)?);
            write_file(&session.join("session.json"), text)?;
        }
        let result = stack.run(interrupts, |interrupts, both_run| {
            if mapping {
                say(format!(
                    "NEXT (second terminal, before moving): ros2 run thornbots_pkg \
                     operator_workflow boot-pose {}",
                    session.display()
                ));
                return Ok(());
            }
            // Parked gates are the same whatever was asked for.
            converge(&Gates::default(), CONVERGENCE_MAX_AGE, interrupts)?;
            both_run()?;
            say("LOCALIZE PASS: parked gates passed; verify scan/wall overlap before use.");
            say(format!(
                "NEXT: keep this terminal running; stop with Ctrl-C when finished. Session: {}",
                session.display()
            ));
            Ok(())
        });
        drop(announced);
        result
    };
    let result = body(interrupts);
    warning.say();
    result
}

fn waiting(args: &Args) -> Waiting {
    Waiting {
        sim_time: args.sim_time,
        timeout: args.timeout,
        max_age: args.max_age,
    }
}

struct LiveRobot<'a> {
    interrupts: &'a mut Interrupts,
}

impl Robot for LiveRobot<'_> {
    fn ensure_stack_stopped(&mut self) -> Result {
        live::ensure_stack_stopped(self.interrupts)
    }

    /// Reads the raw inputs through a launch of its own.
    fn field_start(&mut self, args: &Args, extra: &[String], starts: &Starts) -> Result<Pose> {
        let launch = input_launch(extra, starts);
        beside_launch(self.interrupts, &launch, |interrupts| {
            let mut runtime = Runtime::new(args.sim_time, interrupts)?;
            let expect = Expect {
                room: false,
                no_referee: args.no_referee,
                team: args.team,
                session: false,
            };
            let live = live::observe_inputs(&mut runtime, interrupts, waiting(args), expect)?;
            verify_start(&live.into(), starts)
        })
    }

    fn run_stack(&mut self, run: &Run) -> Result {
        let args = run.args;
        let switch = env::var("THORNBOTS_FOXGLOVE").ok();
        let bridge = foxglove_enabled(switch.as_deref()).then(|| command(&FOXGLOVE));
        let announce = |id: &str, interrupts: &mut Interrupts| {
            let runtime = Runtime::new(args.sim_time, interrupts)?;
            let publisher: Publisher<StringMsg> = runtime
                .node
                .create_publisher(live::SESSION_TOPIC.keep_last(1).transient_local())?;
            publisher.publish(StringMsg { data: id.into() })?;
            Ok((publisher, runtime))
        };
        let converge = |gates: &Gates, max_age: f64, interrupts: &mut Interrupts| {
            let directory = run.session.join("deployment");
            let manifest = check(&directory)?;
            let target = Target {
                manifest: &manifest,
                gates,
                no_referee: args.no_referee,
                team: args.team,
            };
            let waiting = Waiting {
                max_age,
                ..waiting(args)
            };
            live::converge(&target, waiting, || Ok(run.starts), interrupts)
        };
        run_stack(run, bridge.as_deref(), self.interrupts, announce, converge)
    }
}

fn input_launch(extra: &[String], starts: &Starts) -> Vec<String> {
    let mut launch = command(&LAUNCH);
    launch.push("operator_inputs_only:=true".into());
    launch.extend_from_slice(extra);
    launch.extend(starts.launch_args());
    launch
}

fn next_step(command: Command, room: bool) -> Option<&'static str> {
    match command {
        Command::BootPose => Some("save"),
        Command::Save if room => Some("prepare-room"),
        Command::Save => Some("align --yaw RADIANS"),
        Command::Align | Command::PrepareRoom | Command::Check => Some("localize"),
        Command::Convergence => Some("check"),
        Command::Pause => Some("resume"),
        Command::Preflight | Command::Mapping | Command::Resume | Command::Localize => None,
    }
}

fn next_line(command: Command, room: bool, session: &Path) -> Option<String> {
    let step = next_step(command, room)?;
    let (step, options) = step.split_once(' ').unwrap_or((step, ""));
    let line = format!(
        "NEXT: ros2 run thornbots_pkg operator_workflow {step} {} {options}",
        session.display()
    );
    Some(line.trim_end().to_string())
}

pub fn run(args: &Args, config: &Config) -> Result {
    let session = resolve(Path::new(args.session.as_deref().unwrap_or(".")))?;
    let (snapshot, deployment) = (session.join("snapshot"), session.join("deployment"));
    let mut metadata = Metadata::default();
    if matches!(args.command, Command::BootPose | Command::Save) {
        metadata = Metadata::read(&session)?;
    }
    let waiting = waiting(args);
    let interrupts = || Interrupts::new(end_wait);
    match args.command {
        Command::BootPose => live::capture_boot(
            &session.join("boot.json"),
            waiting,
            &metadata,
            config,
            &mut interrupts()?,
        )?,
        Command::Preflight => {
            let mut interrupts = interrupts()?;
            let mut runtime = Runtime::new(args.sim_time, &mut interrupts)?;
            live::preflight(&mut runtime, &mut interrupts, waiting)?;
        }
        Command::Save => live::save(
            &snapshot,
            &session.join("boot.json"),
            waiting,
            &metadata,
            &mut interrupts()?,
        )?,
        Command::PrepareRoom => drop(prepare_room(&snapshot, &deployment)?),
        Command::Align => {
            let survey = Survey {
                team: args.team,
                x: args.x,
                y: args.y,
                yaw: args.yaw,
            };
            align(&snapshot, &deployment, &survey, &args.launch_args, config)?;
        }
        Command::Check => drop(check(&deployment)?),
        Command::Convergence => {
            let manifest: Value = check(&deployment)?;
            let target = Target {
                manifest: &manifest,
                gates: &args.gates,
                no_referee: false,
                team: None,
            };
            let starts = || config.starts(&args.launch_args, None);
            live::converge(&target, waiting, starts, &mut interrupts()?)?;
        }
        Command::Pause | Command::Resume => live::set_insertion(
            &session,
            args.command == Command::Pause,
            waiting,
            &mut interrupts()?,
        )?,
        Command::Mapping | Command::Localize => {
            let mut robot = LiveRobot {
                interrupts: &mut interrupts()?,
            };
            launch(args, &session, config, &mut robot)?;
        }
    }
    if let Some(line) = next_line(args.command, metadata.room, &session) {
        say(line);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;
    use std::fs;

    use super::*;
    use crate::operator::cli::parse;
    use crate::operator::session::{read_json, validate_bundle};
    use crate::operator::starts::Team;
    use crate::operator::testing::{config, make_bundle, TempDir, DEFAULT_STARTS};

    fn args(line: &[&str]) -> Args {
        parse(&command(line)).unwrap()
    }

    #[derive(Default)]
    struct Fake {
        launched: Vec<String>,
        starts: Option<Starts>,
        root: Pose,
    }

    impl Robot for Fake {
        fn ensure_stack_stopped(&mut self) -> Result {
            Ok(())
        }

        fn field_start(&mut self, _: &Args, _: &[String], _: &Starts) -> Result<Pose> {
            Ok(self.root)
        }

        fn run_stack(&mut self, run: &Run) -> Result {
            self.launched.clone_from(&run.launch);
            self.starts = Some(run.starts);
            Ok(())
        }
    }

    /// A session with a deployment, as `align` or `prepare-room` leaves it.
    fn deployed(root: &TempDir, room: bool) -> PathBuf {
        let source = make_bundle(&root.0);
        fs::rename(&source, root.0.join("snapshot")).unwrap();
        let (source, target) = (root.0.join("snapshot"), root.0.join("deployment"));
        if room {
            let mut boot = read_json(&source.join("boot.json")).unwrap();
            boot["root"] = serde_json::json!([0.5, 1.5, 0]);
            fs::write(source.join("boot.json"), boot.to_string()).unwrap();
            prepare_room(&source, &target).unwrap();
        } else {
            let survey = Survey {
                yaw: FRAC_PI_2,
                ..Survey::default()
            };
            align(&source, &target, &survey, &[], &config(None)).unwrap();
        }
        validate_bundle(&source).unwrap();
        root.0.clone()
    }

    fn launched(line: &[&str], session: &Path, config: &Config) -> Result<Vec<String>> {
        let mut robot = Fake {
            root: [-3.53, -0.426, 0.0],
            ..Fake::default()
        };
        launch(&args(line), session, config, &mut robot)?;
        Ok(robot.launched)
    }

    #[test]
    fn launch_cli_trailing_arguments_and_independent_seeds() {
        let hardware = "real_hardware:=false";
        for (line, expected) in [
            (
                &["mapping", "S", "--room", hardware][..],
                &["use_rf2o:=false"][..],
            ),
            (
                &["mapping", "S", "--raw-odom", hardware],
                &["use_rf2o:=false", "seed_from_raw_odom:=true"],
            ),
            (
                &["mapping", "S", hardware],
                &[
                    "use_rf2o:=false",
                    "seed_from_raw_odom:=true",
                    "autosave_map:=true",
                ],
            ),
            (
                &["mapping", "S", "--rf2o", hardware],
                &[
                    "use_rf2o:=true",
                    "seed_from_raw_odom:=true",
                    "autosave_map:=true",
                ],
            ),
            (
                &["localize", "S", hardware],
                &[
                    "use_rf2o:=false",
                    "seed_from_raw_odom:=true",
                    "amcl_initial_x:=-3.53",
                    "amcl_initial_yaw:=0.0",
                    "red_start_x:=-3.53",
                    "blue_start_x:=3.53",
                ],
            ),
            (
                &["localize", "S", "--rf2o", hardware],
                &["use_rf2o:=true", "amcl_initial_x:=-3.53"],
            ),
        ] {
            let root = TempDir::new("launch");
            let session = match line[0] {
                "mapping" => root.0.join("session"),
                _ => deployed(&root, false),
            };
            let launch = launched(line, &session, &config(None)).unwrap();
            assert_eq!(launch[..4], LAUNCH);
            for value in expected.iter().chain([&hardware]) {
                assert!(launch.iter().any(|arg| arg == value), "{value}: {launch:?}");
            }
        }
    }

    #[test]
    fn room_localize_starts_where_it_booted_and_rejects_rf2o() {
        let root = TempDir::new("room-launch");
        let session = deployed(&root, true);
        let line = ["localize", "S", "real_hardware:=false", "red_start_x:=4"];
        let launch = launched(&line, &session, &config(None)).unwrap();
        for value in [
            "use_rf2o:=false",
            "seed_require_team:=false",
            "amcl_initial_x:=0.5",
            "amcl_initial_yaw:=0",
            "red_start_x:=0.5",
            "red_start_y:=1.5",
            "blue_start_x:=0.5",
            "blue_start_y:=1.5",
            "idle_direction:=hold",
        ] {
            assert!(launch.iter().any(|arg| arg == value), "{value}: {launch:?}");
        }
        assert!(!launch.contains(&"red_start_x:=4".to_string()));
        for line in [
            &["mapping", "S", "--room", "use_rf2o:=true"][..],
            &["mapping", "S", "--room", "--rf2o"],
            &["localize", "S", "--rf2o"],
            &["mapping", "S", "--no-referee"],
        ] {
            let fresh = root.0.join("new");
            let session = if line[0] == "mapping" {
                &fresh
            } else {
                &session
            };
            assert!(launched(line, session, &config(None)).is_err(), "{line:?}");
            assert!(!fresh.exists());
        }
    }

    #[test]
    fn default_workflows_forward_and_retain_configured_starts() {
        let asymmetric = Starts::new([-4.2, 0.7], [2.8, -1.3]);
        let config = config(Some(&asymmetric.launch_args().join(" ")));
        let expected = Starts::new([-4.2, 1.1], [2.8, -1.3]);
        for name in ["mapping", "localize"] {
            let root = TempDir::new("configured");
            let session = match name {
                "mapping" => root.0.join("session"),
                _ => deployed(&root, false),
            };
            let mut robot = Fake {
                root: [-4.2, 1.1, 0.0],
                ..Fake::default()
            };
            let args = args(&[name, "S", "red_start_y:=1.1"]);
            launch(&args, &session, &config, &mut robot).unwrap();
            assert_eq!(robot.starts, Some(expected));
            for value in expected.launch_args() {
                assert!(robot.launched.contains(&value));
            }
            if name == "localize" {
                for value in ["amcl_initial_x:=-4.2", "amcl_initial_y:=1.1"] {
                    assert!(robot.launched.contains(&value.to_string()));
                }
            }
        }
    }

    #[test]
    fn field_start_uses_the_same_asymmetric_coordinates_as_the_launch() {
        let config = config(Some(
            "red_start_x:=-4.2 red_start_y:=0.7 blue_start_x:=2.8 blue_start_y:=-1.3",
        ));
        let extra = ["blue_start_y:=-2.1".to_string()];
        let starts = config.starts(&extra, None).unwrap();
        assert_eq!(starts, Starts::new([-4.2, 0.7], [2.8, -2.1]));
        let launch = input_launch(&extra, &starts);
        for value in starts.launch_args() {
            assert!(launch.contains(&value));
        }
        assert_eq!(launch[4], "operator_inputs_only:=true");
        for team in [Team::Red, Team::Blue] {
            let live = serde_json::json!({"team": team.name(), "raw_odom": [0, 0]});
            let [x, y] = starts.of(team);
            assert_eq!(verify_start(&live, &starts).unwrap(), [x, y, 0.0]);
        }
    }

    #[test]
    fn saved_session_next_step_matches_frame() {
        let line = |command, room| next_line(command, room, Path::new("/s")).unwrap();
        assert_eq!(
            line(Command::Save, true),
            "NEXT: ros2 run thornbots_pkg operator_workflow prepare-room /s"
        );
        assert_eq!(
            line(Command::Save, false),
            "NEXT: ros2 run thornbots_pkg operator_workflow align /s --yaw RADIANS"
        );
        assert!(next_line(Command::Localize, false, Path::new("/s")).is_none());
    }

    fn sh(script: &str) -> Vec<String> {
        command(&["sh", "-c", script])
    }

    #[test]
    fn localize_gate_defaults_match_standalone() {
        let standalone = args(&["convergence", "S"]);
        let args = args(&["localize", "S", "--max-age", "30"]);
        let run = Run {
            args: &args,
            session: Path::new("/nonexistent"),
            room: false,
            starts: DEFAULT_STARTS,
            launch: sh("exit 0"),
        };
        let mut captured = None;
        let result = run_stack(
            &run,
            None,
            &mut Interrupts::new(end_wait).unwrap(),
            |_, _| Ok(()),
            |gates, max_age, _| {
                captured = Some((gates.clone(), max_age));
                std::thread::sleep(std::time::Duration::from_millis(200));
                Ok(())
            },
        );
        assert!(result.unwrap_err().to_string().contains("stopped before"));
        assert_eq!(captured, Some((standalone.gates, standalone.max_age)));
    }

    #[test]
    fn unsaved_warning_on_launch_exit() {
        for code in [0, 1] {
            let root = TempDir::new("unsaved");
            let args = args(&["mapping", "S", "--room"]);
            let run = Run {
                args: &args,
                session: &root.0,
                room: true,
                starts: DEFAULT_STARTS,
                launch: sh(&format!("exit {code}")),
            };
            let mut announced = String::new();
            let result = run_stack(
                &run,
                None,
                &mut Interrupts::new(end_wait).unwrap(),
                |id, _| {
                    announced = id.into();
                    Ok(())
                },
                |_, _, _| unreachable!(),
            );
            match code {
                0 => result.unwrap(),
                _ => assert_eq!(result.unwrap_err().to_string(), "robot launch exited 1"),
            }
            let metadata = read_json(&root.0.join("session.json")).unwrap();
            assert_eq!(metadata["session_id"], announced.as_str());
            assert_eq!(metadata["frame_mode"], "room");
            assert!(metadata["team"].is_null());

            let warning = UnsavedWarning::new(&run);
            let text = warning.take().unwrap();
            assert!(text.starts_with("WARNING: UNSAVED"));
            assert!(text.contains(&root.0.join("backup").display().to_string()));
            assert!(warning.take().is_none());
            fs::create_dir(root.0.join("snapshot")).unwrap();
            fs::write(root.0.join("snapshot/map.posegraph"), "x").unwrap();
            assert!(UnsavedWarning::new(&run).take().is_none());
        }
    }

    #[test]
    fn foxglove_command_is_read_only() {
        assert_eq!(
            FOXGLOVE[..4],
            ["ros2", "run", "foxglove_bridge", "foxglove_bridge"]
        );
        let parameters: Vec<_> = FOXGLOVE
            .windows(2)
            .filter(|pair| pair[0] == "-p")
            .map(|pair| pair[1])
            .collect();
        assert_eq!(
            parameters,
            [
                "port:=8765",
                "address:=0.0.0.0",
                "capabilities:=[connectionGraph, assets]"
            ]
        );
    }

    #[test]
    fn foxglove_switch() {
        for (value, expected) in [
            (None, true),
            (Some("true"), true),
            (Some("1"), true),
            (Some("false"), false),
            (Some("0"), false),
            (Some(""), false),
        ] {
            assert_eq!(foxglove_enabled(value), expected, "{value:?}");
        }
    }
}

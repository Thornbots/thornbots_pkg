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

//! A session directory: boot.json, the saved snapshot/, and the registered deployment/.

use std::fs;
use std::path::{Component, Path, PathBuf};

use serde_json::{json, Map, Value};

use crate::operator::error::{read_text, write_file, Error, Result};
use crate::operator::field::{distance, BOOT_CHASSIS_YAW};
use crate::operator::field::{key, number, numbers, pose_json, registration, validate_field, Pose};
use crate::operator::map::{read_map, rotate_grid};
use crate::operator::python;
use crate::operator::say;
use crate::operator::starts::{Config, Starts, Team};

pub fn read_json(path: &Path) -> Result<Value> {
    serde_json::from_str(&read_text(path)?).map_err(|e| Error::invalid(e.to_string()))
}

/// Absolute and without symlinks; what does not exist yet is kept as given.
pub fn resolve(path: &Path) -> Result<PathBuf> {
    let absolute = std::path::absolute(path).map_err(|e| Error::file(&e, path))?;
    let mut resolved = PathBuf::new();
    for component in absolute.components() {
        if component == Component::ParentDir {
            resolved.pop();
            continue;
        }
        resolved.push(component);
        if let Ok(real) = resolved.canonicalize() {
            resolved = real;
        }
    }
    Ok(resolved)
}

/// `path` as seen from `base`; both resolved.
fn relative(path: &Path, base: &Path) -> PathBuf {
    let shared = path
        .components()
        .zip(base.components())
        .take_while(|(a, b)| a == b)
        .count();
    let up = base.components().skip(shared).map(|_| Component::ParentDir);
    up.chain(path.components().skip(shared)).collect()
}

/// Like `mkdir -p`, but the directory itself must be new.
pub fn create_new_dir(path: &Path) -> Result {
    if let Some(parent) = path.parent() {
        create_dirs(parent)?;
    }
    fs::create_dir(path).map_err(|e| Error::file(&e, path))
}

pub fn create_dirs(path: &Path) -> Result {
    fs::create_dir_all(path).map_err(|e| Error::file(&e, path))
}

pub fn is_room(value: &Value) -> bool {
    value.get("frame_mode").and_then(Value::as_str) == Some("room")
}

pub fn validate_bundle(directory: &Path) -> Result {
    for suffix in ["pgm", "yaml", "posegraph", "data"] {
        let path = directory.join("map").with_extension(suffix);
        if !fs::metadata(&path).is_ok_and(|info| info.is_file() && info.len() > 0) {
            return Err(Error::invalid(format!(
                "missing or empty {}",
                path.display()
            )));
        }
    }
    read_map(&directory.join("map"))?;
    let boot = read_json(&directory.join("boot.json"))?;
    key(&boot, "root")?;
    let chassis_yaw = key(&boot, "chassis_yaw")?;
    if numbers::<3>(&boot, "root").is_err() || number(chassis_yaw, "chassis_yaw").is_err() {
        return Err(Error::invalid("invalid captured boot pose"));
    }
    let named = boot
        .get("session_id")
        .and_then(Value::as_str)
        .is_some_and(|id| !id.is_empty());
    if !named || (!is_room(&boot) && Team::from_json(boot.get("team")).is_none()) {
        return Err(Error::invalid(
            "boot capture lacks session ID or referee team; recapture",
        ));
    }
    Ok(())
}

#[derive(Clone, Debug, Default)]
pub struct Survey {
    pub team: Option<Team>,
    pub x: Option<f64>,
    pub y: Option<f64>,
    /// The chassis heading at boot.
    pub yaw: f64,
}

/// Registers the snapshot to the field. Prints and returns the manifest.
pub fn align(
    source: &Path,
    target: &Path,
    survey: &Survey,
    launch_args: &[String],
    config: &Config,
) -> Result<Value> {
    let (source, target) = (resolve(source)?, resolve(target)?);
    validate_bundle(&source)?;
    let boot = read_json(&source.join("boot.json"))?;
    let team = match survey.team {
        Some(team) => team,
        None => Team::from_json(Some(key(&boot, "team")?))
            .ok_or_else(|| Error::invalid("team must be red or blue"))?,
    };
    let captured = boot.get("team_starts").filter(|starts| !starts.is_null());
    let captured = captured.map(Starts::from_json).transpose()?;
    let starts = config.starts(launch_args, captured)?;
    let [start_x, start_y] = starts.of(team);
    let (x, y) = (survey.x.unwrap_or(start_x), survey.y.unwrap_or(start_y));
    validate_field(&boot, team, [x, y, survey.yaw], &starts)?;
    let (correction, root) =
        registration(numbers(&boot, "root")?, x, y, survey.yaw, BOOT_CHASSIS_YAW);
    let manifest = json!({
        "version": 1,
        "session_id": key(&boot, "session_id")?,
        "frame_mode": "field",
        "team": team.name(),
        "team_starts": starts.to_json(),
        "source": relative(&source, &target).to_string_lossy(),
        "boot_root": key(&boot, "root")?,
        "measured_chassis_yaw": survey.yaw,
        "boot_chassis_yaw": BOOT_CHASSIS_YAW,
        "field_from_boot": pose_json(correction),
        "initial_root": pose_json(root),
    });
    deploy(&source, &target, correction, &manifest)
}

/// Deploys the snapshot in its own coordinates.
pub fn prepare_room(source: &Path, target: &Path) -> Result<Value> {
    let (source, target) = (resolve(source)?, resolve(target)?);
    validate_bundle(&source)?;
    let boot = read_json(&source.join("boot.json"))?;
    let manifest = json!({
        "version": 1,
        "frame_mode": "room",
        "source": relative(&source, &target).to_string_lossy(),
        "field_from_boot": pose_json([0.0; 3]),
        "initial_root": key(&boot, "root")?,
    });
    deploy(&source, &target, [0.0; 3], &manifest)
}

fn deploy(source: &Path, target: &Path, correction: Pose, manifest: &Value) -> Result<Value> {
    let (info, pixels) = read_map(&source.join("map"))?;
    let (info, pixels) = rotate_grid(&info, &pixels, correction)?;
    create_new_dir(target)?;
    info.write(&pixels, &target.join("field"))?;
    let text = python::json_pretty(manifest) + "\n";
    write_file(&target.join("registration.json"), text)?;
    check(target)
}

/// numpy's `allclose` with its default tolerances.
fn all_close(a: Pose, b: Pose) -> bool {
    a.iter()
        .zip(b)
        .all(|(a, b)| (a - b).abs() <= 1e-8 + 1e-5 * b.abs())
}

fn check_registration(manifest: &Value, boot: &Value, config: &Config) -> Result {
    let team = Team::from_json(Some(key(manifest, "team")?))
        .ok_or_else(|| Error::invalid("team disagrees with captured referee team"))?;
    let expected: Pose = numbers(manifest, "initial_root")?;
    let yaw = number(
        key(manifest, "measured_chassis_yaw")?,
        "measured_chassis_yaw",
    )?;
    let starts = match manifest.get("team_starts").filter(|v| !v.is_null()) {
        Some(starts) => Starts::from_json(starts)?,
        None => config.starts(&[], None)?,
    };
    let [x, y, _] = expected;
    validate_field(boot, team, [x, y, yaw], &starts)?;
    if manifest.get("session_id") != boot.get("session_id") {
        return Err(Error::invalid(
            "registration session differs from boot capture",
        ));
    }
    let (correction, root) = registration(numbers(boot, "root")?, x, y, yaw, BOOT_CHASSIS_YAW);
    if !all_close(root, expected) || !all_close(correction, numbers(manifest, "field_from_boot")?) {
        return Err(Error::invalid(
            "registration pose/transform disagrees with boot evidence",
        ));
    }
    Ok(())
}

pub fn check(directory: &Path) -> Result<Value> {
    check_with(directory, &Config::from_environment())
}

/// Checks a deployment against its evidence. Prints and returns the manifest.
pub fn check_with(directory: &Path, config: &Config) -> Result<Value> {
    let manifest = read_json(&directory.join("registration.json"))?;
    let source = key(&manifest, "source")?.as_str();
    let source = directory.join(source.ok_or_else(|| Error::invalid("source must be a path"))?);
    validate_bundle(&source)?;
    let boot = read_json(&source.join("boot.json"))?;
    let mode = manifest.get("frame_mode").and_then(Value::as_str);
    if mode == Some("field") {
        check_registration(&manifest, &boot, config)?;
    }
    let (info, pixels) = read_map(&directory.join("field"))?;
    if info.origin[2] != 0.0 {
        return Err(Error::invalid("AMCL field map must have zero origin yaw"));
    }
    let [x, y, yaw]: Pose = numbers(&manifest, "initial_root")?;
    let column = ((x - info.origin[0]) / info.resolution).floor();
    let row = pixels.height as f64 - 1.0 - ((y - info.origin[1]) / info.resolution).floor();
    let inside = |at: f64, size: usize| (0.0..size as f64).contains(&at);
    if !inside(row, pixels.height) || !inside(column, pixels.width) {
        return Err(Error::invalid("measured root lies outside map"));
    }
    let occupancy = f64::from(255 - pixels.at(row as usize, column as usize)) / 255.0;
    if occupancy >= info.free_thresh {
        return Err(Error::invalid(
            "measured root is occupied or unknown; inspect registration in RViz",
        ));
    }
    say(python::json_pretty(&manifest));
    say(format!(
        "CHECK OK ({}): root ({x:.3}, {y:.3}, {yaw:.3}); inspect /map and /scan in RViz",
        mode.unwrap_or("field")
    ));
    Ok(manifest)
}

/// What `mapping` records for the later steps.
#[derive(Clone, Debug, Default)]
pub struct Metadata {
    pub room: bool,
    pub no_referee: bool,
    pub team: Option<Team>,
    pub team_starts: Option<Starts>,
}

impl Metadata {
    pub fn read(session: &Path) -> Result<Self> {
        let value = read_json(&session.join("session.json"))?;
        let starts = value
            .get("team_starts")
            .filter(|v| !v.is_null() && v.as_object().is_none_or(|starts| !starts.is_empty()));
        Ok(Self {
            room: is_room(&value),
            no_referee: value.get("no_referee") == Some(&Value::Bool(true)),
            team: Team::from_json(value.get("team")),
            team_starts: starts.map(Starts::from_json).transpose()?,
        })
    }

    pub fn to_json(&self, session_id: &str) -> Value {
        json!({
            "session_id": session_id,
            "frame_mode": if self.room { "room" } else { "field" },
            "team": if self.room { None } else { self.team.map(Team::name) },
            "no_referee": self.no_referee,
            "team_starts": self.team_starts.map(Starts::to_json),
        })
    }
}

/// A boot capture: the last parked sample, the scan geometry and what the inputs said.
pub fn boot_json(sample: Value, geometry: &[f64], live: Map<String, Value>) -> Value {
    let mut boot = sample;
    boot["geometry"] = geometry.to_vec().into();
    if let Some(boot) = boot.as_object_mut() {
        boot.extend(live);
    }
    boot
}

pub fn near_zero(raw_odom: &Value) -> bool {
    let point: Option<Vec<f64>> = raw_odom
        .as_array()
        .and_then(|list| list.iter().map(Value::as_f64).collect());
    point.is_some_and(|p| p.len() == 2 && distance(&p, &[0.0; 2]) <= 0.3)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use super::*;
    use crate::operator::field::transform;
    use crate::operator::testing::{assert_near, config, make_bundle, TempDir};

    fn edit_boot(source: &Path, edit: impl FnOnce(&mut Value)) -> Value {
        let path = source.join("boot.json");
        let mut boot = read_json(&path).unwrap();
        edit(&mut boot);
        fs::write(path, boot.to_string()).unwrap();
        boot
    }

    fn survey(x: Option<f64>, y: Option<f64>, team: Option<Team>) -> Survey {
        Survey {
            team,
            x,
            y,
            yaw: FRAC_PI_2,
        }
    }

    fn text(error: Error) -> String {
        error.to_string()
    }

    const ASYMMETRIC: ([f64; 2], [f64; 2]) = ([-4.2, 0.7], [2.8, -1.3]);

    fn asymmetric() -> Starts {
        Starts::new(ASYMMETRIC.0, ASYMMETRIC.1)
    }

    #[test]
    fn room_bundle_without_referee() {
        let root = TempDir::new("room-bundle");
        let source = make_bundle(&root.0);
        edit_boot(&source, |boot| {
            boot["frame_mode"] = "room".into();
            boot["team"] = Value::Null;
        });
        prepare_room(&source, &root.0.join("room")).unwrap();
        assert!(is_room(&check(&root.0.join("room")).unwrap()));
        edit_boot(&source, |boot| boot["frame_mode"] = "field".into());
        assert!(text(validate_bundle(&source).unwrap_err()).contains("referee team"));
    }

    #[test]
    fn alignment_keeps_graph_boot_frame_and_seeds_root() {
        for (team, sign) in [(Team::Red, -1.0), (Team::Blue, 1.0)] {
            let root = TempDir::new("align");
            let source = make_bundle(&root.0);
            edit_boot(&source, |boot| boot["team"] = team.name().into());
            let output = root.0.join("field");
            let survey = survey(Some(sign * 3.4), Some(-0.3), Some(team));
            let run = || align(&source, &output, &survey, &[], &config(None));
            run().unwrap();
            let manifest = check(&output).unwrap();
            assert_near(
                &numbers::<3>(&manifest, "initial_root").unwrap(),
                &[sign * 3.4, -0.3, 0.0],
            );
            assert_eq!(
                fs::read(source.join("map.posegraph")).unwrap(),
                b"graph-data"
            );
            assert!(!output.join("field.posegraph").exists());
            assert_eq!(read_map(&output.join("field")).unwrap().0.origin[2], 0.0);
            assert!(text(run().unwrap_err()).starts_with("[Errno 17] File exists: '"));
        }
    }

    #[test]
    fn alignment_trusts_boot_contract_for_blue_zero_telemetry() {
        let root = TempDir::new("align-blue");
        let source = make_bundle(&root.0);
        edit_boot(&source, |boot| {
            boot["team"] = "blue".into();
            boot["chassis_yaw"] = 0.into();
        });
        let original = fs::read(source.join("boot.json")).unwrap();
        let output = root.0.join("field");
        align(
            &source,
            &output,
            &survey(None, None, None),
            &[],
            &config(None),
        )
        .unwrap();
        assert_eq!(fs::read(source.join("boot.json")).unwrap(), original);
        let manifest = read_json(&output.join("registration.json")).unwrap();
        assert_near(
            &[manifest["boot_chassis_yaw"].as_f64().unwrap()],
            &[FRAC_PI_2],
        );
    }

    #[test]
    fn missing_graph_and_boot_are_not_success() {
        let root = TempDir::new("missing");
        let source = make_bundle(&root.0);
        fs::write(source.join("map.data"), "").unwrap();
        assert!(text(validate_bundle(&source).unwrap_err()).contains("empty"));
        fs::write(source.join("map.data"), "data").unwrap();
        fs::remove_file(source.join("boot.json")).unwrap();
        let error = text(validate_bundle(&source).unwrap_err());
        assert!(error.starts_with("[Errno 2] No such file or directory: '"));
    }

    #[test]
    fn session_can_be_moved_as_one_directory() {
        let root = TempDir::new("moved");
        let session = root.0.join("original");
        fs::create_dir(&session).unwrap();
        let source = make_bundle(&session);
        let survey = survey(Some(-3.53), Some(-0.426), None);
        align(
            &source,
            &session.join("deployment"),
            &survey,
            &[],
            &config(None),
        )
        .unwrap();
        fs::rename(&session, root.0.join("moved")).unwrap();
        assert_eq!(
            check(&root.0.join("moved/deployment")).unwrap()["team"],
            "red"
        );
    }

    #[test]
    fn room_has_no_field_inputs_and_keeps_boot_coordinates() {
        let root = TempDir::new("room-coordinates");
        let source = make_bundle(&root.0);
        let target = root.0.join("room");
        prepare_room(&source, &target).unwrap();
        let manifest = check(&target).unwrap();
        assert!(is_room(&manifest));
        assert_eq!(python::repr(&manifest["initial_root"]), "[2, 2, 0]");
        assert_eq!(
            python::repr(&manifest["field_from_boot"]),
            "[0.0, 0.0, 0.0]"
        );
        assert!(manifest.get("team").is_none());
        let original = read_map(&source.join("map")).unwrap().1;
        assert_eq!(read_map(&target.join("field")).unwrap().1, original);
    }

    #[test]
    fn alignment_defaults_and_typo_rejection() {
        let root = TempDir::new("defaults");
        let source = make_bundle(&root.0);
        let run = |name: &str, survey: Survey| {
            align(&source, &root.0.join(name), &survey, &[], &config(None))
        };
        let manifest = run("default", survey(None, None, None)).unwrap();
        assert_eq!(
            numbers::<3>(&manifest, "initial_root").unwrap(),
            [-3.53, -0.426, 0.0]
        );
        let typo = run("typo", survey(Some(-3.17), Some(-0.426), None));
        assert!(text(typo.unwrap_err()).contains("0.3 m"));
    }

    #[test]
    fn asymmetric_registration_survives_config_change() {
        for team in [Team::Red, Team::Blue] {
            let root = TempDir::new("asymmetric");
            let source = make_bundle(&root.0);
            let boot = edit_boot(&source, |boot| {
                boot["team"] = team.name().into();
                boot["team_starts"] = asymmetric().to_json();
            });
            let output = root.0.join("registered");
            align(
                &source,
                &output,
                &survey(None, None, None),
                &[],
                &config(None),
            )
            .unwrap();
            let changed = config(Some("red_start_x:=-8 blue_start_y:=6"));
            let manifest = check_with(&output, &changed).unwrap();
            let [x, y] = asymmetric().of(team);
            assert_eq!(
                numbers::<3>(&manifest, "initial_root").unwrap(),
                [x, y, 0.0]
            );
            assert_eq!(manifest["team_starts"], asymmetric().to_json());
            let correction = numbers(&manifest, "field_from_boot").unwrap();
            assert_near(&transform([2.0, 2.0], correction), &[x, y]);
            let off = validate_field(&boot, team, [x, y + 0.31, FRAC_PI_2], &asymmetric());
            assert!(text(off.unwrap_err()).contains("0.3 m"));
        }
    }

    #[test]
    fn alignment_explicit_launch_args_override_captured_starts() {
        let root = TempDir::new("override");
        let source = make_bundle(&root.0);
        edit_boot(&source, |boot| boot["team_starts"] = asymmetric().to_json());
        let output = root.0.join("registered");
        let extra = ["red_start_y:=1.5".to_string()];
        align(
            &source,
            &output,
            &survey(None, None, None),
            &extra,
            &config(None),
        )
        .unwrap();
        let manifest = check(&output).unwrap();
        assert_eq!(
            numbers::<3>(&manifest, "initial_root").unwrap(),
            [-4.2, 1.5, 0.0]
        );
        let expected = Starts::new([-4.2, 1.5], ASYMMETRIC.1);
        assert_eq!(manifest["team_starts"], expected.to_json());
    }

    #[test]
    fn a_wrong_deployment_is_refused() {
        let root = TempDir::new("tampered");
        let source = make_bundle(&root.0);
        let output = root.0.join("registered");
        let good = align(
            &source,
            &output,
            &survey(None, None, None),
            &[],
            &config(None),
        )
        .unwrap();
        for (name, value, reason) in [
            ("session_id", json!("other"), "session differs"),
            ("field_from_boot", json!([0, 0, 0]), "disagrees with boot"),
            ("team", json!("blue"), "referee team"),
        ] {
            let mut bad = good.clone();
            bad[name] = value;
            fs::write(output.join("registration.json"), bad.to_string()).unwrap();
            assert!(text(check(&output).unwrap_err()).contains(reason), "{name}");
        }
        fs::write(output.join("registration.json"), good.to_string()).unwrap();
        let (info, mut pixels) = read_map(&output.join("field")).unwrap();
        pixels.pixels.fill(crate::operator::map::UNKNOWN);
        info.write(&pixels, &output.join("field")).unwrap();
        assert!(text(check(&output).unwrap_err()).contains("occupied or unknown"));
    }

    #[test]
    fn paths_resolve_through_symlinks_and_missing_parts() {
        let root = TempDir::new("paths");
        let base = root.0.canonicalize().unwrap();
        fs::create_dir(base.join("real")).unwrap();
        std::os::unix::fs::symlink("real", base.join("link")).unwrap();
        let resolved = resolve(&base.join("link/new/../other")).unwrap();
        assert_eq!(resolved, base.join("real/other"));
        let from = relative(Path::new("/a/s/snapshot"), Path::new("/a/s/deployment"));
        assert_eq!(from, Path::new("../snapshot"));
    }
}

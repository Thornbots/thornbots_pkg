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

//! Poses, and how a mapped boot pose is registered to the field. Angles are radians, lengths metres.

use std::f64::consts::{FRAC_PI_2, PI};

use serde_json::{json, Value};

use crate::operator::error::{Error, Result};
use crate::operator::python;
use crate::operator::starts::{Starts, Team};

/// x, y, yaw
pub type Pose = [f64; 3];

/// POSE carries no chassis yaw, so boot.json's chassis_yaw is a 0 placeholder: registration trusts
/// this for both teams.
pub const BOOT_CHASSIS_YAW: f64 = FRAC_PI_2;

pub fn angle(value: f64) -> f64 {
    value.sin().atan2(value.cos())
}

pub fn distance(a: &[f64], b: &[f64]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

pub fn transform(point: [f64; 2], pose: Pose) -> [f64; 2] {
    let (s, c) = (pose[2].sin(), pose[2].cos());
    [
        pose[0] + c * point[0] - s * point[1],
        pose[1] + s * point[0] + c * point[1],
    ]
}

/// The map's correction, and the robot's root on the field.
pub fn registration(boot: Pose, x: f64, y: f64, yaw: f64, boot_chassis_yaw: f64) -> (Pose, Pose) {
    let field_yaw = angle(yaw - boot_chassis_yaw);
    let rotation = angle(field_yaw - boot[2]);
    let offset = transform([boot[0], boot[1]], [0.0, 0.0, rotation]);
    ([x - offset[0], y - offset[1], rotation], [x, y, field_yaw])
}

/// boot.json and registration.json as they are on disk: a missing key is an error, not a default.
pub fn key<'a>(value: &'a Value, name: &str) -> Result<&'a Value> {
    value.get(name).ok_or_else(|| Error::missing_key(name))
}

pub fn number(value: &Value, what: &str) -> Result<f64> {
    value
        .as_f64()
        .ok_or_else(|| Error::invalid(format!("{what} must be a number")))
}

pub fn numbers<const N: usize>(value: &Value, name: &str) -> Result<[f64; N]> {
    let list = key(value, name)?
        .as_array()
        .ok_or_else(|| Error::invalid(format!("{name} must be a list")))?;
    let list: Vec<f64> = list
        .iter()
        .map(|v| number(v, name))
        .collect::<Result<_>>()?;
    <[f64; N]>::try_from(list).map_err(|_| Error::invalid(format!("{name} must have {N} numbers")))
}

pub fn validate_field(boot: &Value, team: Team, [x, y, yaw]: Pose, starts: &Starts) -> Result {
    let captured = key(boot, "team")?;
    if Team::from_json(Some(captured)) != Some(team) {
        return Err(Error::invalid("team disagrees with captured referee team"));
    }
    // Float32 telemetry can place a valid +/-pi heading just beyond double pi.
    if ![x, y, yaw].iter().all(|v| v.is_finite()) || yaw.abs() > PI + 1e-6 {
        return Err(Error::invalid(
            "yaw must be radians in [-pi, pi], never degrees",
        ));
    }
    key(boot, "raw_odom")?;
    let raw =
        numbers::<2>(boot, "raw_odom").map_err(|_| Error::invalid("invalid captured raw /odom"))?;
    if distance(&raw, &[0.0; 2]) > 0.3 {
        return Err(Error::invalid(
            "boot raw /odom must be within 0.3 m of zero",
        ));
    }
    if distance(&[x, y], &starts.of(team)) > 0.3 {
        return Err(Error::invalid(
            "surveyed start differs from team start by more than 0.3 m",
        ));
    }
    if angle(yaw - BOOT_CHASSIS_YAW).abs() > 0.25 {
        return Err(Error::invalid(
            "both teams must boot facing +y: chassis heading pi/2",
        ));
    }
    Ok(())
}

pub fn verify_return(boot: &Value, current: Pose, session_id: &Value) -> Result {
    if boot.get("session_id").unwrap_or(&Value::Null) != session_id {
        return Err(Error::invalid(
            "wrong-session boot pose; recapture before mapping",
        ));
    }
    let root: Pose = numbers(boot, "root")?;
    if !root.iter().chain(&current).all(|v| v.is_finite()) {
        return Err(Error::invalid("nonfinite boot/current root pose"));
    }
    if distance(&root, &current) > 0.15 || angle(root[2] - current[2]).abs() > 0.15 {
        return Err(Error::invalid(format!(
            "return to boot before save: observed={}, expected={}",
            python::repr_floats(&current),
            python::repr(key(boot, "root")?)
        )));
    }
    Ok(())
}

/// The root that AMCL starts from, if the live robot is at its team's start.
pub fn verify_start(live: &Value, starts: &Starts) -> Result<Pose> {
    let team = Team::from_json(Some(key(live, "team")?))
        .ok_or_else(|| Error::invalid("team must be red or blue"))?;
    let [x, y] = starts.of(team);
    if distance(&numbers::<2>(live, "raw_odom")?, &[0.0; 2]) > 0.3 {
        return Err(Error::invalid(format!(
            "seed/team mismatch: observed={}, expected raw_odom=[0, 0]; return to team start",
            python::repr(live)
        )));
    }
    Ok([x, y, 0.0])
}

pub fn pose_json(pose: Pose) -> Value {
    json!(pose)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::operator::testing::{assert_near, DEFAULT_STARTS};

    const TEAMS: [(Team, f64); 2] = [(Team::Red, -1.0), (Team::Blue, 1.0)];

    fn boot(team: Team, chassis_yaw: f64) -> Value {
        json!({"team": team.name(), "raw_odom": [0, 0], "chassis_yaw": chassis_yaw})
    }

    fn valid(boot: &Value, team: Team, pose: Pose) -> Result {
        validate_field(boot, team, pose, &DEFAULT_STARTS)
    }

    #[test]
    fn registration_maps_actual_boot_root() {
        for (boot, measured, heading, reported) in [
            ([-4.067, 0.002, 0.0], [-4.3, 0.2], 0.0, 0.0),
            ([2.0, -1.0, 0.3], [4.0, 2.0], 1.2, -0.4),
            ([0.0, 0.0, 0.0], [0.0, 0.0], -PI, PI),
        ] {
            let (correction, root) =
                registration(boot, measured[0], measured[1], heading, reported);
            assert_near(&transform([boot[0], boot[1]], correction), &measured);
            assert_near(&[angle(boot[2] + correction[2])], &[root[2]]);
            assert_near(&[root[2]], &[angle(heading - reported)]);
        }
    }

    #[test]
    fn field_rejects_team_sign_heading_and_degrees() {
        for (team, x, yaw, reported) in [
            (Team::Blue, -3.53, 0.0, 0.0),
            (Team::Red, 3.53, 0.0, 0.0),
            (Team::Red, 0.0, 0.0, 0.0),
            (Team::Red, -3.53, PI, 0.0),
            (Team::Red, -3.53, 180.0, 0.0),
            (Team::Red, -3.53, 0.0, PI),
        ] {
            assert!(valid(&boot(Team::Red, reported), team, [x, -0.426, yaw]).is_err());
        }
        let green = json!({"team": "green", "raw_odom": [0, 0]});
        assert!(valid(&green, Team::Red, [-3.53, -0.426, FRAC_PI_2]).is_err());
    }

    #[test]
    fn registration_known_wall_in_field_coordinates() {
        for (team, sign) in TEAMS {
            let at = [sign * 3.4, -0.226, FRAC_PI_2];
            valid(&boot(team, FRAC_PI_2), team, at).unwrap();
            let from = [sign * 3.53, -0.426, 0.0];
            let (correction, _) = registration(from, at[0], at[1], FRAC_PI_2, FRAC_PI_2);
            assert_near(
                &transform([sign * 3.53 + 1.0, -0.426 + 2.0], correction),
                &[sign * 3.4 + 1.0, -0.226 + 2.0],
            );
        }
    }

    #[test]
    fn stale_boot_or_not_returned_refused() {
        let boot = json!({"root": [-3.53, -0.426, 0], "session_id": "current"});
        let home = [-3.53, -0.426, 0.0];
        verify_return(&boot, home, &"current".into()).unwrap();
        let error = |pose, id: &str| {
            verify_return(&boot, pose, &id.into())
                .unwrap_err()
                .to_string()
        };
        assert!(error(home, "old").contains("wrong-session"));
        assert_eq!(
            error([-3.0, 0.0, 0.0], "current"),
            "return to boot before save: observed=[-3.0, 0.0, 0.0], expected=[-3.53, -0.426, 0]"
        );
    }

    #[test]
    fn seed_mismatch_refused() {
        let at = |team: &str, x: f64| json!({"team": team, "raw_odom": [x, 0.0]});
        verify_start(&at("red", 0.0), &DEFAULT_STARTS).unwrap();
        for live in [at("red", 1.0), at("blue", 3.53)] {
            let error = verify_start(&live, &DEFAULT_STARTS).unwrap_err();
            assert!(error.to_string().contains("seed/team mismatch"));
        }
    }

    #[test]
    fn a_live_blue_start_needs_no_matching_map_team() {
        let live = json!({"team": "blue", "raw_odom": [0, 0]});
        assert_eq!(
            verify_start(&live, &DEFAULT_STARTS).unwrap(),
            [3.53, -0.426, 0.0]
        );
    }

    #[test]
    fn boot_pi_over_two_allows_float32_serialization_noise() {
        let yaw = f64::from(FRAC_PI_2 as f32);
        for (team, sign) in TEAMS {
            valid(&boot(team, yaw), team, [sign * 3.53, -0.426, yaw]).unwrap();
        }
    }

    #[test]
    fn field_rejects_old_headings() {
        for (team, sign) in TEAMS {
            for (yaw, reported) in [(0.0, 0.0), (PI, PI), (-FRAC_PI_2, 0.0)] {
                let pose = [sign * 3.53, -0.426, yaw];
                assert!(valid(&boot(team, reported), team, pose).is_err());
            }
        }
    }

    #[test]
    fn field_trusts_boot_contract_over_placeholder_chassis_yaw() {
        for (team, sign) in TEAMS {
            let (x, y) = (sign * 3.53, -0.426);
            valid(&boot(team, 0.0), team, [x, y, FRAC_PI_2]).unwrap();
            let (correction, root) = registration([x, y, 0.0], x, y, FRAC_PI_2, BOOT_CHASSIS_YAW);
            assert_near(&correction, &[0.0; 3]);
            assert_near(&root, &[x, y, 0.0]);
        }
    }
}

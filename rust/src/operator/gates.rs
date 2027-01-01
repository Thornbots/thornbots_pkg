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

//! What the live robot must show before a step passes. No ROS calls, so the tests need no robot.

use nalgebra::{Matrix2, Matrix3};
use ros_env::dji_serial_bridge::msg::RefSysStatus;
use ros_env::geometry_msgs::msg::{PoseWithCovariance, PoseWithCovarianceStamped};
use ros_env::nav_msgs::msg::Odometry;
use ros_env::sensor_msgs::msg::{JointState, LaserScan};
use serde_json::{json, Map, Value};
use thornbots_ros::node::nanoseconds;
use thornbots_ros::tf;

use crate::operator::cli::Gates;
use crate::operator::error::{Error, Result};
use crate::operator::field::{angle, distance, Pose};
use crate::operator::python;
use crate::operator::session::near_zero;
use crate::operator::starts::Team;

pub fn age(now: i64, stamp: i64) -> f64 {
    (now - stamp) as f64 / 1e9
}

/// Beam count, angle_min, angle_max, angle_increment; rad.
pub type Geometry = [f64; 4];

pub fn scan_geometry(scan: &LaserScan) -> Result<Geometry> {
    let [min, max, step] = [scan.angle_min, scan.angle_max, scan.angle_increment].map(f64::from);
    if ![min, max, step].iter().all(|v| v.is_finite()) || step <= 0.0 {
        return Err(Error::invalid("invalid lidar angular geometry"));
    }
    let count = scan.ranges.len();
    if count < 10 || (max - min - (count as f64 - 1.0) * step).abs() > step * 0.02 {
        return Err(Error::invalid(
            "lidar beam count disagrees with angular geometry; driver repair required",
        ));
    }
    Ok([count as f64, min, max, step])
}

pub fn geometry_matches(reference: &Geometry, current: &Geometry) -> bool {
    let close = |a: f64, b: f64| (a - b).abs() <= 1e-7 + 1e-6 * b.abs();
    reference[0] == current[0] && (1..4).all(|i| close(reference[i], current[i]))
}

/// Fresh scans of one fixed geometry.
#[derive(Default)]
pub struct ScanCheck {
    pub geometry: Option<Geometry>,
    pub count: usize,
    stamp: Option<i64>,
}

impl ScanCheck {
    pub fn add(&mut self, scan: &LaserScan, now: i64, max_age: f64) -> Result {
        let current = scan_geometry(scan)?;
        if self
            .geometry
            .is_some_and(|g| !geometry_matches(&g, &current))
        {
            return Err(Error::invalid(
                "VARIABLE LIDAR GEOMETRY: beam count/angular lattice changed; \
                 Karto cannot map this stream. Repair driver before mapping/localization",
            ));
        }
        let stamp = nanoseconds(&scan.header.stamp);
        let age = age(now, stamp);
        if !(-0.2..=max_age).contains(&age) || self.stamp.is_some_and(|last| stamp <= last) {
            let step = self.stamp.map_or("none".into(), |last| {
                format!("{:.3} s", (stamp - last) as f64 / 1e9)
            });
            return Err(Error::invalid(format!(
                "lidar scan stamp is stale or non-increasing: age={age:.3} s (allowed -0.2 to {}), \
                 step={step}, stamp={:.3}, clock={:.3}, accepted={}",
                python::float(max_age),
                stamp as f64 / 1e9,
                stamp as f64 / 1e9 + age,
                self.count
            )));
        }
        self.geometry = Some(current);
        self.stamp = Some(stamp);
        self.count += 1;
        Ok(())
    }
}

/// Odometry near zero, the team, and the live mapping session.
#[derive(Clone, Debug)]
pub struct Inputs {
    room: bool,
    no_referee: bool,
    team: Option<Team>,
    session: bool,
    /// Keyed as in boot.json, in order of arrival.
    pub seen: Map<String, Value>,
}

impl Inputs {
    pub fn new(room: bool, no_referee: bool, team: Option<Team>, session: bool) -> Result<Self> {
        if no_referee && (room || team.is_none()) {
            return Err(Error::invalid(
                "--no-referee requires --team red|blue in field mode",
            ));
        }
        let mut inputs = Self {
            room,
            no_referee,
            team,
            session,
            seen: Map::new(),
        };
        if room || no_referee {
            inputs.set_team(if room { None } else { team });
        }
        Ok(inputs)
    }

    fn set_team(&mut self, team: Option<Team>) {
        self.seen.insert("team".into(), team.map(Team::name).into());
    }

    pub fn on_odom(&mut self, message: &Odometry, now: i64, max_age: f64) {
        let age = age(now, nanoseconds(&message.header.stamp));
        let p = &message.pose.pose.position;
        if (0.0..=max_age).contains(&age) && p.x.is_finite() && p.y.is_finite() {
            self.seen.insert("raw_odom".into(), json!([p.x, p.y]));
        }
    }

    pub fn on_ref_sys(&mut self, message: &RefSysStatus) -> Result {
        if message.robot_id == 0 || self.room {
            return Ok(());
        }
        let team = if message.is_on_blue_team {
            Team::Blue
        } else {
            Team::Red
        };
        if self.no_referee && self.team != Some(team) {
            return Err(Error::invalid("explicit team disagrees with live referee"));
        }
        self.set_team(Some(team));
        Ok(())
    }

    pub fn on_session(&mut self, id: String) {
        self.seen.insert("session_id".into(), id.into());
    }

    pub fn ready(&self) -> bool {
        let has = |name: &str| self.seen.contains_key(name);
        has("raw_odom")
            && has("team")
            && (has("session_id") || !self.session)
            && (self.room || near_zero(&self.seen["raw_odom"]))
    }

    pub fn timeout(&self) -> String {
        format!(
            "timeout waiting for raw /odom near zero, referee team, live session; received {}",
            python::repr(&self.seen.clone().into())
        )
    }

    pub fn result(&self) -> Map<String, Value> {
        let mut result = self.seen.clone();
        let mode = if self.room { "room" } else { "field" };
        result.insert("frame_mode".into(), mode.into());
        result
    }
}

/// Parked samples of the root pose and chassis yaw.
#[derive(Default)]
pub struct BootSamples(Vec<BootSample>);

#[derive(Clone, Copy, Debug)]
pub struct BootSample {
    pub stamp: i64,
    pub root: Pose,
    pub chassis_yaw: f64,
}

pub fn chassis_yaw(message: &JointState) -> Option<f64> {
    let i = message.name.iter().position(|name| name == "chassis_yaw")?;
    message.position.get(i).copied()
}

impl BootSamples {
    pub fn is_new(&self, stamp: i64) -> bool {
        self.0.last().is_none_or(|last| stamp > last.stamp)
    }

    /// True once there are enough.
    pub fn add(&mut self, sample: BootSample) -> bool {
        self.0.push(sample);
        self.0.len() >= 20 && age(sample.stamp, self.0[0].stamp) >= 2.0
    }

    /// The last sample, if the robot stood still.
    pub fn parked(&self) -> Result<Value> {
        let (Some(first), Some(last)) = (self.0.first(), self.0.last()) else {
            return Err(Error::invalid("nonfinite boot pose"));
        };
        let moved = |s: &BootSample| {
            distance(&s.root, &first.root) > 0.03
                || angle(s.root[2] - first.root[2]).abs() > 0.03
                || angle(s.chassis_yaw - first.chassis_yaw).abs() > 0.03
        };
        if self.0.iter().any(moved) {
            return Err(Error::invalid(
                "boot capture moved >3 cm/0.03 rad; park and retry before mapping",
            ));
        }
        if !last
            .root
            .iter()
            .chain([&last.chassis_yaw])
            .all(|v| v.is_finite())
        {
            return Err(Error::invalid("nonfinite boot pose"));
        }
        Ok(json!({
            "stamp_ns": last.stamp,
            "root": last.root,
            "chassis_yaw": last.chassis_yaw,
        }))
    }
}

pub fn pose_of(pose: &PoseWithCovariance) -> Pose {
    let p = &pose.pose.position;
    [p.x, p.y, tf::yaw(tf::rotation(&pose.pose.orientation))]
}

/// A tight, well-formed AMCL pose near `expected`.
pub fn sample_ok(pose: &PoseWithCovariance, expected: Pose, gates: &Gates) -> bool {
    let at = |row: usize, column: usize| pose.covariance[row * 6 + column];
    let axes = [0, 1, 5];
    let covariance = Matrix3::from_fn(|i, j| at(axes[i], axes[j]));
    let rotation = tf::rotation(&pose.pose.orientation);
    let p = &pose.pose.position;
    let mut values = [p.x, p.y].into_iter().chain(rotation);
    if !values.all(f64::is_finite) || !covariance.iter().all(|v| v.is_finite()) {
        return false;
    }
    let symmetric = covariance
        .iter()
        .zip(covariance.transpose().iter())
        .all(|(a, b)| (a - b).abs() <= 1e-8 + 1e-5 * b.abs());
    let norm: f64 = rotation.iter().map(|v| v * v).sum();
    if !symmetric || covariance.symmetric_eigenvalues().min() < -1e-9 || (norm - 1.0).abs() > 0.01 {
        return false;
    }
    let position: Matrix2<f64> = covariance.fixed_view::<2, 2>(0, 0).into();
    let observed = pose_of(pose);
    position.symmetric_eigenvalues().max() <= gates.max_std.powi(2)
        && covariance[(2, 2)] <= gates.max_yaw_std.powi(2)
        && distance(&observed, &expected) <= gates.max_distance
        && angle(observed[2] - expected[2]).abs() <= gates.max_yaw
}

/// Counts consecutive good AMCL poses. `clock` arguments are monotonic seconds.
#[derive(Default)]
pub struct Convergence {
    start: Option<f64>,
    count: i64,
    stamp: Option<i64>,
    last: Option<f64>,
    pub observed: Option<Pose>,
}

impl Convergence {
    pub fn on_pose(
        &mut self,
        message: &PoseWithCovarianceStamped,
        expected: Pose,
        gates: &Gates,
        max_age: f64,
        now: i64,
        clock: f64,
    ) {
        let stamp = nanoseconds(&message.header.stamp);
        self.observed = Some(pose_of(&message.pose));
        if self.stamp == Some(stamp) {
            return;
        }
        let valid = message.header.frame_id == "map"
            && (-0.2..=max_age).contains(&age(now, stamp))
            && sample_ok(&message.pose, expected, gates)
            && self.stamp.is_none_or(|last| stamp > last)
            && self.last.is_none_or(|last| clock - last <= max_age);
        self.stamp = Some(stamp);
        self.last = Some(clock);
        if valid {
            self.start.get_or_insert(clock);
            self.count += 1;
        } else {
            self.reset();
        }
    }

    pub fn reset(&mut self) {
        self.start = None;
        self.count = 0;
    }

    pub fn started(&self) -> bool {
        self.start.is_some()
    }

    pub fn held(&self, gates: &Gates, max_age: f64, clock: f64) -> bool {
        self.count >= gates.samples
            && self.start.is_some_and(|start| clock - start >= gates.hold)
            && self.last.is_some_and(|last| clock - last <= max_age)
    }

    pub fn timeout(&self, expected: &Value, pose: Pose, gates: &Gates) -> String {
        let away = self.observed.is_some_and(|observed| {
            distance(&observed, &pose) > gates.max_distance
                || angle(observed[2] - pose[2]).abs() > gates.max_yaw
        });
        let reason = if away {
            "away from registered start; return and park"
        } else {
            "fresh covariance/scan/TF gates did not pass"
        };
        let observed = self
            .observed
            .map_or("None".into(), |observed| python::repr_floats(&observed));
        format!(
            "convergence timeout: {reason}; observed={observed}, expected={}",
            python::repr(expected)
        )
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use thornbots_ros::node::stamp;

    use super::*;

    const S: i64 = 1_000_000_000;

    fn scan(count: usize) -> LaserScan {
        LaserScan {
            ranges: vec![1.0; count],
            angle_min: -PI as f32,
            angle_max: PI as f32,
            angle_increment: (2.0 * PI / (count as f64 - 1.0)) as f32,
            ..Default::default()
        }
    }

    #[test]
    fn variable_lidar_count_and_angles_are_rejected() {
        let geometry = scan_geometry(&scan(360)).unwrap();
        assert!(geometry_matches(
            &geometry,
            &scan_geometry(&scan(360)).unwrap()
        ));
        assert!(!geometry_matches(
            &geometry,
            &scan_geometry(&scan(341)).unwrap()
        ));
        let mut changed = scan(360);
        changed.angle_increment *= 1.01;
        let error = scan_geometry(&changed).unwrap_err().to_string();
        assert!(error.contains("beam count"));
        let mut check = ScanCheck::default();
        check.add(&scan(360), 0, 30.0).unwrap();
        let error = check.add(&scan(341), 0, 30.0).unwrap_err().to_string();
        assert!(error.starts_with("VARIABLE LIDAR GEOMETRY"));
    }

    #[test]
    fn preflight_rejection_reports_the_failing_values() {
        for (stamps, reason) in [
            (
                &[100_300][..],
                "age=-0.300 s (allowed -0.2 to 30.0), step=none, stamp=100.300, clock=100.000, accepted=0",
            ),
            (
                &[69_000],
                "age=31.000 s (allowed -0.2 to 30.0), step=none, stamp=69.000, clock=100.000, accepted=0",
            ),
            (
                &[99_900, 99_900],
                "age=0.100 s (allowed -0.2 to 30.0), step=0.000 s, stamp=99.900, clock=100.000, accepted=1",
            ),
        ] {
            let mut check = ScanCheck::default();
            let add = |ms: &i64| {
                let mut message = scan(360);
                message.header.stamp = stamp(ms * 1_000_000);
                check.add(&message, 100 * S, 30.0)
            };
            let error = stamps.iter().map(add).find_map(Result::err).unwrap();
            assert_eq!(
                error.to_string(),
                format!("lidar scan stamp is stale or non-increasing: {reason}")
            );
        }
    }

    fn odom(x: f64) -> Odometry {
        let mut message = Odometry::default();
        message.header.stamp = stamp(S);
        message.pose.pose.position.x = x;
        message
    }

    #[test]
    fn robot_id_zero() {
        for (room, no_referee, team, passes) in [
            (true, false, None, true),
            (false, false, None, false),
            (false, true, Some(Team::Red), true),
            (false, true, Some(Team::Blue), true),
        ] {
            let mut inputs = Inputs::new(room, no_referee, team, false).unwrap();
            inputs.on_odom(&odom(0.0), S, 3.0);
            inputs.on_ref_sys(&RefSysStatus::default()).unwrap();
            assert_eq!(inputs.ready(), passes);
            if passes {
                assert_eq!(Team::from_json(inputs.result().get("team")), team);
            }
        }
        assert!(Inputs::new(false, true, None, false).is_err());
        assert!(Inputs::new(true, true, Some(Team::Red), false).is_err());
    }

    #[test]
    fn inputs_need_a_start_near_zero_and_an_agreeing_referee() {
        let blue = RefSysStatus {
            robot_id: 107,
            is_on_blue_team: true,
            ..Default::default()
        };
        let mut inputs = Inputs::new(false, false, None, true).unwrap();
        inputs.on_ref_sys(&blue).unwrap();
        inputs.on_odom(&odom(0.5), S, 3.0);
        inputs.on_session("id".into());
        assert!(!inputs.ready());
        assert!(inputs
            .timeout()
            .ends_with("received {'team': 'blue', 'raw_odom': [0.5, 0.0], 'session_id': 'id'}"));
        inputs.on_odom(&odom(0.1), 9 * S, 3.0);
        assert!(!inputs.ready(), "a stale /odom was used");
        inputs.on_odom(&odom(0.1), S, 3.0);
        assert!(inputs.ready());
        let mut red = Inputs::new(false, true, Some(Team::Red), false).unwrap();
        assert!(red.on_ref_sys(&blue).is_err());
    }

    fn pose(covariance: [f64; 3], x: f64, yaw: f64) -> PoseWithCovariance {
        let mut pose = PoseWithCovariance::default();
        for (i, value) in [0, 7, 35].into_iter().zip(covariance) {
            pose.covariance[i] = value;
        }
        pose.pose.position.x = x;
        pose.pose.position.y = 2.0;
        pose.pose.orientation.z = (yaw / 2.0).sin();
        pose.pose.orientation.w = (yaw / 2.0).cos();
        pose
    }

    const TIGHT: [f64; 3] = [0.01; 3];
    const AT: Pose = [1.0, 2.0, 0.0];

    #[test]
    fn convergence_rejects_bad_covariance_and_wrong_hypothesis() {
        let accepted = |pose: &PoseWithCovariance| sample_ok(pose, AT, &Gates::default());
        assert!(accepted(&pose(TIGHT, 1.0, 0.0)));
        assert!(!accepted(&pose(TIGHT, 2.0, 0.0)));
        assert!(!accepted(&pose(TIGHT, 1.0, PI)));
        for value in [f64::NAN, f64::INFINITY, -1.0, 1.0] {
            assert!(!accepted(&pose([value, 0.01, 0.01], 1.0, 0.0)));
        }
        let mut correlated = pose(TIGHT, 1.0, 0.0);
        correlated.covariance[1] = 0.1;
        assert!(!accepted(&correlated), "asymmetric");
        correlated.covariance[6] = 0.1;
        assert!(!accepted(&correlated));
    }

    #[test]
    fn convergence_needs_an_unbroken_run_of_good_poses() {
        let gates = Gates::default();
        let mut state = Convergence::default();
        let feed = |state: &mut Convergence, second: i64, x: f64| {
            let mut message = PoseWithCovarianceStamped {
                pose: pose(TIGHT, x, 0.0),
                ..Default::default()
            };
            message.header.frame_id = "map".into();
            message.header.stamp = stamp(second * S);
            state.on_pose(&message, AT, &gates, 3.0, second * S, second as f64);
        };
        for second in 1..=5 {
            feed(&mut state, second, 1.0);
            feed(&mut state, second, 1.0);
        }
        assert!(!state.held(&gates, 3.0, 5.0), "repeated stamps counted");
        feed(&mut state, 6, 1.0);
        assert!(state.held(&gates, 3.0, 6.0));
        assert!(!state.held(&gates, 3.0, 9.5), "no longer fresh");
        feed(&mut state, 7, 2.0);
        assert!(!state.started());
        let text = state.timeout(&json!([1, 2, 0]), AT, &gates);
        assert_eq!(
            text,
            "convergence timeout: away from registered start; return and park; \
             observed=[2.0, 2.0, 0.0], expected=[1, 2, 0]"
        );
        feed(&mut state, 8, 1.0);
        feed(&mut state, 12, 1.0);
        assert!(!state.started(), "a gap longer than max_age");
    }

    #[test]
    fn a_boot_capture_needs_two_parked_seconds() {
        let sample = |i: i64, x: f64| BootSample {
            stamp: i * S / 10,
            root: [x, 0.0, 0.0],
            chassis_yaw: 0.0,
        };
        let mut samples = BootSamples::default();
        for i in 0..20 {
            assert!(!samples.add(sample(i, 0.0)));
        }
        assert!(!samples.is_new(19 * S / 10));
        assert!(samples.add(sample(20, 0.01)));
        assert_eq!(
            python::repr(&samples.parked().unwrap()),
            "{'stamp_ns': 2000000000, 'root': [0.01, 0.0, 0.0], 'chassis_yaw': 0.0}"
        );
        samples.add(sample(21, 0.04));
        assert!(samples
            .parked()
            .unwrap_err()
            .to_string()
            .contains("moved >3 cm"));
    }
}

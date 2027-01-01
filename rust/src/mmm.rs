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

//! Mapping mode: the MCB ping protocol, the gates that say the robot is parked on its start
//! mark, and the files a save leaves behind.

use std::collections::VecDeque;
use std::f64::consts::PI;
use std::fs::{self, File, OpenOptions};
use std::io::{self, Write};
use std::os::unix::fs::{OpenOptionsExt, PermissionsExt};
use std::path::Path;

use rustix::fs::OFlags;

use crate::match_wifi_guard::temporary_beside;
use crate::number_format::general;

#[cfg(test)]
mod tests;

const START_ENTRY_DISTANCE_M: f64 = 0.50;
const START_ENTRY_YAW: f64 = 15.0 * PI / 180.0;
const START_EXIT_DISTANCE_M: f64 = 0.60;
const START_EXIT_YAW: f64 = 18.0 * PI / 180.0;
const BOOT_SPAWN_DISTANCE_M: f64 = 0.30;
const SAVE_SPAWN_DISTANCE_M: f64 = 0.50;
/// s
const MAX_AGE: f64 = 0.5;
/// s
const PARKED_DWELL: f64 = 2.0;
/// m and rad
const PARKED_TOLERANCE: f64 = 0.03;
/// s
const QUIET_INTERVAL: f64 = 5.0;
const MAX_ATTEMPTS: u32 = 10;
const MIN_FRESH_SCANS: usize = 20;

pub const HOST_REQUEST: &[u8] = b"MMM_READY_SAVE_COMPLETE\n";

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pose {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

impl Pose {
    fn is_finite(&self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.yaw.is_finite()
    }

    fn distance(&self, other: &Self) -> f64 {
        (self.x - other.x).hypot(self.y - other.y)
    }

    fn yaw_distance(&self, other: &Self) -> f64 {
        wrap(self.yaw - other.yaw).abs()
    }
}

pub fn wrap(angle: f64) -> f64 {
    angle.sin().atan2(angle.cos())
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpawnCheck {
    Boot,
    Save,
}

pub fn near_raw_start(x: f64, y: f64, check: SpawnCheck) -> bool {
    let limit = match check {
        SpawnCheck::Boot => BOOT_SPAWN_DISTANCE_M,
        SpawnCheck::Save => SAVE_SPAWN_DISTANCE_M,
    };
    x.is_finite() && y.is_finite() && x.hypot(y) <= limit
}

fn is_fresh(stamp: f64, now: f64) -> bool {
    stamp.is_finite() && now.is_finite() && (0.0..=MAX_AGE).contains(&(now - stamp))
}

/// Whether the robot is parked near where it booted.
pub struct StartGate {
    boot: Pose,
    at_start: bool,
    samples: VecDeque<(f64, Pose)>,
}

impl StartGate {
    pub fn new(boot: Pose) -> Self {
        Self {
            boot,
            at_start: false,
            samples: VecDeque::new(),
        }
    }

    pub fn at_start(&self) -> bool {
        self.at_start
    }

    pub fn reset(&mut self, boot: Pose) {
        *self = Self::new(boot);
    }

    pub fn update(&mut self, pose: Option<Pose>, stamp: f64, now: f64) -> bool {
        self.at_start = pose.is_some_and(|pose| self.is_parked_at_start(pose, stamp, now));
        if pose.is_none() {
            self.samples.clear();
        }
        self.at_start
    }

    fn is_parked_at_start(&mut self, pose: Pose, stamp: f64, now: f64) -> bool {
        let newest = self.samples.back().map(|(t, _)| *t);
        let distance = pose.distance(&self.boot);
        let yaw = pose.yaw_distance(&self.boot);
        if !pose.is_finite()
            || !self.boot.is_finite()
            || !is_fresh(stamp, now)
            || newest.is_some_and(|newest| stamp < newest)
            || distance > START_EXIT_DISTANCE_M
            || yaw > START_EXIT_YAW
        {
            self.samples.clear();
            return false;
        }
        if newest.is_none_or(|newest| stamp > newest) {
            self.samples.push_back((stamp, pose));
        }
        while self
            .samples
            .get(1)
            .is_some_and(|(second, _)| stamp - second >= PARKED_DWELL)
        {
            self.samples.pop_front();
        }
        let dwelled = self
            .samples
            .front()
            .is_some_and(|(oldest, _)| stamp - oldest >= PARKED_DWELL);
        let still = self.samples.iter().all(|(_, sample)| {
            pose.distance(sample) <= PARKED_TOLERANCE + 1e-9
                && pose.yaw_distance(sample) <= PARKED_TOLERANCE + 1e-9
        });
        still
            && (self.at_start
                || (dwelled && distance <= START_ENTRY_DISTANCE_M && yaw <= START_ENTRY_YAW))
    }
}

/// Beam count, first angle, last angle and increment.
pub type ScanGeometry = [f64; 4];

/// Whether the lidar is delivering fresh scans of one unchanging geometry.
#[derive(Default)]
pub struct ScanGate {
    geometry: Option<ScanGeometry>,
    stamp: Option<f64>,
    fresh_scans: usize,
    geometry_failed: bool,
}

impl ScanGate {
    pub fn geometry(&self) -> Option<&ScanGeometry> {
        self.geometry.as_ref()
    }

    pub fn geometry_failed(&self) -> bool {
        self.geometry_failed
    }

    pub fn update(&mut self, geometry: ScanGeometry, stamp: f64, now: f64) -> bool {
        let [beams, first, last, increment] = geometry;
        let well_formed = geometry.iter().all(|v| v.is_finite())
            && beams >= 10.0
            && increment > 0.0
            && (last - first - (beams - 1.0) * increment).abs() <= increment * 0.02;
        if let (true, Some(known)) = (well_formed, &self.geometry) {
            self.geometry_failed |= geometry.iter().zip(known).enumerate().any(|(i, (v, k))| {
                let tolerance = if i == 0 { 0.0 } else { 1e-7 + 1e-6 * k.abs() };
                (v - k).abs() > tolerance
            });
        }
        if !well_formed
            || self.geometry_failed
            || !is_fresh(stamp, now)
            || stamp <= self.stamp.unwrap_or(-1.0)
        {
            self.fresh_scans = 0;
            return false;
        }
        self.geometry.get_or_insert(geometry);
        self.stamp = Some(stamp);
        self.fresh_scans += 1;
        true
    }

    pub fn ready(&self, now: f64) -> bool {
        !self.geometry_failed
            && self.fresh_scans >= MIN_FRESH_SCANS
            && self
                .stamp
                .is_some_and(|stamp| (0.0..=MAX_AGE).contains(&(now - stamp)))
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Action {
    Send(u8),
    Dispatch(u8),
    Warn(String),
}

fn is_transaction(number: u8) -> bool {
    matches!(number, 2 | 4 | 6)
}

/// The ping exchange with the MCB. Odd numbers are its requests, even ones are ours; each is
/// echoed. Carry out `next_action` until it is empty after every call.
#[derive(Default)]
pub struct Protocol {
    actions: VecDeque<Action>,
    pending: Option<u8>,
    completed_even: Option<u8>,
    failed: Option<u8>,
    odd_seen: [Option<f64>; 7],
    even_used: [Option<f64>; 7],
    last_ping: Option<f64>,
    last_attempt: f64,
    attempts: u32,
}

impl Protocol {
    pub fn next_action(&mut self) -> Option<Action> {
        self.actions.pop_front()
    }

    pub fn pending(&self) -> Option<u8> {
        self.pending
    }

    pub fn completed_even(&self) -> Option<u8> {
        self.completed_even
    }

    pub fn failed(&self) -> Option<u8> {
        self.failed
    }

    fn send(&mut self, number: u8) {
        self.actions.push_back(Action::Send(number));
    }

    /// Keeps the odd receive windows: final legs must not dispatch another session.
    pub fn reset_session(&mut self) {
        self.pending = None;
        self.completed_even = None;
        self.failed = None;
        self.even_used = [None; 7];
    }

    pub fn request(&mut self, number: u8, now: f64) -> bool {
        if !is_transaction(number)
            || self.pending.is_some()
            || self.even_used[usize::from(number)].is_some_and(|used| now - used < QUIET_INTERVAL)
        {
            return false;
        }
        self.pending = Some(number);
        self.last_attempt = now;
        self.attempts = 1;
        self.failed = None;
        self.send(number);
        true
    }

    pub fn receive(&mut self, number: u8, now: f64) {
        if matches!(number, 1 | 3) {
            let previous = self.odd_seen[usize::from(number)].replace(now);
            self.send(number);
            if previous.is_none_or(|previous| now - previous >= QUIET_INTERVAL) {
                self.actions.push_back(Action::Dispatch(number));
            }
        } else if is_transaction(number) && self.pending == Some(number) {
            self.pending = None;
            self.even_used[usize::from(number)] = Some(now);
            self.send(number);
            self.completed_even = Some(number);
        }
    }

    pub fn tick(&mut self, now: f64) {
        if self.last_ping.is_none_or(|last| now - last >= 1.0) {
            self.send(0);
            self.last_ping = Some(now);
        }
        let Some(number) = self.pending else {
            return;
        };
        if now - self.last_attempt < 0.5 {
            return;
        }
        if self.attempts >= MAX_ATTEMPTS {
            self.pending = None;
            self.even_used[usize::from(number)] = Some(now);
            self.failed = Some(number);
            self.actions.push_back(Action::Warn(format!(
                "MMM {number} ACK TIMEOUT after {MAX_ATTEMPTS} attempts; retry after quiet interval"
            )));
        } else {
            self.last_attempt = now;
            self.attempts += 1;
            self.send(number);
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SaveDecision {
    Ignore,
    Incomplete,
    Ready,
}

pub fn decide_save(
    session_ready: bool,
    busy: bool,
    at_start: bool,
    completed_even: Option<u8>,
) -> SaveDecision {
    if !session_ready || busy {
        SaveDecision::Ignore
    } else if at_start && completed_even == Some(2) {
        SaveDecision::Ready
    } else {
        SaveDecision::Incomplete
    }
}

/// Fails a Ready save once the robot is seen not parked while it runs.
#[derive(Default)]
pub struct SaveGuard {
    ready: bool,
    lost: bool,
}

impl SaveGuard {
    pub fn begin(&mut self, ready_save: bool) {
        *self = Self {
            ready: ready_save,
            lost: false,
        };
    }

    pub fn observe(&mut self, parked: bool) {
        self.lost |= !parked;
    }

    pub fn accept(&self, saved: bool) -> bool {
        saved && !(self.ready && self.lost)
    }
}

/// Which even number the MCB should be told: 6 setup failed, 4 mapping, 2 ready to save.
#[derive(Default)]
pub struct Workflow {
    announced: Option<u8>,
    configured: bool,
    mapping_ready: bool,
    recovering_ready: bool,
}

impl Workflow {
    pub fn start_session(&mut self, protocol: &mut Protocol) {
        protocol.reset_session();
        *self = Self::default();
    }

    pub fn setup_result(&mut self, mapping_mode: bool, success: bool) {
        *self = Self {
            configured: true,
            mapping_ready: mapping_mode && success,
            ..Self::default()
        };
    }

    pub fn save_requested(&mut self, protocol: &Protocol, decision: SaveDecision) {
        // A 2 that is pending or timed out may still have reached the MCB.
        let ready_may_be_known = [
            protocol.completed_even(),
            protocol.pending(),
            protocol.failed(),
        ]
        .contains(&Some(2));
        if decision == SaveDecision::Incomplete && ready_may_be_known {
            self.recovering_ready = true;
            // A 4 already in flight serves as the recovery exchange.
            if protocol.pending() != Some(4) {
                self.announced = None;
            }
        }
    }

    pub fn save_result(&mut self, ready_save: bool, success: bool) {
        if ready_save && !success {
            self.recovering_ready = true;
            self.announced = None;
        }
    }

    /// Call after `Protocol::tick`.
    pub fn tick(&mut self, protocol: &mut Protocol, at_start: bool, now: f64) {
        if !self.configured {
            return;
        }
        if protocol.failed() == self.announced {
            self.announced = None;
        }
        if self.announced == Some(4)
            && protocol.pending().is_none()
            && protocol.completed_even() == Some(4)
        {
            self.recovering_ready = false;
        }
        let desired = if !self.mapping_ready {
            6
        } else if self.recovering_ready || !at_start {
            4
        } else {
            2
        };
        if self.announced != Some(desired) && protocol.request(desired, now) {
            self.announced = Some(desired);
        }
    }
}

/// What was true when the robot was parked on its start mark.
#[derive(Clone, Debug)]
pub struct Boot<'a> {
    /// s
    pub stamp: f64,
    pub root: Pose,
    pub chassis_yaw: f64,
    pub geometry: ScanGeometry,
    /// None in a room.
    pub team: Option<&'a str>,
    pub raw_odom: [f64; 2],
}

impl Boot<'_> {
    pub fn write(&self, session: &Path) -> io::Result<()> {
        let id = session.file_name().unwrap_or_default().to_string_lossy();
        let list = |values: &[f64]| {
            let values: Vec<_> = values.iter().map(|v| general(*v, 17)).collect();
            values.join(",")
        };
        let mode = if self.team.is_some() { "field" } else { "room" };
        let team = self
            .team
            .map_or_else(|| "null".into(), |team| format!("\"{team}\""));
        let boot = format!(
            "{{\"stamp_ns\":{},\"root\":[{}],\"chassis_yaw\":{},\"geometry\":[{}],\
             \"session_id\":\"{id}\",\"frame_mode\":\"{mode}\",\"team\":{team},\
             \"raw_odom\":[{}]}}",
            (self.stamp * 1e9) as i64,
            list(&[self.root.x, self.root.y, self.root.yaw]),
            general(self.chassis_yaw, 17),
            list(&self.geometry),
            list(&self.raw_odom),
        );
        fs::write(session.join("boot.json"), boot)?;
        fs::write(
            session.join("session.json"),
            format!("{{\"session_id\":\"{id}\",\"frame_mode\":\"{mode}\"}}"),
        )
    }
}

pub fn create_session(session: &Path) -> io::Result<()> {
    if let Some(parent) = session.parent() {
        fs::create_dir_all(parent)?;
    }
    fs::create_dir(session).map_err(|error| match error.kind() {
        io::ErrorKind::AlreadyExists => io::Error::other("session directory already exists"),
        _ => error,
    })
}

fn sync_path(path: &Path) -> io::Result<()> {
    let file = OpenOptions::new()
        .read(true)
        .custom_flags(OFlags::NOFOLLOW.bits() as i32)
        .open(path)
        .map_err(|_| io::Error::other("cannot open saved path for fsync"))?;
    file.sync_all()
        .map_err(|_| io::Error::other("cannot fsync saved path"))
}

fn sync_bundle(directory: &Path) -> io::Result<()> {
    for item in fs::read_dir(directory)? {
        sync_path(&item?.path())?;
    }
    sync_path(directory)?;
    sync_path(directory.parent().unwrap_or(Path::new("")))
}

/// Makes a saved candidate durable. With `snapshot`, marks it validated and moves it there.
pub fn finalize_save(candidate: &Path, session: &Path, snapshot: Option<&Path>) -> io::Result<()> {
    let boot = candidate.join("boot.json");
    if boot.try_exists()? {
        return Err(io::ErrorKind::AlreadyExists.into());
    }
    fs::copy(session.join("boot.json"), boot)?;
    if snapshot.is_some() {
        let temporary = candidate.join("save.json.tmp");
        fs::write(&temporary, "{\"validated\":true}\n")?;
        fs::rename(temporary, candidate.join("save.json"))?;
    }
    sync_bundle(candidate)?;
    if let Some(snapshot) = snapshot {
        if snapshot.try_exists()? {
            return Err(io::Error::other("snapshot already exists"));
        }
        fs::rename(candidate, snapshot)?;
        sync_path(session)?;
    }
    Ok(())
}

/// The host helper accepts only a 0600 file with exactly `HOST_REQUEST` in it.
pub fn write_host_request(path: &Path) -> io::Result<()> {
    let temporary = temporary_beside(path);
    let file = OpenOptions::new()
        .write(true)
        .create_new(true)
        .mode(0o600)
        .open(&temporary)
        .map_err(|_| io::Error::other("cannot create host request file"))?;
    let written = persist(file)
        .map_err(|_| io::Error::other("cannot persist host request file"))
        .and_then(|()| fs::rename(&temporary, path));
    if written.is_err() {
        let _ = fs::remove_file(&temporary);
    }
    written
}

fn persist(mut file: File) -> io::Result<()> {
    file.set_permissions(fs::Permissions::from_mode(0o600))?;
    file.write_all(HOST_REQUEST)?;
    file.sync_all()
}

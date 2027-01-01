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

//! Tracks robot-sized lidar clusters that are clear of the saved map, and picks which one the
//! camera should look at.

use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

#[cfg(test)]
mod tests;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Point {
    pub x: f64,
    pub y: f64,
}

impl Point {
    fn distance(self, other: Self) -> f64 {
        (self.x - other.x).hypot(self.y - other.y)
    }
}

/// `angle` in [-pi, pi], exactly (C's `remainder`).
fn wrap(angle: f64) -> f64 {
    let rest = angle % TAU;
    if rest > PI {
        rest - TAU
    } else if rest < -PI {
        rest + TAU
    } else {
        rest
    }
}

/// Whether the head, as (s, rad), turned slowly enough from `start` to `end`. The total turn
/// counts, not the peak rate: a commanded turn moves the head in small steps.
pub fn sweep_is_still(head: &[(f64, f64)], start: f64, end: f64, max_rate: f64) -> bool {
    const MAX_GAP_S: f64 = 0.1;
    let [first, .., last] = head else {
        return false;
    };
    if first.0 > start || last.0 < end {
        return false;
    }
    let (mut turned, mut low, mut high, mut covered) = (0.0, 0f64, 0f64, 0.0);
    for pair in head.windows(2) {
        let [(a, angle_a), (b, angle_b)] = [pair[0], pair[1]];
        if b < start || a > end {
            continue;
        }
        if b <= a || b - a > MAX_GAP_S || !angle_a.is_finite() || !angle_b.is_finite() {
            return false;
        }
        turned += wrap(angle_b - angle_a);
        low = low.min(turned);
        high = high.max(turned);
        covered += b - a;
    }
    high - low <= max_rate * covered
}

#[derive(Clone, Debug, Default)]
pub struct Grid {
    pub width: i32,
    pub height: i32,
    /// m
    pub resolution: f64,
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    pub cells: Vec<i8>,
}

impl Grid {
    pub fn valid(&self) -> bool {
        self.width > 0
            && self.height > 0
            && self.resolution.is_finite()
            && self.resolution > 0.0
            && self.x.is_finite()
            && self.y.is_finite()
            && self.yaw.is_finite()
            && self.cells.len() == self.width as usize * self.height as usize
    }

    fn cell(&self, x: i64, y: i64) -> i8 {
        self.cells[(y * i64::from(self.width) + x) as usize]
    }

    /// Whether an occupied cell is within `margin`. Unknown and off the map count as occupied.
    /// The grid must be `valid`.
    pub fn obstacle(&self, p: Point, margin: f64) -> bool {
        let (dx, dy) = (p.x - self.x, p.y - self.y);
        let (sin, cos) = (self.yaw.sin(), self.yaw.cos());
        let gx = (cos * dx + sin * dy) / self.resolution;
        let gy = (-sin * dx + cos * dy) / self.resolution;
        let (width, height) = (i64::from(self.width), i64::from(self.height));
        if !(gx >= 0.0 && gy >= 0.0 && gx < width as f64 && gy < height as f64) {
            return true;
        }
        let (cx, cy) = (gx as i64, gy as i64);
        if self.cell(cx, cy) < 0 {
            return true;
        }
        let radius = ((margin / self.resolution).ceil() as i64).saturating_add(1);
        let range = |centre: i64, size: i64| {
            (centre - radius).max(0)..=centre.saturating_add(radius).min(size - 1)
        };
        // From a point to the nearest edge of cell `i`, in cells.
        let gap = |i: i64, g: f64| (i as f64 - g).max(0.0).max(g - (i + 1) as f64);
        range(cy, height).any(|iy| {
            range(cx, width).any(|ix| {
                self.cell(ix, iy) >= 65
                    && gap(ix, gx).hypot(gap(iy, gy)) * self.resolution <= margin
            })
        })
    }
}

/// As in `LidarTrack.msg`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum Label {
    #[default]
    Unchecked = 0,
    Enemy = 1,
    CheckedEmpty = 2,
}

#[derive(Clone, Debug, Default)]
pub struct Track {
    pub id: u32,
    pub position: Point,
    pub velocity: Point,
    /// s
    pub stamp: f64,
    pub last_return: f64,
    pub width: f64,
    label_until: f64,
    looking_since: Option<f64>,
    pub hits: u32,
    pub label: Label,
}

impl Track {
    fn predict(&self, stamp: f64) -> Point {
        let dt = (stamp - self.stamp).clamp(0.0, COAST_S);
        Point {
            x: self.position.x + self.velocity.x * dt,
            y: self.position.y + self.velocity.y * dt,
        }
    }

    /// A checked track outlives `KEEP_S`: found again under a new id, it would be looked at again.
    fn gone(&self, stamp: f64) -> bool {
        stamp - self.last_return > KEEP_S
            && !(self.label == Label::CheckedEmpty && stamp <= self.label_until)
    }

    fn expire_check(&mut self, stamp: f64) {
        if self.label == Label::CheckedEmpty && stamp > self.label_until {
            self.label = Label::Unchecked;
            self.looking_since = None;
        }
    }
}

/// m
pub const DEFAULT_MARGIN: f64 = 0.25;
const MIN_WIDTH: f64 = 0.10;
const MAX_WIDTH: f64 = 0.45;
const CLUSTER_GAP: f64 = 0.18;
const ASSOCIATION: f64 = 0.65;
const MIN_SEPARATION: f64 = 0.4;
const LOOK_RANGE: f64 = 8.0;
/// Must outlast a look, while our own blind sector hides the track.
const KEEP_S: f64 = 4.0;
const COAST_S: f64 = 0.5;
/// Under half the 89 ms lidar period. Over a tiny step, position noise reads as a huge speed.
const MIN_STEP_S: f64 = 0.04;
/// A stamp this far behind the last sweep is a restarted clock, less is only out of order.
const RESTART_S: f64 = 0.5;
const LOOK_S: f64 = 0.6;
const MAX_VIEW_GAP_S: f64 = 0.25;
const CHECKED_KEEP_S: f64 = 10.0;
/// rad
const LOOK_HALF_ANGLE: f64 = 0.35;

struct Candidate {
    center: Point,
    width: f64,
    points: usize,
}

impl Candidate {
    /// `None` unless the cluster is as wide as a robot.
    fn new(points: &[Point]) -> Option<Self> {
        if points.len() < 2 {
            return None;
        }
        let extent = |axis: fn(&Point) -> f64| {
            let (low, high) = points
                .iter()
                .map(axis)
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), v| {
                    (low.min(v), high.max(v))
                });
            high - low
        };
        // Cheap, and spares long walls the pairwise width below.
        if extent(|p| p.x).max(extent(|p| p.y)) > MAX_WIDTH {
            return None;
        }
        let (mut center, mut width) = (Point::default(), 0f64);
        for a in points {
            center.x += a.x;
            center.y += a.y;
            for b in points {
                width = width.max(a.distance(*b));
            }
        }
        if !(MIN_WIDTH..=MAX_WIDTH).contains(&width) {
            return None;
        }
        center.x /= points.len() as f64;
        center.y /= points.len() as f64;
        Some(Self {
            center,
            width,
            points: points.len(),
        })
    }
}

#[derive(Clone, Debug)]
pub struct Tracker {
    margin: f64,
    tracks: Vec<Track>,
    next_id: u32,
    last_stamp: f64,
    last_view: f64,
}

impl Tracker {
    /// `margin` (m) is how close to an occupied cell a return is ignored.
    pub fn new(margin: f64) -> Self {
        Self {
            margin,
            tracks: Vec::new(),
            next_id: 1,
            last_stamp: -1.0,
            last_view: -1.0,
        }
    }

    pub fn clear(&mut self) {
        self.tracks.clear();
        self.last_stamp = -1.0;
        self.last_view = -1.0;
    }

    fn restarted(&self, stamp: f64) -> bool {
        stamp < self.last_stamp - RESTART_S
    }

    /// One sweep's returns in map coordinates, in angular order.
    pub fn update(&mut self, stamp: f64, rays: &[Option<Point>], map: &Grid) -> Vec<Track> {
        if !map.valid() || !stamp.is_finite() {
            self.clear();
            return Vec::new();
        }
        if self.restarted(stamp) {
            self.clear();
        }
        if stamp - self.last_stamp < MIN_STEP_S {
            return self.snapshot(stamp);
        }
        self.last_stamp = stamp;
        self.tracks.retain(|track| !track.gone(stamp));

        let clusters = self.clusters(rays, map);
        let mut candidates: Vec<Candidate> = clusters
            .iter()
            .filter_map(|points| Candidate::new(points))
            .collect();
        candidates.sort_by_key(|candidate| std::cmp::Reverse(candidate.points));
        let mut kept: Vec<Point> = Vec::new();
        let mut used = vec![false; self.tracks.len()];
        for candidate in candidates {
            let fragment = kept
                .iter()
                .any(|k| k.distance(candidate.center) < MIN_SEPARATION);
            if fragment {
                continue;
            }
            kept.push(candidate.center);
            self.associate(stamp, &candidate, &mut used);
        }
        self.snapshot(stamp)
    }

    fn clusters(&self, rays: &[Option<Point>], map: &Grid) -> Vec<Vec<Point>> {
        let mut clusters: Vec<Vec<Point>> = Vec::new();
        let mut cluster: Vec<Point> = Vec::new();
        for ray in rays {
            let clear = ray
                .filter(|p| p.x.is_finite() && p.y.is_finite() && !map.obstacle(*p, self.margin));
            let joins = match (clear, cluster.last()) {
                (Some(p), Some(last)) => last.distance(p) <= CLUSTER_GAP,
                _ => false,
            };
            if !joins && !cluster.is_empty() {
                clusters.push(std::mem::take(&mut cluster));
            }
            cluster.extend(clear);
        }
        if !cluster.is_empty() {
            clusters.push(cluster);
        }

        // A robot across the seam of the sweep is one cluster.
        if let ([first, .., last], [Some(first_ray), .., Some(last_ray)]) =
            (clusters.as_slice(), rays)
        {
            let (start, end) = (first[0], last[last.len() - 1]);
            if end.distance(start) <= CLUSTER_GAP
                && first_ray.distance(start) < 1e-6
                && last_ray.distance(end) < 1e-6
            {
                let first = clusters.remove(0);
                if let Some(last) = clusters.last_mut() {
                    last.extend(first);
                }
            }
        }
        clusters
    }

    fn associate(&mut self, stamp: f64, candidate: &Candidate, used: &mut Vec<bool>) {
        let center = candidate.center;
        let mut best = None;
        let mut closest = ASSOCIATION;
        for (i, track) in self.tracks.iter().enumerate() {
            let d = center.distance(track.predict(stamp));
            if !used[i] && d < closest {
                closest = d;
                best = Some(i);
            }
        }
        let Some(best) = best else {
            self.tracks.push(Track {
                id: self.next_id,
                position: center,
                width: candidate.width,
                stamp,
                last_return: stamp,
                hits: 1,
                ..Track::default()
            });
            self.next_id = self.next_id.wrapping_add(1);
            used.push(true);
            return;
        };
        let track = &mut self.tracks[best];
        let predicted = track.predict(stamp);
        let dt = stamp - track.stamp;
        if dt > COAST_S {
            track.velocity = Point::default();
        }
        track.velocity.x += 0.2 * (center.x - predicted.x) / dt;
        track.velocity.y += 0.2 * (center.y - predicted.y) / dt;
        track.position = Point {
            x: predicted.x + 0.7 * (center.x - predicted.x),
            y: predicted.y + 0.7 * (center.y - predicted.y),
        };
        track.stamp = stamp;
        track.last_return = stamp;
        track.width = candidate.width;
        track.hits = track.hits.wrapping_add(1);
        used[best] = true;
    }

    /// Every live track, predicted to `stamp`.
    pub fn snapshot(&self, stamp: f64) -> Vec<Track> {
        if self.restarted(stamp) {
            return Vec::new();
        }
        let live = self.tracks.iter().filter(|track| !track.gone(stamp));
        live.map(|track| {
            let mut out = track.clone();
            out.position = track.predict(stamp);
            if stamp - track.stamp > COAST_S {
                out.velocity = Point::default();
            }
            out.stamp = stamp;
            out.expire_check(stamp);
            out
        })
        .collect()
    }

    /// Labels the tracks from what the camera at `origin`, `yaw` saw.
    pub fn camera(
        &mut self,
        stamp: f64,
        origin: Point,
        yaw: f64,
        enemy: Option<Point>,
        camera_active: bool,
    ) {
        if self.restarted(stamp) {
            self.clear();
            return;
        }
        if stamp < self.last_view || stamp - self.last_view > MAX_VIEW_GAP_S {
            for track in &mut self.tracks {
                track.looking_since = None;
            }
        }
        self.last_view = stamp;
        let mut matched = None;
        let mut nearest = ASSOCIATION;
        if let Some(enemy) = enemy {
            for (i, track) in self.tracks.iter().enumerate() {
                let d = track.predict(stamp).distance(enemy);
                if d < nearest {
                    nearest = d;
                    matched = Some(i);
                }
            }
        }
        for (i, track) in self.tracks.iter_mut().enumerate() {
            track.expire_check(stamp);
            if Some(i) == matched {
                track.label = Label::Enemy;
                track.looking_since = None;
                continue;
            }
            // While a target is assigned, a second enemy in view is not reported.
            let p = track.predict(stamp);
            let bearing = (p.y - origin.y).atan2(p.x - origin.x) - yaw;
            let looking = camera_active
                && enemy.is_none()
                && p.distance(origin) <= LOOK_RANGE
                && wrap(bearing).abs() < LOOK_HALF_ANGLE;
            if !looking {
                track.looking_since = None;
                continue;
            }
            let since = *track.looking_since.get_or_insert(stamp);
            if track.label != Label::CheckedEmpty && stamp - since >= LOOK_S {
                track.label = Label::CheckedEmpty;
                track.label_until = stamp + CHECKED_KEEP_S;
            }
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Look {
    used: f64,
    last: f64,
    skip_until: f64,
}

/// Chooses the track to look at next, one unfinished look at a time.
#[derive(Clone, Debug, Default)]
pub struct LookPicker {
    current: Option<u32>,
    looks: BTreeMap<u32, Look>,
    last_now: f64,
    paused: bool,
}

impl LookPicker {
    /// The time until the next `pick` does not count against the current look.
    pub fn pause(&mut self) {
        self.paused = true;
    }

    pub fn reset(&mut self) {
        self.current = None;
        self.looks.clear();
    }

    fn look(&mut self, id: u32) -> &mut Look {
        self.looks.entry(id).or_insert(Look {
            used: 0.0,
            last: 0.0,
            skip_until: -1.0,
        })
    }

    pub fn pick(
        &mut self,
        tracks: &[Track],
        from: Point,
        now: f64,
        max_look_s: f64,
    ) -> Option<Track> {
        /// One or two sweeps can be a localization glitch.
        const MIN_HITS: u32 = 3;
        const MOVING_MPS: f64 = 0.3;
        /// m
        const RANGE_HYSTERESIS: f64 = 0.5;
        if now < self.last_now {
            self.reset();
        }
        let elapsed = if self.paused {
            0.0
        } else {
            now - self.last_now
        };
        self.last_now = now;
        self.paused = false;
        self.looks
            .retain(|_, look| now <= look.skip_until || now - look.last <= CHECKED_KEEP_S);
        if let Some(id) = self.current {
            let look = self.look(id);
            look.used += elapsed;
            look.last = now;
            if look.used > max_look_s {
                *look = Look {
                    used: 0.0,
                    last: now,
                    skip_until: now + CHECKED_KEEP_S,
                };
                self.current = None;
            }
        }

        let mut best: Option<((u8, f64), &Track)> = None;
        let mut current = None;
        for track in tracks {
            let range = track.position.distance(from);
            let look = self.looks.get(&track.id);
            let reach = LOOK_RANGE + look.map_or(0.0, |_| RANGE_HYSTERESIS);
            if track.label == Label::CheckedEmpty
                || track.hits < MIN_HITS
                || range > reach
                || look.is_some_and(|look| now <= look.skip_until)
            {
                continue;
            }
            let moving = track.velocity.x.hypot(track.velocity.y) >= MOVING_MPS;
            let class = match track.label {
                Label::Enemy => 0,
                _ if moving => 1,
                _ => 2,
            };
            let rank = (class, range);
            if best.is_none_or(|(best_rank, _)| rank < best_rank) {
                best = Some((rank, track));
            }
            if self.current == Some(track.id) {
                current = Some(track);
            }
        }
        let best = best.map(|(_, track)| match current {
            Some(current) if current.label == Label::Enemy || track.label != Label::Enemy => {
                current
            }
            _ => track,
        });
        self.current = best.map(|track| track.id);
        let best = best?;
        self.look(best.id).last = now;
        Some(best.clone())
    }
}

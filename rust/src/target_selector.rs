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

use std::collections::BTreeSet;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Point3 {
    fn distance(self, other: Self) -> f64 {
        let (dx, dy, dz) = (self.x - other.x, self.y - other.y, self.z - other.z);
        (dx * dx + dy * dy + dz * dz).sqrt()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Team {
    Red,
    Blue,
}

pub fn team_from_ref_sys(robot_id: u8, is_on_blue_team: bool) -> Option<Team> {
    match (robot_id, is_on_blue_team) {
        (0, _) => None,
        (_, true) => Some(Team::Blue),
        (_, false) => Some(Team::Red),
    }
}

pub fn is_excluded_by_team(class_id: i32, own: Option<Team>) -> bool {
    match own {
        None => false,
        Some(Team::Blue) => (0..=3).contains(&class_id),
        Some(Team::Red) => (4..=7).contains(&class_id),
    }
}

/// 1 on the camera's boresight, falling to 0 at `max_angle_rad`.
#[allow(clippy::manual_clamp)] // `clamp` would keep a NaN, which then outranks every panel.
pub fn centrality(p: Point3, max_angle_rad: f64) -> f64 {
    if p.x <= 0.0 || max_angle_rad <= 0.0 {
        return 0.0;
    }
    let angle = p.y.hypot(p.z).atan2(p.x);
    (1.0 - angle / max_angle_rad).min(1.0).max(0.0)
}

pub struct Scoring {
    /// Gates on raw confidence only.
    pub min_score: f64,
    pub center_weight: f64,
    pub priority_class_bonus: f64,
    pub priority_class_ids: BTreeSet<i32>,
}

impl Scoring {
    pub fn score(&self, confidence: f64, centrality: f64, class_id: i32) -> f64 {
        let score = confidence + self.center_weight * centrality;
        if self.priority_class_ids.contains(&class_id) {
            score + self.priority_class_bonus
        } else {
            score
        }
    }

    pub fn eligible(&self, confidence: f64, class_id: i32, own: Option<Team>) -> bool {
        !is_excluded_by_team(class_id, own) && confidence >= self.min_score
    }
}

/// Single linkage: indices of panels within `radius_m` of any other in the group.
pub fn group_panels(panels: &[Point3], radius_m: f64) -> Vec<Vec<usize>> {
    fn root(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    let n = panels.len();
    let mut parent: Vec<usize> = (0..n).collect();
    for i in 0..n {
        for j in i + 1..n {
            if panels[i].distance(panels[j]) <= radius_m {
                let (ri, rj) = (root(&mut parent, i), root(&mut parent, j));
                parent[ri] = rj;
            }
        }
    }
    let mut clusters: Vec<Vec<usize>> = Vec::new();
    let mut slot = vec![None; n];
    for i in 0..n {
        let r = root(&mut parent, i);
        let k = *slot[r].get_or_insert_with(|| {
            clusters.push(Vec::new());
            clusters.len() - 1
        });
        clusters[k].push(i);
    }
    clusters
}

pub fn cluster_centroid(panels: &[Point3], indices: &[usize]) -> Point3 {
    let n = indices.len() as f64;
    let mean =
        |axis: fn(&Point3) -> f64| indices.iter().map(|&i| axis(&panels[i])).sum::<f64>() / n;
    Point3 {
        x: mean(|p| p.x),
        y: mean(|p| p.y),
        z: mean(|p| p.z),
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Cluster {
    /// A panel index, so it means nothing in the next frame.
    pub key: usize,
    pub centroid: Point3,
    pub score: f64,
}

/// Keeps one robot selected until another clearly beats it for several frames in a row.
pub struct RobotHysteresis {
    switch_margin: f64,
    switch_hold_frames: i64,
    gate_radius_m: f64,
    track_id: u32,
    incumbent: Option<Point3>,
    challenger: Option<Point3>,
    challenge_streak: i64,
}

fn nearest(clusters: &[Cluster], point: Point3) -> usize {
    let mut best = 0;
    for i in 1..clusters.len() {
        if clusters[i].centroid.distance(point) < clusters[best].centroid.distance(point) {
            best = i;
        }
    }
    best
}

impl RobotHysteresis {
    pub fn new(switch_margin: f64, switch_hold_frames: i64) -> Self {
        Self {
            switch_margin,
            switch_hold_frames,
            gate_radius_m: 1.0,
            track_id: 0,
            incumbent: None,
            challenger: None,
            challenge_streak: 0,
        }
    }

    /// 0 until a robot has been selected.
    pub fn track_id(&self) -> u32 {
        self.track_id
    }

    /// The selected cluster's key.
    pub fn update(&mut self, clusters: &[Cluster]) -> Option<usize> {
        if clusters.is_empty() {
            self.drop_challenger(); // its frames must be consecutive
            return None;
        }
        let mut best = 0;
        for i in 1..clusters.len() {
            if clusters[i].score > clusters[best].score {
                best = i;
            }
        }
        let winner = clusters[best];
        let Some(incumbent) = self.incumbent else {
            return Some(self.acquire(winner));
        };
        let held = nearest(clusters, incumbent);
        let current = clusters[held];
        if current.centroid.distance(incumbent) > self.gate_radius_m {
            return Some(self.acquire(winner));
        }
        if best != held
            && winner.score > current.score
            && winner.score >= current.score + self.switch_margin
        {
            // Keys change every frame, so the challenger is followed by position.
            let same = self.challenger.is_some_and(|challenger| {
                nearest(clusters, challenger) == best
                    && winner.centroid.distance(challenger) <= self.gate_radius_m
            });
            self.challenge_streak = if same { self.challenge_streak + 1 } else { 1 };
            self.challenger = Some(winner.centroid);
            if self.challenge_streak >= self.switch_hold_frames {
                return Some(self.acquire(winner));
            }
        } else {
            self.drop_challenger();
        }
        self.incumbent = Some(current.centroid);
        Some(current.key)
    }

    fn acquire(&mut self, cluster: Cluster) -> usize {
        self.track_id += 1;
        self.drop_challenger();
        self.incumbent = Some(cluster.centroid);
        cluster.key
    }

    fn drop_challenger(&mut self) {
        self.challenge_streak = 0;
        self.challenger = None;
    }
}

#[cfg(test)]
mod tests;

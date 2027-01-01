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

use std::f64::consts::FRAC_PI_4;

use super::*;

const MAX45: f64 = FRAC_PI_4;
const A: usize = 1;
const B: usize = 2;
const C: usize = 3;

fn at(x: f64, y: f64) -> Point3 {
    Point3 { x, y, z: 0.0 }
}

fn cluster(key: usize, y: f64, score: f64) -> Cluster {
    Cluster {
        key,
        centroid: at(2.0, y),
        score,
    }
}

fn scoring(min_score: f64, center_weight: f64) -> Scoring {
    Scoring {
        min_score,
        center_weight,
        priority_class_bonus: 0.5,
        priority_class_ids: [2, 6].into(),
    }
}

#[test]
fn team_is_unknown_without_a_robot_id_even_if_the_blue_bit_reads_red() {
    assert_eq!(team_from_ref_sys(0, false), None);
    assert_eq!(team_from_ref_sys(0, true), None);
    assert_eq!(team_from_ref_sys(7, true), Some(Team::Blue));
    assert_eq!(team_from_ref_sys(7, false), Some(Team::Red));
}

#[test]
fn own_team_is_excluded_and_unknown_passes_everything() {
    for class_id in 0..8 {
        assert!(!is_excluded_by_team(class_id, None));
        assert_eq!(
            is_excluded_by_team(class_id, Some(Team::Blue)),
            class_id < 4
        );
        assert_eq!(
            is_excluded_by_team(class_id, Some(Team::Red)),
            class_id >= 4
        );
    }
}

#[test]
fn centrality_falls_from_boresight_to_the_maximum_angle() {
    assert_eq!(centrality(at(2.0, 0.0), MAX45), 1.0);
    assert_eq!(centrality(at(-1.0, 0.0), MAX45), 0.0);
    assert_eq!(centrality(at(0.0, 0.0), MAX45), 0.0);
    assert!(centrality(at(1.0, MAX45.tan()), MAX45).abs() < 1e-9);
    assert_eq!(centrality(at(1.0, (MAX45 * 2.0).tan()), MAX45), 0.0);
    assert_eq!(centrality(at(1.0, f64::NAN), MAX45), 1.0);
    let (near, far) = (
        centrality(at(2.0, 0.2), MAX45),
        centrality(at(2.0, 1.0), MAX45),
    );
    assert!(0.0 < far && far < near && near < 1.0);
}

#[test]
fn score_is_additive_and_the_bonus_is_for_listed_classes() {
    let s = scoring(0.0, 1.0);
    let base = s.score(0.8, 0.5, 0);
    assert_eq!(base, 0.8 + 0.5);
    assert_eq!(s.score(0.8, 0.5, 2), base + 0.5);
    assert_eq!(s.score(0.5, 0.5, 3), 1.0);
    let weighted = scoring(0.0, 0.3);
    assert_eq!(weighted.score(0.8, 0.5, 0), 0.8 + 0.3 * 0.5);
    assert_eq!(weighted.score(0.8, 0.5, 2), 0.8 + 0.3 * 0.5 + 0.5);
    assert_eq!(scoring(0.0, 0.0).score(0.8, 0.5, 0), 0.8);
}

#[test]
fn min_score_gates_on_raw_confidence_and_team_exclusion_always_applies() {
    let s = scoring(0.5, 1.0);
    assert!(!s.eligible(0.1, 2, None));
    assert!(s.eligible(0.6, 2, None));
    assert!(!scoring(0.0, 1.0).eligible(0.99, 1, Some(Team::Blue)));
    assert!(scoring(0.0, 1.0).eligible(0.99, 5, Some(Team::Blue)));
}

#[test]
fn one_robots_four_panels_make_one_cluster() {
    let panels = [at(2.0, 0.0), at(1.7, 0.24), at(1.4, 0.0), at(1.7, -0.24)];
    assert_eq!(group_panels(&panels, 0.4), [[0, 1, 2, 3]]);
}

#[test]
fn panels_link_at_exactly_the_radius_and_not_beyond() {
    assert_eq!(group_panels(&[at(2.0, 0.0), at(2.0, 3.0)], 0.4).len(), 2);
    // 3-4-5 scaled by 0.08 is exactly 0.4 in binary, so this pins the <= comparison.
    assert_eq!(group_panels(&[at(0.0, 0.0), at(0.24, 0.32)], 0.4).len(), 1);
    assert_eq!(group_panels(&[at(0.0, 0.0), at(0.25, 0.33)], 0.4).len(), 2);
}

#[test]
fn two_robots_with_close_nearest_panels_merge() {
    // Known cost of single linkage: two robots 0.3 m apart merge.
    let close = [at(2.0, 0.0), at(1.7, 0.24), at(2.3, 0.0), at(2.6, 0.24)];
    assert_eq!(group_panels(&close, 0.4), [[0, 1, 2, 3]]);
    let apart = [at(2.0, 0.0), at(1.7, 0.24), at(2.5, 0.0), at(2.8, 0.24)];
    assert_eq!(group_panels(&apart, 0.4), [[0, 1], [2, 3]]);
}

#[test]
fn centroid_is_the_mean_position() {
    let panels = [at(0.0, 0.0), at(2.0, 0.0), at(9.0, 9.0)];
    assert_eq!(cluster_centroid(&panels, &[0, 1]), at(1.0, 0.0));
}

#[test]
fn acquires_immediately_with_no_incumbent() {
    let mut h = RobotHysteresis::new(0.3, 3);
    assert_eq!(h.update(&[]), None);
    assert_eq!(h.track_id(), 0);
    assert_eq!(h.update(&[cluster(A, 0.0, 1.0)]), Some(A));
    assert_eq!(h.track_id(), 1);
}

#[test]
fn holds_incumbent_below_switch_margin() {
    let mut h = RobotHysteresis::new(0.3, 2);
    h.update(&[cluster(A, 0.0, 1.0)]);
    for _ in 0..5 {
        let winner = h.update(&[cluster(A, 0.0, 1.0), cluster(B, 5.0, 1.1)]);
        assert_eq!(winner, Some(A));
    }
    assert_eq!(h.track_id(), 1);
}

#[test]
fn switches_after_a_sustained_stronger_challenger() {
    let mut h = RobotHysteresis::new(0.3, 3);
    h.update(&[cluster(A, 0.0, 1.0)]);
    let frame = [cluster(A, 0.0, 1.0), cluster(B, 5.0, 2.0)];
    assert_eq!(
        [0; 3].map(|_| h.update(&frame)),
        [Some(A), Some(A), Some(B)]
    );
    assert_eq!(h.track_id(), 2);
}

#[test]
fn streak_resets_when_the_margin_lapses() {
    let mut h = RobotHysteresis::new(0.3, 3);
    h.update(&[cluster(A, 0.0, 1.0)]);
    let mut frame = |score| h.update(&[cluster(A, 0.0, 1.0), cluster(B, 5.0, score)]);
    for score in [2.0, 1.1, 2.0, 2.0] {
        assert_eq!(frame(score), Some(A));
    }
    assert_eq!(frame(2.0), Some(B));
    assert_eq!(h.track_id(), 2);
}

#[test]
fn alternating_challengers_never_switch() {
    for separation in [5.0, 0.8] {
        let mut h = RobotHysteresis::new(0.3, 5);
        h.update(&[cluster(A, 0.0, 1.0)]);
        for i in 0..20 {
            let (b, c) = if i % 2 == 0 { (2.0, 1.5) } else { (1.5, 2.0) };
            let winner = h.update(&[
                cluster(A, 0.0, 1.0),
                cluster(B, 5.0, b),
                cluster(C, 5.0 + separation, c),
            ]);
            assert_eq!(winner, Some(A));
        }
        assert_eq!(h.track_id(), 1);
    }
}

#[test]
fn steady_moving_challenger_switches_once_while_keys_change() {
    let mut h = RobotHysteresis::new(0.3, 5);
    h.update(&[cluster(A, 0.0, 1.0)]);
    for i in 0..12 {
        let key = if i % 2 == 0 { B } else { C };
        let winner = h.update(&[
            cluster(A, 0.0, 1.0),
            cluster(key, 5.0 + 0.1 * f64::from(i), 2.0),
        ]);
        assert_eq!(winner, Some(if i < 4 { A } else { key }), "{i}");
    }
    assert_eq!(h.track_id(), 2);
}

#[test]
fn challenger_disappearing_restarts_its_count() {
    let (incumbent, challenger) = (cluster(A, 0.0, 1.0), cluster(B, 5.0, 2.0));
    let both = [incumbent, challenger];
    for gap in [&[incumbent][..], &[]] {
        let mut h = RobotHysteresis::new(0.3, 3);
        h.update(&[incumbent]);
        h.update(&both);
        h.update(&both);
        h.update(gap);
        h.update(&both);
        assert_eq!(h.update(&both), Some(A));
        assert_eq!(h.track_id(), 1);
        assert_eq!(h.update(&both), Some(B));
        assert_eq!(h.track_id(), 2);
    }
}

#[test]
fn reacquires_when_the_incumbent_is_lost() {
    let mut h = RobotHysteresis::new(0.3, 3);
    h.update(&[cluster(A, 0.0, 1.0)]);
    assert_eq!(h.update(&[cluster(C, 10.0, 0.5)]), Some(C));
    assert_eq!(h.track_id(), 2);
}

#[test]
fn missed_frames_preserve_robot_identity_within_the_gate() {
    let mut h = RobotHysteresis::new(0.3, 3);
    h.update(&[cluster(A, 0.0, 0.8)]);
    for _ in 0..5 {
        assert_eq!(h.update(&[]), None);
        assert_eq!(h.track_id(), 1);
    }
    assert_eq!(h.update(&[cluster(B, 0.2, 0.8)]), Some(B));
    assert_eq!(h.track_id(), 1);
}

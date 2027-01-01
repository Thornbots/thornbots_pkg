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

use std::f64::consts::{FRAC_PI_2, PI};

use super::*;

fn point(x: f64, y: f64) -> Point {
    Point { x, y }
}

fn field() -> Grid {
    Grid {
        width: 100,
        height: 100,
        resolution: 0.1,
        cells: vec![0; 10000],
        ..Grid::default()
    }
}

fn tracker() -> Tracker {
    Tracker::new(DEFAULT_MARGIN)
}

fn head(x: f64) -> Vec<Option<Point>> {
    let y = 2.0;
    vec![
        Some(point(x, y - 0.1)),
        Some(point(x, y)),
        Some(point(x, y + 0.1)),
        None,
    ]
}

fn two_heads() -> Vec<Option<Point>> {
    [head(3.0), head(4.0)].concat()
}

const CAMERA: Point = Point { x: 0.0, y: 2.0 };

fn look(tracker: &mut Tracker, from: f64, to: f64, camera_active: bool) {
    let times = (0..)
        .map(|i| from + f64::from(i) * 0.1)
        .take_while(|t| *t < to + 0.01);
    for t in times {
        tracker.camera(t, CAMERA, 0.0, None, camera_active);
    }
}

fn label(tracker: &Tracker, stamp: f64) -> Label {
    tracker.snapshot(stamp)[0].label
}

#[track_caller]
fn assert_near(a: f64, b: f64, tolerance: f64) {
    assert!(
        (a - b).abs() <= tolerance,
        "{a} is not within {tolerance} of {b}"
    );
}

#[test]
fn map_and_cell_extent() {
    let mut map = field();
    map.cells[20 * 100 + 20] = 100;
    assert!(map.obstacle(point(2.34, 2.05), 0.25));
    assert!(!map.obstacle(point(2.36, 2.05), 0.25));
    map.yaw = FRAC_PI_2;
    map.x = 5.0;
    assert!(map.obstacle(point(2.95, 2.34), 0.25));
    assert!(map.obstacle(point(11.0, 11.0), 0.25));
    assert!(tracker()
        .update(0.0, &head(3.0), &Grid::default())
        .is_empty());
    map.yaw = f64::NAN; // an all-zero origin quaternion
    assert!(!map.valid());
}

#[test]
fn margin_rejects_near_wall_but_keeps_robot() {
    let mut map = field();
    for y in 0..100 {
        map.cells[y * 100 + 20] = 100;
    }
    assert!(tracker().update(0.0, &head(2.3), &map).is_empty());
    assert_eq!(tracker().update(0.0, &head(2.5), &map).len(), 1);
    assert!(Tracker::new(0.4).update(0.0, &head(2.49), &map).is_empty());
}

#[test]
fn velocity_dropouts_and_expiry() {
    let (mut tracker, map) = (tracker(), field());
    let mut id = 0;
    for i in 0..30 {
        let t = f64::from(i);
        let tracks = tracker.update(t * 0.1, &head(3.0 + t * 0.05), &map);
        assert_eq!(tracks.len(), 1);
        if i == 0 {
            id = tracks[0].id;
        }
        assert_eq!(tracks[0].hits, i + 1);
        assert_eq!(tracks[0].id, id);
        if i == 29 {
            assert_near(tracks[0].velocity.x, 0.5, 0.02);
        }
    }
    let tracks = tracker.update(3.3, &[], &map);
    assert_eq!(tracks.len(), 1);
    assert_near(tracks[0].position.x, 4.65, 0.03);
    let tracks = tracker.update(3.9, &[], &map);
    assert_eq!(tracks.len(), 1);
    assert_near(tracks[0].position.x, 4.70, 0.03);
    assert_eq!(tracks[0].velocity.x, 0.0);
    assert_near(tracks[0].last_return, 2.9, 1e-15);
    assert_eq!(tracker.snapshot(6.8).len(), 1);
    assert!(tracker.snapshot(7.0).is_empty());
    assert!(tracker.update(7.0, &[], &map).is_empty());
}

#[test]
fn a_completed_look_checks_a_track_and_the_check_expires() {
    let (mut tracker, map) = (tracker(), field());
    for i in 0..=110 {
        let t = f64::from(i) * 0.1;
        tracker.update(t, &head(3.0), &map);
        tracker.camera(t, CAMERA, if i <= 7 { 0.3 } else { PI }, None, true);
        let label = label(&tracker, t);
        if i <= 5 || i >= 108 {
            assert_eq!(label, Label::Unchecked, "{t}");
        }
        if (7..=105).contains(&i) {
            assert_eq!(label, Label::CheckedEmpty, "{t}");
        }
    }
}

#[test]
fn a_look_through_the_blind_sector_still_checks_the_track() {
    let (mut tracker, map) = (tracker(), field());
    tracker.update(0.0, &head(3.0), &map);
    for i in 1..=38 {
        let i = f64::from(i);
        tracker.update(i * 0.1, &[], &map);
        tracker.camera(i * 0.1, CAMERA, (-1.66 + i * 0.05).min(0.0), None, true);
    }
    assert_eq!(tracker.snapshot(3.8).len(), 1);
    assert_eq!(label(&tracker, 3.8), Label::CheckedEmpty);
}

#[test]
fn a_check_outlives_the_blind_sector_on_the_way_back() {
    let (mut tracker, map) = (tracker(), field());
    let id = tracker.update(0.0, &head(3.0), &map)[0].id;
    look(&mut tracker, 0.0, 0.7, true);
    for i in 8..=60 {
        tracker.update(f64::from(i) * 0.1, &[], &map);
    }
    let tracks = tracker.update(6.1, &head(3.0), &map);
    assert_eq!(tracks.len(), 1);
    assert_eq!(tracks[0].id, id);
    assert_eq!(tracks[0].label, Label::CheckedEmpty);
    assert_eq!(tracker.snapshot(10.6).len(), 1);
    assert!(tracker.snapshot(10.8).is_empty());
}

#[test]
fn a_look_needs_bearing_and_range() {
    let map = field();
    let (mut aside, mut far) = (tracker(), tracker());
    for i in 0..10 {
        let t = f64::from(i) * 0.1;
        aside.update(t, &head(3.0), &map);
        aside.camera(t, CAMERA, 0.4, None, true);
        far.update(t, &head(9.0), &map);
        far.camera(t, CAMERA, 0.0, None, true);
    }
    assert_eq!(label(&aside, 0.9), Label::Unchecked);
    assert_eq!(label(&far, 0.9), Label::Unchecked);
}

#[test]
fn enemy_label_lasts_until_a_look_finds_none() {
    let (mut tracker, map) = (tracker(), field());
    tracker.update(0.0, &head(3.0), &map);
    tracker.camera(0.0, CAMERA, 0.0, Some(point(3.1, 2.0)), true);
    for i in 1..=80 {
        let t = f64::from(i) * 0.1;
        tracker.update(t, &head(3.0), &map);
        tracker.camera(t, CAMERA, PI, None, true);
    }
    assert_eq!(label(&tracker, 8.0), Label::Enemy);
    look(&mut tracker, 8.1, 8.8, true);
    assert_eq!(label(&tracker, 8.8), Label::CheckedEmpty);
}

#[test]
fn an_assigned_target_does_not_mark_its_neighbours_empty() {
    let (mut tracker, map) = (tracker(), field());
    for i in 0..20 {
        let t = f64::from(i) * 0.1;
        tracker.update(t, &two_heads(), &map);
        tracker.camera(t, CAMERA, 0.0, Some(point(3.0, 2.0)), true);
    }
    let tracks = tracker.snapshot(1.9);
    assert_eq!(tracks.len(), 2);
    assert_eq!(tracks[0].label, Label::Enemy);
    assert_eq!(tracks[1].label, Label::Unchecked);
}

#[test]
fn only_an_unbroken_look_checks_a_track() {
    let (mut tracker, map) = (tracker(), field());
    tracker.update(0.0, &head(3.0), &map);
    tracker.camera(0.0, CAMERA, 0.0, None, true);
    tracker.camera(0.7, CAMERA, 0.0, None, true);
    assert_eq!(label(&tracker, 0.7), Label::Unchecked);
    look(&mut tracker, 0.8, 1.2, true);
    look(&mut tracker, 1.6, 2.0, true);
    assert_eq!(label(&tracker, 2.0), Label::Unchecked);
    look(&mut tracker, 2.1, 2.3, true);
    assert_eq!(label(&tracker, 2.3), Label::CheckedEmpty);
}

#[test]
fn a_restarted_clock_drops_tracks_even_without_a_new_sweep() {
    let map = field();
    let moving = || {
        let mut tracker = tracker();
        for i in 0..30 {
            let i = f64::from(i);
            tracker.update(100.0 + i * 0.1, &head(3.0 + i * 0.05), &map);
        }
        tracker
    };
    assert!(moving().snapshot(1.0).is_empty());
    let mut tracker = moving();
    tracker.camera(1.0, CAMERA, 0.0, None, true);
    assert!(tracker.snapshot(102.9).is_empty());
    let tracks = moving().update(102.8985, &head(4.45), &map);
    assert_eq!(tracks.len(), 1);
    assert_eq!(tracks[0].hits, 30);
    assert_near(tracks[0].position.x, 4.45, 0.03);
}

#[test]
fn speed_from_before_a_gap_does_not_return() {
    let (mut tracker, map) = (tracker(), field());
    for i in 0..30 {
        let i = f64::from(i);
        tracker.update(i * 0.1, &head(3.0 + i * 0.05), &map);
    }
    let held = tracker.snapshot(4.9)[0].position;
    let tracks = tracker.update(4.9, &head(held.x), &map);
    assert_eq!(tracks.len(), 1);
    assert_eq!(tracks[0].hits, 31);
    assert_near(tracks[0].velocity.x, 0.0, 1e-9);
}

#[test]
fn a_backwards_clock_starts_new_tracks() {
    let (mut tracker, map) = (tracker(), field());
    assert_eq!(tracker.update(4.0, &head(3.0), &map)[0].id, 1);
    assert_ne!(tracker.update(0.0, &head(3.0), &map)[0].id, 1);
}

#[test]
fn nearly_equal_stamps_do_not_invent_speed() {
    let (mut tracker, map) = (tracker(), field());
    tracker.update(0.0, &head(3.0), &map);
    tracker.update(0.1, &head(3.0), &map);
    let mut tracks = tracker.update(0.101, &head(3.05), &map);
    assert_eq!(tracks.len(), 1);
    assert_eq!(tracks[0].velocity.x, 0.0);
    assert_eq!(tracks[0].hits, 2);
    for i in 2..=60 {
        tracks = tracker.update(0.1 + f64::from(i) * 0.001, &head(3.0), &map);
    }
    assert_eq!(tracks[0].hits, 3);
    assert!(tracks[0].velocity.x.abs() < 1e-9);
}

#[test]
fn noise_and_oversize_do_not_become_tracks() {
    let (mut tracker, map) = (tracker(), field());
    let speck = [Some(point(2.0, 2.0))];
    assert!(tracker.update(0.0, &speck, &map).is_empty());
    let wall: Vec<_> = (0..20)
        .map(|i| Some(point(3.0, 2.0 + f64::from(i) * 0.1)))
        .collect();
    assert!(tracker.update(1.0, &wall, &map).is_empty());
}

#[test]
fn two_objects_associate_only_once_and_seam_joins() {
    let (mut tracker, map) = (tracker(), field());
    assert_eq!(tracker.update(0.0, &two_heads(), &map).len(), 2);
    assert_eq!(tracker.update(0.1, &two_heads(), &map).len(), 2);
    let seam = [
        Some(point(3.0, 2.0)),
        Some(point(3.0, 2.1)),
        None,
        Some(point(3.0, 1.9)),
    ];
    assert_eq!(self::tracker().update(0.0, &seam, &map).len(), 1);
}

#[test]
fn fragments_of_one_robot_make_one_track() {
    let rays = [
        Some(point(3.0, 1.9)),
        Some(point(3.0, 2.0)),
        Some(point(3.0, 2.1)),
        None,
        Some(point(3.1, 2.3)),
        Some(point(3.1, 2.41)),
    ];
    let tracks = tracker().update(0.0, &rays, &field());
    assert_eq!(tracks.len(), 1);
    assert_near(tracks[0].position.y, 2.0, 1e-9);
}

#[test]
fn smeared_and_unknown_sweeps_are_rejected() {
    let still = |head: &[(f64, f64)]| sweep_is_still(head, 0.01, 0.09, 0.5);
    assert!(!sweep_is_still(&[], 0.0, 0.09, 0.5));
    assert!(still(&[(0.0, 0.0), (0.05, 0.01), (0.1, 0.02)]));
    assert!(!still(&[(0.0, 0.0), (0.05, 0.1), (0.1, 0.2)]));
    assert!(!still(&[(0.0, 0.0), (0.2, 0.0)]));
    assert!(!still(&[(0.05, 0.0), (0.1, 0.0)]));
    #[allow(clippy::approx_constant)]
    let across_pi = [(0.0, 3.14), (0.05, -3.14)];
    assert!(sweep_is_still(&across_pi, 0.0, 0.05, 0.5));
    let sweep = |angle: fn(i32) -> f64| -> Vec<(f64, f64)> {
        (0..=8).map(|k| (f64::from(k) * 0.0125, angle(k))).collect()
    };
    let steps = sweep(|k| 0.0125 * f64::from(k / 2));
    let swing = sweep(|k| 0.03 * f64::from(k.min(8 - k)));
    assert!(sweep_is_still(&steps, 0.0, 0.1, 0.75));
    assert!(!sweep_is_still(&swing, 0.0, 0.1, 0.75));
}

#[test]
fn missing_camera_activity_does_not_mark_empty() {
    let (mut tracker, map) = (tracker(), field());
    tracker.update(0.0, &head(3.0), &map);
    look(&mut tracker, 0.0, 1.0, false);
    assert_eq!(label(&tracker, 1.0), Label::Unchecked);
}

mod look_picker {
    use super::*;

    const HERE: Point = Point { x: 0.0, y: 0.0 };

    fn seen(id: u32, x: f64) -> Track {
        Track {
            id,
            position: point(x, 0.0),
            hits: 3,
            ..Track::default()
        }
    }

    fn labelled(id: u32, x: f64, label: Label) -> Track {
        Track {
            label,
            ..seen(id, x)
        }
    }

    fn moving(id: u32, x: f64, speed: f64) -> Track {
        Track {
            velocity: point(speed, 0.0),
            ..seen(id, x)
        }
    }

    fn pick(picker: &mut LookPicker, tracks: &[Track], now: f64) -> Option<u32> {
        picker.pick(tracks, HERE, now, 8.0).map(|track| track.id)
    }

    fn first(tracks: &[Track]) -> Option<u32> {
        pick(&mut LookPicker::default(), tracks, 0.0)
    }

    #[test]
    fn ranks_enemy_then_moving_then_nearest() {
        let (near, farther) = (seen(1, 1.0), seen(2, 2.0));
        let (moving, enemy) = (moving(3, 4.0, -0.5), labelled(4, 6.0, Label::Enemy));
        let pair = [farther, near.clone()];
        assert_eq!(first(&pair), Some(1));
        let from = LookPicker::default().pick(&pair, point(3.0, 0.0), 0.0, 8.0);
        assert_eq!(from.map(|track| track.id), Some(2));
        assert_eq!(first(&[near.clone(), moving.clone()]), Some(3));
        assert_eq!(first(&[near, moving, enemy]), Some(4));
    }

    #[test]
    fn skips_checked_new_and_distant_tracks() {
        let fresh = Track {
            hits: 2,
            ..seen(1, 1.0)
        };
        let checked = labelled(2, 2.0, Label::CheckedEmpty);
        assert_eq!(first(&[fresh, checked, seen(3, 8.1)]), None);
        assert_eq!(first(&[]), None);
    }

    #[test]
    fn finishes_a_look_before_moving_on() {
        let mut picker = LookPicker::default();
        let mut next = |tracks: &[Track]| pick(&mut picker, tracks, 0.0);
        assert_eq!(next(&[seen(1, 2.0)]), Some(1));
        assert_eq!(next(&[seen(1, 2.0), moving(2, 1.0, 1.0)]), Some(1));
        let checked = labelled(1, 2.0, Label::CheckedEmpty);
        assert_eq!(next(&[checked, seen(2, 1.0), seen(3, 3.0)]), Some(2));
        let enemy = labelled(4, 5.0, Label::Enemy);
        assert_eq!(next(&[seen(2, 1.0), enemy]), Some(4));
        assert_eq!(next(&[seen(2, 1.0)]), Some(2));
    }

    #[test]
    fn gives_up_an_unfinished_look_and_retries_later() {
        let mut picker = LookPicker::default();
        let both = [seen(1, 1.0), seen(2, 2.0)];
        let stuck = &both[..1];
        for t in 0..=8 {
            assert_eq!(pick(&mut picker, &both, f64::from(t)), Some(1), "{t}");
        }
        assert_eq!(pick(&mut picker, &both, 8.1), Some(2));
        assert_eq!(pick(&mut picker, stuck, 9.0), None);
        assert_eq!(pick(&mut picker, stuck, 18.0), None);
        assert_eq!(pick(&mut picker, stuck, 18.2), Some(1));
        let enemy = [labelled(1, 1.0, Label::Enemy)];
        assert!(pick(&mut picker, &enemy, 26.0).is_some());
        assert!(pick(&mut picker, &enemy, 26.3).is_none());
    }

    #[test]
    fn dropouts_and_pauses_do_not_restart_a_look() {
        for at_the_edge in [false, true] {
            let mut picker = LookPicker::default();
            let mut looking = 0;
            for i in 0..12000 {
                let tracks = if at_the_edge {
                    vec![seen(1, if i % 2 != 0 { 7.98 } else { 8.02 })]
                } else if i % 40 != 0 {
                    vec![seen(1, 3.0)]
                } else {
                    Vec::new()
                };
                let now = f64::from(i) * 0.025;
                looking += i32::from(picker.pick(&tracks, HERE, now, 8.3).is_some());
            }
            let looked = f64::from(looking) * 0.025;
            assert!(looked < 145.0, "{at_the_edge} {looked}");
            assert!(looked > 130.0, "{at_the_edge} {looked}");
        }
        let mut picker = LookPicker::default();
        let track = [seen(1, 1.0)];
        let mut looked = 0;
        for i in 0..1000 {
            let t = f64::from(i) * 0.1;
            if t % 5.0 < 1.95 {
                picker.pause();
                continue;
            }
            looked += i32::from(pick(&mut picker, &track, t).is_some());
        }
        assert!(looked < 400, "{looked}");
    }

    #[test]
    fn each_track_has_its_own_time_when_the_look_switches() {
        let mut picker = LookPicker::default();
        let both = [seen(1, 1.0), labelled(2, 5.0, Label::Enemy)];
        for t in 0..=5 {
            assert_eq!(pick(&mut picker, &both[..1], f64::from(t)), Some(1));
        }
        for t in 6..=13 {
            assert_eq!(pick(&mut picker, &both, f64::from(t)), Some(2), "{t}");
        }
        assert_eq!(pick(&mut picker, &both, 14.0), Some(2));
        assert_eq!(pick(&mut picker, &both, 14.1), Some(1));
        assert_eq!(pick(&mut picker, &both, 16.0), Some(1));
        assert_eq!(pick(&mut picker, &both, 16.2), None);
    }

    #[test]
    fn a_target_a_rest_and_a_clock_restart_each_give_a_full_look() {
        let mut picker = LookPicker::default();
        let track = [seen(1, 1.0)];
        let spend = |picker: &mut LookPicker, from: f64| {
            assert!(pick(picker, &track, from).is_some());
            assert!(pick(picker, &track, from + 8.0).is_some());
            assert!(pick(picker, &track, from + 8.1).is_none());
        };
        spend(&mut picker, 0.0);
        picker.pause();
        assert!(pick(&mut picker, &track, 8.2).is_none());
        picker.reset();
        spend(&mut picker, 8.3);
        assert!(pick(&mut picker, &track, 1.0).is_some());
        pick(&mut picker, &[], 5.0);
        picker.pause();
        spend(&mut picker, 20.0);
    }
}

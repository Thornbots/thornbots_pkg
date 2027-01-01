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

use super::*;
use Action::{Dispatch, Send, Warn};

#[derive(Default)]
struct Exchange {
    protocol: Protocol,
    events: Vec<Action>,
    warnings: Vec<String>,
}

impl Exchange {
    fn collect(&mut self) {
        while let Some(action) = self.protocol.next_action() {
            match action {
                Warn(text) => self.warnings.push(text),
                action => self.events.push(action),
            }
        }
    }

    fn request(&mut self, number: u8, now: f64) -> bool {
        let sent = self.protocol.request(number, now);
        self.collect();
        sent
    }

    fn receive(&mut self, number: u8, now: f64) {
        self.protocol.receive(number, now);
        self.collect();
    }

    fn tick(&mut self, now: f64) {
        self.protocol.tick(now);
        self.collect();
    }

    fn follow(&mut self, workflow: &mut Workflow, at_start: bool, now: f64) {
        workflow.tick(&mut self.protocol, at_start, now);
        self.collect();
    }

    fn count(&self, action: Action) -> usize {
        self.events.iter().filter(|event| **event == action).count()
    }

    fn timeout(&mut self, start: f64) {
        for i in 1..=10 {
            self.tick(start + f64::from(i) * 0.5);
        }
    }
}

fn configured(mapping_mode: bool, success: bool) -> Workflow {
    let mut workflow = Workflow::default();
    workflow.setup_result(mapping_mode, success);
    workflow
}

#[test]
fn ignores_relocalize_acknowledgement() {
    let mut x = Exchange::default();
    assert!(x.request(2, 1.0));
    let before = x.events.len();
    x.receive(7, 1.1);
    assert_eq!(x.events.len(), before);
    assert_eq!(x.protocol.pending(), Some(2));
}

#[test]
fn matching_even_echo_completes_only_pending_transaction() {
    let mut x = Exchange::default();
    for number in [2, 4, 6] {
        let now = f64::from(number) * 10.0;
        let other = if number == 2 { 4 } else { 2 };
        assert!(x.request(number, now));
        assert_eq!(x.protocol.pending(), Some(number));
        assert!(!x.request(number, now));
        assert!(!x.request(other, now));
        x.receive(other, now + 0.05);
        assert_eq!(x.protocol.pending(), Some(number));
        x.receive(number, now + 0.1);
        assert_eq!(x.protocol.pending(), None);
        assert_eq!(x.protocol.completed_even(), Some(number));
        x.receive(number, now + 0.2);
        x.receive(number, now + 4.0);
        assert_eq!(x.count(Send(number)), 2);
        assert_eq!(x.count(Dispatch(number)), 0);
        assert!(!x.request(number, now + 5.0));
        assert!(x.request(number, now + 5.11));
        x.receive(number, now + 5.2);
    }
}

#[test]
fn retries_ten_attempts_and_cooldown_starts_at_timeout() {
    let mut x = Exchange::default();
    for number in [2, 4, 6] {
        let start = f64::from(number) * 20.0;
        assert!(x.request(number, start));
        x.tick(start + 0.49);
        assert_eq!(x.count(Send(number)), 1);
        x.timeout(start);
        assert_eq!(x.count(Send(number)), 10);
        assert_eq!(x.protocol.pending(), None);
        assert_eq!(x.protocol.failed(), Some(number));
        assert_eq!(x.protocol.completed_even(), None);
        assert!(x.warnings.last().unwrap().contains("after 10 attempts"));
        x.receive(number, start + 6.0);
        assert_eq!(x.count(Send(number)), 10);
        assert!(!x.request(number, start + 9.999));
        assert!(x.request(number, start + 10.0));
        assert_eq!(x.protocol.failed(), None);
        x.timeout(start + 10.0);
    }
    assert_eq!(x.warnings.len(), 6);
}

#[test]
fn odd_echo_precedes_dispatch_and_sliding_gate_is_per_number() {
    let mut x = Exchange::default();
    x.receive(1, 0.0);
    x.receive(3, 0.0);
    assert_eq!(x.events, [Send(1), Dispatch(1), Send(3), Dispatch(3)]);
    for now in [0.1, 1.0, 4.0, 8.9] {
        x.receive(1, now);
    }
    assert_eq!(x.count(Dispatch(1)), 1);
    assert_eq!(x.count(Send(1)), 5);
    x.receive(3, 5.0);
    assert_eq!(x.count(Dispatch(3)), 2);
    x.receive(1, 13.9);
    assert_eq!(x.count(Dispatch(1)), 2);
    assert!(x.events.ends_with(&[Send(1), Dispatch(1)]));
}

#[test]
fn unsolicited_and_unknown_frames_do_nothing() {
    let mut x = Exchange::default();
    for number in [0, 2, 4, 5, 6, 7, 200, 255] {
        x.receive(number, 0.0);
    }
    assert!(x.events.is_empty());
    assert_eq!(x.protocol.pending(), None);
    assert_eq!(x.protocol.completed_even(), None);
    for number in [0, 1, 3, 5, 7, 255] {
        assert!(!x.request(number, 0.0));
    }
    assert!(x.events.is_empty());
}

#[test]
fn heartbeat_is_independent_and_has_no_echo_leg() {
    let mut x = Exchange::default();
    x.tick(0.0);
    x.receive(0, 0.1);
    x.tick(0.999);
    assert_eq!(x.count(Send(0)), 1);
    x.tick(1.0);
    assert_eq!(x.count(Send(0)), 2);
    assert!(x.request(6, 1.1));
    x.tick(2.0);
    assert_eq!(x.count(Send(0)), 3);
    assert_eq!(x.count(Send(6)), 2);
    assert_eq!(x.protocol.pending(), Some(6));
}

#[derive(Clone, Copy)]
enum Frame {
    FromCv(u8),
    FromMcb(u8),
}

#[test]
fn every_single_frame_drop_terminates_with_fake_peer() {
    for number in [1, 2, 3, 4, 6] {
        for drop in [None, Some(0), Some(1), Some(2), Some(3)] {
            let odd = number % 2 == 1;
            let mut protocol = Protocol::default();
            let mut frames = VecDeque::new();
            let (mut work, mut transitions) = (vec![], vec![]);
            let mut collect = |protocol: &mut Protocol, frames: &mut VecDeque<Frame>| {
                while let Some(action) = protocol.next_action() {
                    match action {
                        Send(0) => {}
                        Send(n) => frames.push_back(Frame::FromCv(n)),
                        Dispatch(n) => work.push(n),
                        Warn(text) => panic!("{text}"),
                    }
                }
            };
            let mut peer_pending = odd.then_some(number);
            let (mut sent, mut dropped) = (0, false);
            if odd {
                frames.push_back(Frame::FromMcb(number));
            } else {
                assert!(protocol.request(number, 0.0));
                collect(&mut protocol, &mut frames);
            }
            for step in 0..12 {
                let now = f64::from(step) * 0.5;
                while let Some(frame) = frames.pop_front() {
                    assert!(sent < 7, "echo loop did not terminate");
                    sent += 1;
                    if drop == Some(sent - 1) {
                        dropped = true;
                        continue;
                    }
                    match frame {
                        Frame::FromMcb(n) => {
                            protocol.receive(n, now);
                            collect(&mut protocol, &mut frames);
                        }
                        Frame::FromCv(n) if n % 2 == 0 => {
                            frames.push_back(Frame::FromMcb(n));
                            if transitions.is_empty() {
                                transitions.push(n);
                            }
                        }
                        Frame::FromCv(n) => {
                            if peer_pending == Some(n) {
                                peer_pending = None;
                                frames.push_back(Frame::FromMcb(n));
                            }
                        }
                    }
                }
                if step < 10 {
                    protocol.tick(now);
                    collect(&mut protocol, &mut frames);
                    frames.extend(peer_pending.map(Frame::FromMcb));
                }
            }
            assert!(frames.is_empty());
            assert_eq!(peer_pending, None);
            assert_eq!(protocol.pending(), None);
            let (expected_work, expected_transitions) = if odd {
                (vec![number], vec![])
            } else {
                (vec![], vec![number])
            };
            assert_eq!(work, expected_work, "number={number} drop={drop:?}");
            assert_eq!(transitions, expected_transitions);
            assert_eq!(dropped, drop.is_some());
        }
    }
}

const ORIGIN: Pose = at(0.0, 0.0, 0.0);
const DEG: f64 = PI / 180.0;

const fn at(x: f64, y: f64, yaw: f64) -> Pose {
    Pose { x, y, yaw }
}

fn settle(gate: &mut StartGate, pose: Pose, start: f64) -> bool {
    for i in 0..=21 {
        let now = start + f64::from(i) * 0.1;
        gate.update(Some(pose), now, now);
    }
    gate.at_start()
}

#[test]
fn inward_hysteresis_outer_limit_and_parked_return() {
    let mut gate = StartGate::new(ORIGIN);
    assert!(!settle(&mut gate, at(0.50001, 0.0, 0.0), 0.0));
    assert!(settle(&mut gate, at(0.5, 0.0, 0.0), 3.0));
    // Slow enough to preserve the independent 2 s parked window.
    for i in 1..=10 {
        let now = 5.1 + f64::from(i) * 3.0;
        assert!(gate.update(Some(at(0.5 + f64::from(i) * 0.01, 0.0, 0.0)), now, now));
    }
    assert!(!gate.update(Some(at(0.60001, 0.0, 0.0)), 36.0, 36.0));
    assert!(!settle(&mut gate, at(0.55, 0.0, 0.0), 37.0));
    assert!(settle(&mut gate, at(0.5, 0.0, 0.0), 40.0));
}

#[test]
fn separate_yaw_entry_and_exit_boundaries() {
    let (entry, exit) = (15.0 * DEG, 18.0 * DEG);
    let mut gate = StartGate::new(ORIGIN);
    assert!(!settle(&mut gate, at(0.0, 0.0, entry + 1e-5), 0.0));
    assert!(settle(&mut gate, at(0.0, 0.0, entry), 3.0));
    for i in 1..=3 {
        let now = 5.1 + f64::from(i) * 3.0;
        let yaw = entry + f64::from(i) * PI / 180.0;
        assert!(gate.update(Some(at(0.0, 0.0, yaw)), now, now));
    }
    assert!(!gate.update(Some(at(0.0, 0.0, exit + 1e-5)), 15.0, 15.0));
    assert!(!settle(&mut gate, at(0.0, 0.0, 16.0 * PI / 180.0), 16.0));
    assert!(settle(&mut gate, at(0.0, 0.0, entry), 19.0));
}

#[test]
fn exact_dwell_and_repeated_stamp_cannot_accumulate_evidence() {
    let mut gate = StartGate::new(ORIGIN);
    assert!(!gate.update(Some(ORIGIN), 0.0, 0.0));
    assert!(!gate.update(Some(ORIGIN), 0.0, 0.5));
    assert!(!gate.update(Some(ORIGIN), 1.999, 1.999));
    assert!(gate.update(Some(ORIGIN), 2.0, 2.0));
    gate.reset(ORIGIN);
    for now in [0.0, 0.1, 0.4, 3.0] {
        assert!(!gate.update(Some(ORIGIN), 0.0, now));
    }
}

#[test]
fn missing_stale_future_backwards_and_nonfinite_clear_readiness() {
    let (nan, inf) = (f64::NAN, f64::INFINITY);
    let mut gate = StartGate::new(ORIGIN);
    assert!(settle(&mut gate, ORIGIN, 0.0));
    assert!(!gate.update(None, 2.2, 2.2));
    assert!(settle(&mut gate, ORIGIN, 3.0));
    assert!(gate.update(Some(ORIGIN), 5.25, 5.75));
    assert!(!gate.update(Some(ORIGIN), 5.25, 5.751));
    assert!(settle(&mut gate, ORIGIN, 6.0));
    assert!(!gate.update(Some(ORIGIN), 8.3, 8.2));
    assert!(settle(&mut gate, ORIGIN, 9.0));
    assert!(!gate.update(Some(ORIGIN), 1.0, 1.0));
    for pose in [at(nan, 0.0, 0.0), at(0.0, inf, 0.0), at(0.0, 0.0, nan)] {
        assert!(settle(&mut gate, ORIGIN, 12.0));
        assert!(!gate.update(Some(pose), 14.2, 14.2));
    }
    assert!(settle(&mut gate, ORIGIN, 15.0));
    assert!(!gate.update(Some(ORIGIN), nan, 17.2));
    assert!(settle(&mut gate, ORIGIN, 18.0));
    assert!(!gate.update(Some(ORIGIN), 20.2, inf));
}

#[test]
fn parked_tolerance_includes_boundary_and_rejects_motion() {
    let mut gate = StartGate::new(ORIGIN);
    assert!(settle(&mut gate, ORIGIN, 0.0));
    assert!(gate.update(Some(at(0.03, 0.0, 0.03)), 2.2, 2.2));
    assert!(!gate.update(Some(at(0.03001, 0.0, 0.03)), 2.3, 2.3));
    assert!(settle(&mut gate, ORIGIN, 3.0));
    assert!(!gate.update(Some(at(0.0, 0.0, 0.03001)), 5.2, 5.2));
}

#[test]
fn reset_reanchors_and_yaw_wraps() {
    let mut gate = StartGate::new(at(1.0, 2.0, PI - 0.01));
    assert!(settle(&mut gate, at(1.0, 2.0, -PI + 0.01), 0.0));
    gate.reset(at(3.0, 4.0, 0.0));
    assert!(!gate.at_start());
    assert!(!settle(&mut gate, at(1.0, 2.0, 0.0), 3.0));
    assert!(settle(&mut gate, at(3.0, 4.0, 0.0), 6.0));
}

#[test]
fn entry_includes_radial_and_yaw_boundaries() {
    let mut gate = StartGate::new(ORIGIN);
    assert!(settle(&mut gate, at(0.5, 0.0, 15.0 * PI / 180.0), 0.0));
    gate.reset(ORIGIN);
    assert!(settle(&mut gate, at(0.3, 0.4, -15.0 * PI / 180.0), 3.0));
    gate.reset(ORIGIN);
    assert!(!settle(&mut gate, at(0.3, 0.40001, 0.0), 6.0));
    assert!(!settle(&mut gate, at(2.35, 0.0, 13.0 * PI / 180.0), 9.0));
}

#[test]
fn boot_stays_on_mark_while_save_allows_half_metre() {
    use SpawnCheck::{Boot, Save};
    assert!(near_raw_start(0.0, 0.3, Boot));
    assert!(!near_raw_start(0.0, 0.30001, Boot));
    assert!(!near_raw_start(0.0, 0.5, Boot));
    assert!(near_raw_start(0.0, 0.5, Save));
    assert!(!near_raw_start(0.0, 0.50001, Save));
    assert!(near_raw_start(0.3, 0.4, Save));
    assert!(!near_raw_start(0.3, 0.40001, Save));
    assert!(!near_raw_start(3.53, -0.426, Save));
    assert!(!near_raw_start(-3.53, -0.426, Boot));
    assert!(!near_raw_start(f64::NAN, 0.0, Save));
    assert!(!near_raw_start(0.0, f64::NAN, Boot));
}

#[test]
fn transient_failures_require_twenty_new_scans() {
    let geometry = [10.0, 0.0, 0.9, 0.1];
    let mut gate = ScanGate::default();
    let mut stamp = 1.0;
    for failure in 0..4 {
        for i in 0..20 {
            stamp += 0.1;
            assert!(gate.update(geometry, stamp, stamp));
            assert_eq!(gate.ready(stamp), i == 19);
        }
        assert!(!gate.ready(stamp + 0.501));
        assert!(!match failure {
            0 => gate.update(geometry, stamp, stamp),
            1 => gate.update(geometry, stamp - 1.0, stamp),
            2 => gate.update(geometry, stamp + 1.0, stamp),
            _ => gate.update([10.0, 0.0, 0.9, 0.0], stamp + 0.1, stamp + 0.1),
        });
        assert!(!gate.ready(stamp));
        assert!(!gate.geometry_failed());
    }
    for _ in 0..20 {
        stamp += 0.1;
        assert!(gate.update(geometry, stamp, stamp));
    }
    assert!(gate.ready(stamp));
}

#[test]
fn real_geometry_change_remains_rejected_until_new_session() {
    let (old, new) = ([10.0, 0.0, 0.9, 0.1], [11.0, 0.0, 1.0, 0.1]);
    let mut gate = ScanGate::default();
    assert!(gate.update(old, 1.0, 1.0));
    assert!(!gate.update(new, 2.0, 2.0));
    assert!(gate.geometry_failed());
    for i in 3..30 {
        assert!(!gate.update(old, f64::from(i), f64::from(i)));
    }
    assert!(!gate.ready(29.0));
    gate = ScanGate::default();
    assert!(gate.update(new, 30.0, 30.0));
    assert!(!gate.geometry_failed());
}

#[test]
fn fresh_start_resets_ready_failure_pending_and_cooldown() {
    fn receive(protocol: &mut Protocol, workflow: &mut Workflow, number: u8, now: f64) {
        protocol.receive(number, now);
        while let Some(action) = protocol.next_action() {
            if action == Dispatch(1) {
                workflow.start_session(protocol);
            }
        }
    }
    for first_success in [false, true] {
        let (mut p, mut w) = (Protocol::default(), Workflow::default());
        receive(&mut p, &mut w, 1, 0.0);
        w.setup_result(true, first_success);
        w.tick(&mut p, true, 4.9);
        let first = if first_success { 2 } else { 6 };
        assert_eq!(p.pending(), Some(first));
        receive(&mut p, &mut w, first, 5.0);
        receive(&mut p, &mut w, 1, 5.1);
        assert_eq!(p.completed_even(), None);
        w.tick(&mut p, true, 5.1);
        assert_eq!(p.pending(), None);
        w.setup_result(true, first_success);
        w.tick(&mut p, true, 5.2);
        assert_eq!(p.pending(), Some(first));
        receive(&mut p, &mut w, 1, 5.3);
        assert_eq!(p.pending(), Some(first));
        receive(&mut p, &mut w, 1, 10.4);
        assert_eq!(p.pending(), None);
        w.setup_result(true, true);
        w.tick(&mut p, true, 10.5);
        assert_eq!(p.pending(), Some(2));
        receive(&mut p, &mut w, 2, 10.6);
        assert_eq!(p.completed_even(), Some(2));
    }
}

#[test]
fn session_busy_pose_and_completed_ready_all_matter() {
    for session in [false, true] {
        for busy in [false, true] {
            for at_start in [false, true] {
                for completed in [None, Some(2), Some(4), Some(6)] {
                    let expected = match (session && !busy, at_start && completed == Some(2)) {
                        (false, _) => SaveDecision::Ignore,
                        (true, true) => SaveDecision::Ready,
                        (true, false) => SaveDecision::Incomplete,
                    };
                    assert_eq!(decide_save(session, busy, at_start, completed), expected);
                }
            }
        }
    }
}

#[test]
fn save_ack_is_published_before_busy_guard_or_work() {
    for busy in [false, true] {
        let mut protocol = Protocol::default();
        let mut order = vec![];
        for now in [0.0, 0.1] {
            protocol.receive(3, now);
            while let Some(action) = protocol.next_action() {
                match action {
                    Send(_) => order.push("ack"),
                    Dispatch(_) => {
                        if decide_save(true, busy, true, Some(2)) != SaveDecision::Ignore {
                            order.push("launch");
                        }
                    }
                    Warn(_) => {}
                }
            }
        }
        let expected: &[&str] = if busy {
            &["ack", "ack"]
        } else {
            &["ack", "launch", "ack"]
        };
        assert_eq!(order, expected);
    }
}

#[test]
fn workflow_follows_pose_after_successful_mapping_setup() {
    let mut x = Exchange::default();
    let mut workflow = Workflow::default();
    x.follow(&mut workflow, true, 0.0);
    assert!(x.events.is_empty());
    workflow.setup_result(true, true);
    x.follow(&mut workflow, true, 0.0);
    assert_eq!(x.protocol.pending(), Some(2));
    x.receive(2, 0.1);
    x.follow(&mut workflow, true, 0.2);
    assert_eq!(x.protocol.pending(), None);
    x.follow(&mut workflow, false, 0.3);
    assert_eq!(x.protocol.pending(), Some(4));
    x.receive(4, 0.4);
    x.follow(&mut workflow, true, 1.0);
    assert_eq!(x.protocol.pending(), None);
    x.follow(&mut workflow, true, 5.1);
    assert_eq!(x.protocol.pending(), Some(2));
}

#[test]
fn workflow_failed_ready_must_complete_four_before_retrying_two() {
    let mut x = Exchange::default();
    let mut workflow = configured(true, true);
    x.follow(&mut workflow, true, 0.0);
    x.receive(2, 0.1);
    workflow.save_result(true, false);
    x.follow(&mut workflow, true, 5.0);
    assert_eq!(x.protocol.pending(), Some(4));
    x.receive(2, 5.1);
    x.follow(&mut workflow, true, 10.0);
    assert_eq!(x.protocol.pending(), Some(4));
    x.receive(4, 10.1);
    x.follow(&mut workflow, true, 10.2);
    assert_eq!(x.protocol.pending(), Some(2));
    x.receive(2, 10.3);
    assert_eq!(x.protocol.completed_even(), Some(2));
    assert_eq!(x.count(Send(4)), 2);
}

#[test]
fn workflow_failed_recovery_four_retries_before_ready() {
    let mut x = Exchange::default();
    let mut workflow = configured(true, true);
    x.follow(&mut workflow, true, 0.0);
    x.receive(2, 0.1);
    workflow.save_result(true, false);
    x.follow(&mut workflow, true, 5.0);
    x.timeout(5.0);
    for now in [10.0, 14.99] {
        x.follow(&mut workflow, true, now);
        assert_eq!(x.protocol.pending(), None);
    }
    x.follow(&mut workflow, true, 15.0);
    assert_eq!(x.protocol.pending(), Some(4));
    x.receive(4, 15.1);
    x.follow(&mut workflow, true, 15.2);
    assert_eq!(x.protocol.pending(), Some(2));
}

#[test]
fn workflow_failed_or_nonmapping_setup_selects_six() {
    let mut x = Exchange::default();
    for (mapping_mode, success) in [(false, false), (false, true), (true, false)] {
        let mut workflow = configured(mapping_mode, success);
        let now = 20.0 + x.count(Send(6)) as f64 * 10.0;
        x.follow(&mut workflow, true, now);
        assert_eq!(x.protocol.pending(), Some(6));
        x.receive(6, now + 0.1);
        x.follow(&mut workflow, false, now + 0.2);
        assert_eq!(x.protocol.pending(), None);
        assert_eq!(x.protocol.completed_even(), Some(6));
    }
}

#[test]
fn parked_guard_latches_failure_until_next_save() {
    let mut guard = SaveGuard::default();
    guard.begin(true);
    guard.observe(true);
    assert!(!guard.accept(false));
    assert!(guard.accept(true));
    guard.observe(false);
    guard.observe(true);
    assert!(!guard.accept(true));
    guard.begin(true);
    assert!(guard.accept(true));
    guard.begin(false);
    guard.observe(false);
    assert!(guard.accept(true));
    assert!(!guard.accept(false));
}

#[test]
fn incomplete_save_from_ready_forces_four_before_ready_again() {
    let mut x = Exchange::default();
    let mut workflow = configured(true, true);
    x.follow(&mut workflow, true, 0.0);
    x.receive(2, 0.1);
    x.follow(&mut workflow, false, 1.0);
    x.receive(4, 1.1);
    x.follow(&mut workflow, true, 5.2);
    x.receive(2, 5.3);
    x.follow(&mut workflow, false, 5.5);
    assert_eq!(x.protocol.pending(), None);
    let decision = decide_save(true, false, false, x.protocol.completed_even());
    assert_eq!(decision, SaveDecision::Incomplete);
    workflow.save_requested(&x.protocol, decision);
    workflow.save_result(false, true);
    x.follow(&mut workflow, true, 8.5);
    assert_eq!(x.protocol.pending(), Some(4));
    x.receive(4, 8.6);
    x.follow(&mut workflow, true, 10.4);
    assert_eq!(x.protocol.pending(), Some(2));
}

#[test]
fn incomplete_save_with_an_unacknowledged_ready_forces_four() {
    let mut x = Exchange::default();
    for timed_out in [false, true] {
        let mut workflow = Workflow::default();
        workflow.start_session(&mut x.protocol);
        workflow.setup_result(true, true);
        let start = if timed_out { 100.0 } else { 0.0 };
        x.follow(&mut workflow, true, start);
        assert_eq!(x.protocol.pending(), Some(2));
        if timed_out {
            x.timeout(start);
            x.follow(&mut workflow, true, start + 5.1);
        }
        workflow.save_requested(&x.protocol, SaveDecision::Incomplete);
        x.receive(2, start + 5.2);
        x.follow(&mut workflow, true, start + 10.5);
        assert_eq!(x.protocol.pending(), Some(4), "timed_out={timed_out}");
    }
}

#[test]
fn incomplete_save_uses_a_four_already_in_flight() {
    let mut x = Exchange::default();
    let mut workflow = configured(true, true);
    x.follow(&mut workflow, true, 0.0);
    x.receive(2, 0.1);
    x.follow(&mut workflow, false, 1.0);
    assert_eq!(x.protocol.pending(), Some(4));
    workflow.save_requested(&x.protocol, SaveDecision::Incomplete);
    x.receive(4, 1.1);
    x.follow(&mut workflow, true, 5.2);
    assert_eq!(x.protocol.pending(), Some(2));
    assert_eq!(x.count(Send(4)), 2);
}

#[test]
fn incomplete_save_from_mapping_sends_nothing() {
    let mut x = Exchange::default();
    let mut workflow = configured(true, true);
    x.follow(&mut workflow, false, 0.0);
    x.receive(4, 0.1);
    workflow.save_requested(&x.protocol, SaveDecision::Incomplete);
    x.follow(&mut workflow, false, 10.0);
    assert_eq!(x.protocol.pending(), None);
}

#[test]
fn incomplete_failure_and_successful_ready_do_not_force_recovery() {
    let mut x = Exchange::default();
    let mut workflow = configured(true, true);
    x.follow(&mut workflow, true, 0.0);
    x.receive(2, 0.1);
    workflow.save_result(false, false);
    x.follow(&mut workflow, true, 1.0);
    assert_eq!(x.protocol.pending(), None);
    workflow.save_result(true, true);
    x.follow(&mut workflow, true, 2.0);
    assert_eq!(x.protocol.pending(), None);
}

#[test]
fn a_ready_save_is_moved_to_its_snapshot_and_never_over_another() {
    let root = std::env::temp_dir().join(format!("mmm-core-{}", std::process::id()));
    let session = root.join("mmm-1");
    create_session(&session).unwrap();
    assert!(create_session(&session).is_err());
    let boot = Boot {
        stamp: 1.5,
        root: at(0.1, 0.0, -0.25),
        chassis_yaw: 0.0,
        geometry: [360.0, 0.0, 359.0, 1.0],
        team: None,
        raw_odom: [0.0, 2.0],
    };
    boot.write(&session).unwrap();
    assert_eq!(
        fs::read_to_string(session.join("boot.json")).unwrap(),
        "{\"stamp_ns\":1500000000,\"root\":[0.10000000000000001,0,-0.25],\"chassis_yaw\":0,\
         \"geometry\":[360,0,359,1],\"session_id\":\"mmm-1\",\"frame_mode\":\"room\",\
         \"team\":null,\"raw_odom\":[0,2]}"
    );
    let snapshot = session.join("snapshot");
    for (name, saved) in [("candidate-1", true), ("candidate-2", false)] {
        let candidate = session.join(name);
        fs::create_dir(&candidate).unwrap();
        let result = finalize_save(&candidate, &session, Some(&snapshot));
        assert_eq!(result.is_ok(), saved);
        assert_eq!(candidate.exists(), !saved);
    }
    assert_eq!(
        fs::read_to_string(snapshot.join("save.json")).unwrap(),
        "{\"validated\":true}\n"
    );
    fs::remove_dir_all(root).unwrap();
}

#[test]
fn host_request_is_private_and_exact() {
    let root = std::env::temp_dir().join(format!("mmm-request-{}", std::process::id()));
    fs::create_dir(&root).unwrap();
    let request = root.join("poweroff.request");
    assert!(write_host_request(&root.join("missing/request")).is_err());
    write_host_request(&request).unwrap();
    assert_eq!(fs::read(&request).unwrap(), HOST_REQUEST);
    let mode = fs::metadata(&request).unwrap().permissions().mode();
    assert_eq!(mode & 0o7777, 0o600);
    assert_eq!(fs::read_dir(&root).unwrap().count(), 1);
    fs::remove_dir_all(root).unwrap();
}

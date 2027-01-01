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

//! The launch and the Foxglove bridge, each in its own session, and the signals that stop them.

use std::cell::{Cell, RefCell};
use std::collections::VecDeque;
use std::os::unix::process::{CommandExt, ExitStatusExt};
use std::process::{Child, Command};
use std::rc::Rc;
use std::thread;
use std::time::{Duration, Instant};

use rustix::process::{kill_process_group, setsid, Pid, Signal};
use signal_hook::consts::{SIGINT, SIGKILL, SIGTERM};
use signal_hook::iterator::Signals;

use crate::operator::error::{os_text, Error, Result};
use crate::operator::python;

const POLL: Duration = Duration::from_millis(50);
/// s from SIGINT to SIGKILL
const GRACE: f64 = 15.0;

/// SIGINT and SIGTERM, held until the command looks.
pub struct Interrupts {
    signals: Option<Signals>,
    queued: VecDeque<i32>,
    handler: Box<dyn FnMut(i32) -> Result>,
}

impl Interrupts {
    pub fn new(handler: impl FnMut(i32) -> Result + 'static) -> Result<Self> {
        let signals = Signals::new([SIGINT, SIGTERM]).map_err(|e| Error::runtime(os_text(&e)))?;
        Ok(Self {
            signals: Some(signals),
            queued: VecDeque::new(),
            handler: Box::new(handler),
        })
    }

    /// Passes each signal that arrived to the handler.
    pub fn check(&mut self) -> Result {
        if let Some(signals) = &mut self.signals {
            self.queued.extend(signals.pending());
        }
        while let Some(signal) = self.queued.pop_front() {
            (self.handler)(signal)?;
        }
        Ok(())
    }

    /// Runs `body` with another handler.
    pub fn with<T>(
        &mut self,
        handler: impl FnMut(i32) -> Result + 'static,
        body: impl FnOnce(&mut Self) -> Result<T>,
    ) -> Result<T> {
        let saved = std::mem::replace(&mut self.handler, Box::new(handler));
        let result = body(self);
        self.handler = saved;
        result
    }
}

/// A child that leads its own session, so a terminal's Ctrl-C reaches it only through us.
pub struct Owned(Child);

impl Owned {
    pub fn start(command: &[String]) -> Result<Self> {
        let [program, args @ ..] = command else {
            return Err(Error::runtime("no command to start"));
        };
        let mut process = Command::new(program);
        process.args(args);
        // SAFETY: setsid is async-signal-safe and allocates nothing.
        unsafe { process.pre_exec(|| Ok(setsid().map(drop)?)) };
        process.spawn().map(Self).map_err(|e| {
            let program = python::quoted(program);
            Error::runtime(format!("{}: {program}", os_text(&e)))
        })
    }

    /// The exit status once it has one; a signal's is negative.
    pub fn poll(&mut self) -> Option<i32> {
        let status = self.0.try_wait().ok().flatten()?;
        status.code().or(status.signal().map(|signal| -signal))
    }

    fn signal_group(&mut self, signal: i32) {
        if self.poll().is_some() {
            return;
        }
        let pid = i32::try_from(self.0.id()).ok().and_then(Pid::from_raw);
        if let (Some(pid), Some(signal)) = (pid, Signal::from_named_raw(signal)) {
            // It may have just exited.
            let _ = kill_process_group(pid, signal);
        }
    }
}

/// Stops a child's whole session: SIGINT, then SIGKILL. If `check` fails while it waits, the child is
/// left to its SIGINT.
fn stop(child: &RefCell<Owned>, mut check: impl FnMut() -> Result) -> Result {
    if child.borrow_mut().poll().is_some() {
        return Ok(());
    }
    for (signal, patience) in [(SIGINT, GRACE), (SIGKILL, 5.0)] {
        child.borrow_mut().signal_group(signal);
        let start = Instant::now();
        while start.elapsed().as_secs_f64() < patience {
            if child.borrow_mut().poll().is_some() {
                return Ok(());
            }
            thread::sleep(POLL);
            check()?;
        }
    }
    Err(Error::runtime("a launched process survived SIGKILL"))
}

/// Runs `body` beside a launch that only reads the robot's raw inputs, then stops the launch.
pub fn beside_launch<T>(
    interrupts: &mut Interrupts,
    launch: &[String],
    body: impl FnOnce(&mut Interrupts) -> Result<T>,
) -> Result<T> {
    let interrupted = |signal| {
        Err(Error::runtime(format!(
            "raw-input validation interrupted by signal {signal}"
        )))
    };
    interrupts.with(interrupted, |interrupts| {
        let process = RefCell::new(Owned::start(launch)?);
        let result = body(interrupts);
        stop(&process, || interrupts.check()).and(result)
    })
}

/// What `run` shares with its signal handler.
#[derive(Default)]
struct Running {
    processes: RefCell<Vec<Rc<RefCell<Owned>>>>,
    stopping: Cell<bool>,
}

pub struct Stack<'a> {
    pub launch: &'a [String],
    pub bridge: Option<&'a [String]>,
    /// Runs before anything is stopped, perhaps more than once.
    pub before_stop: Rc<dyn Fn()>,
}

impl Stack<'_> {
    /// Runs the launch until it exits. `started` runs once everything is up; the launch must
    /// outlive it.
    pub fn run(
        &self,
        interrupts: &mut Interrupts,
        started: impl FnOnce(&mut Interrupts, &dyn Fn() -> Result) -> Result,
    ) -> Result {
        let running = Rc::new(Running::default());
        let (shared, before_stop) = (Rc::clone(&running), Rc::clone(&self.before_stop));
        let forward = move |signal| {
            shared.stopping.set(true);
            before_stop();
            for process in shared.processes.borrow().iter() {
                process.borrow_mut().signal_group(signal);
            }
            // Ends a wait for ROS data; the loops below carry on until the launch exits.
            Err(Error::runtime("stopped by a signal"))
        };
        interrupts.with(forward, |interrupts| {
            let result = self.supervise(&running, interrupts, started);
            (self.before_stop)();
            for process in running.processes.borrow().iter() {
                // Another signal is passed on, and does not cut this short.
                let pass_on = || {
                    let _ = interrupts.check();
                    Ok(())
                };
                stop(process, pass_on)?;
            }
            result
        })
    }

    fn supervise(
        &self,
        running: &Running,
        interrupts: &mut Interrupts,
        started: impl FnOnce(&mut Interrupts, &dyn Fn() -> Result) -> Result,
    ) -> Result {
        let start = |command: &[String]| {
            let process = Rc::new(RefCell::new(Owned::start(command)?));
            running.processes.borrow_mut().push(Rc::clone(&process));
            Ok::<_, Error>(process)
        };
        let launch = start(self.launch)?;
        let bridge = self.bridge.map(start).transpose()?;
        let bridge_runs = || {
            let code = bridge.as_ref().and_then(|b| b.borrow_mut().poll());
            match code {
                Some(code) if !running.stopping.get() => {
                    Err(Error::runtime(format!("Foxglove bridge exited {code}")))
                }
                _ => Ok(()),
            }
        };
        let both_run = || {
            if launch.borrow_mut().poll().is_some() {
                return Err(Error::runtime(
                    "robot launch stopped before parked gates completed",
                ));
            }
            bridge_runs()
        };
        started(interrupts, &both_run)?;
        loop {
            match launch.borrow_mut().poll() {
                Some(0) => return Ok(()),
                Some(code) => return Err(Error::runtime(format!("robot launch exited {code}"))),
                None => {}
            }
            bridge_runs()?;
            // The handler has already passed the signal on.
            let _ = interrupts.check();
            thread::sleep(POLL);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    impl Interrupts {
        /// Signals that `queue` gives out, instead of the process's own.
        fn fake(queue: &[i32]) -> Self {
            Self {
                signals: None,
                queued: queue.iter().copied().collect(),
                handler: Box::new(|_| Ok(())),
            }
        }

        fn queue(&mut self, signal: i32) {
            self.queued.push_back(signal);
        }
    }

    fn sh(script: &str) -> Vec<String> {
        ["sh", "-c", script].map(String::from).to_vec()
    }

    fn sleeper() -> Vec<String> {
        sh("echo $$ >> \"$0\"; exec sleep 60")
    }

    /// Commands that append their pid to a file, so a test can see that they are gone.
    struct Pids(crate::operator::testing::TempDir);

    impl Pids {
        fn new() -> Self {
            Self(crate::operator::testing::TempDir::new("pids"))
        }

        fn command(&self, mut command: Vec<String>) -> Vec<String> {
            command.push(self.0 .0.join("pids").display().to_string());
            command
        }

        fn list(&self, count: usize) -> Vec<i32> {
            for _ in 0..100 {
                let text = std::fs::read_to_string(self.0 .0.join("pids")).unwrap_or_default();
                if text.lines().count() >= count {
                    return text.lines().map(|line| line.parse().unwrap()).collect();
                }
                thread::sleep(Duration::from_millis(20));
            }
            panic!("the children did not start");
        }

        fn assert_gone(&self, count: usize) {
            for pid in self.list(count) {
                assert!(!std::path::Path::new(&format!("/proc/{pid}")).exists());
            }
        }
    }

    fn run(
        interrupts: &mut Interrupts,
        launch: &[String],
        bridge: Option<&[String]>,
        started: impl FnOnce(&mut Interrupts, &dyn Fn() -> Result) -> Result,
    ) -> Result {
        let stack = Stack {
            launch,
            bridge,
            before_stop: Rc::new(|| {}),
        };
        stack.run(interrupts, started)
    }

    fn text(result: Result) -> String {
        result.unwrap_err().to_string()
    }

    #[test]
    fn failed_gates_stop_the_launch_and_the_bridge() {
        let pids = Pids::new();
        let (launch, bridge) = (pids.command(sleeper()), pids.command(sleeper()));
        let result = run(
            &mut Interrupts::fake(&[]),
            &launch,
            Some(&bridge),
            |_, _| {
                pids.list(2);
                Err(Error::runtime("away from registered start"))
            },
        );
        assert_eq!(text(result), "away from registered start");
        pids.assert_gone(2);
    }

    #[test]
    fn a_signal_stops_the_launch_and_the_bridge_and_fails_the_gates() {
        for signal in [SIGINT, SIGTERM] {
            let pids = Pids::new();
            let (launch, bridge) = (pids.command(sleeper()), pids.command(sleeper()));
            let result = run(
                &mut Interrupts::fake(&[]),
                &launch,
                Some(&bridge),
                |interrupts, both_run| {
                    pids.list(2);
                    interrupts.queue(signal);
                    assert!(interrupts.check().is_err());
                    for _ in 0..100 {
                        both_run()?;
                        thread::sleep(Duration::from_millis(20));
                    }
                    Ok(())
                },
            );
            assert!(text(result).contains("stopped before"));
            pids.assert_gone(2);
        }
    }

    #[test]
    fn bridge_failure_stops_the_launch() {
        let pids = Pids::new();
        let launch = pids.command(sleeper());
        let result = run(
            &mut Interrupts::fake(&[]),
            &launch,
            Some(&sh("exit 9")),
            |_, both_run| {
                pids.list(1);
                thread::sleep(Duration::from_millis(200));
                both_run()
            },
        );
        assert_eq!(text(result), "Foxglove bridge exited 9");
        pids.assert_gone(1);
    }

    #[test]
    fn a_clean_stop_lets_the_bridge_exit_before_the_launch() {
        for signal in [SIGINT, SIGTERM] {
            let script = |delay: &str| {
                sh(&format!(
                    "trap 'sleep {delay}; exit 0' INT TERM; while :; do sleep 0.01; done"
                ))
            };
            let launch = script("0.3");
            run(
                &mut Interrupts::fake(&[]),
                &launch,
                Some(&script("0")),
                |interrupts, _| {
                    thread::sleep(Duration::from_millis(300));
                    interrupts.queue(signal);
                    Ok(())
                },
            )
            .unwrap();
        }
    }

    #[test]
    fn without_a_bridge_only_the_launch_runs() {
        let launch = sh("sleep 0.3");
        run(&mut Interrupts::fake(&[]), &launch, None, |_, both_run| {
            both_run()
        })
        .unwrap();
        let failed = run(&mut Interrupts::fake(&[]), &sh("exit 3"), None, |_, _| {
            Ok(())
        });
        assert_eq!(text(failed), "robot launch exited 3");
        let missing = run(
            &mut Interrupts::fake(&[]),
            &["/nonexistent/ros2".to_string()],
            None,
            |_, _| Ok(()),
        );
        assert_eq!(
            text(missing),
            "[Errno 2] No such file or directory: '/nonexistent/ros2'"
        );
    }

    #[test]
    fn a_signal_during_input_validation_stops_its_launch() {
        let pids = Pids::new();
        let mut interrupts = Interrupts::fake(&[]);
        let result = beside_launch(&mut interrupts, &pids.command(sleeper()), |interrupts| {
            pids.list(1);
            interrupts.queue(SIGTERM);
            interrupts.check()
        });
        assert_eq!(
            text(result),
            "raw-input validation interrupted by signal 15"
        );
        pids.assert_gone(1);
    }

    #[test]
    fn handlers_are_restored() {
        let seen = Rc::new(Cell::new(0));
        let outer = Rc::clone(&seen);
        let mut interrupts = Interrupts::fake(&[]);
        interrupts.handler = Box::new(move |signal| {
            outer.set(signal);
            Ok(())
        });
        interrupts.with(|_| Ok(()), |_| Ok(())).unwrap();
        interrupts.queue(SIGTERM);
        interrupts.check().unwrap();
        assert_eq!(seen.get(), SIGTERM);
    }
}

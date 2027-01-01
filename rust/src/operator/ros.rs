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

//! A ROS node for a command that runs top to bottom: messages are handled, and signals noticed,
//! only inside `wait`.

use std::any::Any;
use std::env;
use std::sync::mpsc::{channel, Receiver, RecvTimeoutError, Sender};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use rclrs::*;
use rosidl_runtime_rs::{Message, Service};
use signal_hook::consts::{SIGINT, SIGTERM};

use crate::operator::error::{Error, Result};
use crate::operator::stack::Interrupts;

const DDS_PROFILE: &str = "FASTRTPS_DEFAULT_PROFILES_FILE";
const POLL: Duration = Duration::from_millis(20);

type Payload = Box<dyn Any + Send>;
type Handler = Box<dyn FnMut(Payload) -> Result>;

pub struct Runtime {
    pub node: Node,
    pub clock: Clock,
    spinner: Option<JoinHandle<()>>,
    stop: Option<futures::channel::oneshot::Sender<()>>,
    sender: Sender<(usize, Payload)>,
    receiver: Receiver<(usize, Payload)>,
    handlers: Vec<Option<Handler>>,
    subscriptions: Vec<Option<Box<dyn Any>>>,
}

/// UDP only: over shared memory /clock falls behind /scan in this process.
fn sim_dds_profile() -> Result<String> {
    let remote = env::var("THORNBOTS_REMOTE_DDS").unwrap_or_default();
    let name = match remote.to_lowercase().as_str() {
        "1" | "true" => "fastdds_udp_only.xml",
        _ => "fastdds_udp_only_local.xml",
    };
    let prefixes = env::var("AMENT_PREFIX_PATH").unwrap_or_default();
    prefixes
        .split(':')
        .map(|prefix| format!("{prefix}/share/thornbots_pkg"))
        .find(|share| std::path::Path::new(share).is_dir())
        .map(|share| format!("{share}/config/{name}"))
        .ok_or_else(|| Error::runtime("package 'thornbots_pkg' not found"))
}

/// Runs `create` with the simulation's DDS profile. Only this participant gets it: what the
/// command launches keeps its own transport.
fn with_dds_profile<T>(profile: Option<String>, create: impl FnOnce() -> T) -> T {
    let Some(profile) = profile else {
        return create();
    };
    let saved = env::var_os(DDS_PROFILE);
    env::set_var(DDS_PROFILE, profile);
    let created = create();
    match saved {
        Some(saved) => env::set_var(DDS_PROFILE, saved),
        None => env::remove_var(DDS_PROFILE),
    }
    created
}

impl Runtime {
    pub fn new(sim_time: bool, interrupts: &mut Interrupts) -> Result<Self> {
        let profile = sim_time.then(sim_dds_profile).transpose()?;
        let (mut executor, node) = with_dds_profile(profile, || {
            let use_sim_time = format!("use_sim_time:={sim_time}");
            let args = ["operator_workflow", "--ros-args", "-p", &use_sim_time];
            let context = Context::new(args.map(String::from), InitOptions::default())?;
            let executor = context.create_basic_executor();
            let node = executor.create_node("operator_workflow")?;
            Ok::<_, RclrsError>((executor, node))
        })?;
        let (stop, stopped) = futures::channel::oneshot::channel();
        let spinner = thread::spawn(move || {
            executor.spin(SpinOptions::new().until_promise_resolved(stopped));
        });
        let (sender, receiver) = channel();
        let mut runtime = Self {
            clock: node.get_clock(),
            node,
            spinner: Some(spinner),
            stop: Some(stop),
            sender,
            receiver,
            handlers: Vec::new(),
            subscriptions: Vec::new(),
        };
        if sim_time {
            let clock = runtime.clock.clone();
            runtime.wait(interrupts, 10.0, || Ok(clock.now().nsec > 0))?;
        }
        Ok(runtime)
    }

    /// `handle` runs inside `wait`, and its error ends the wait.
    pub fn subscribe<T: Message>(
        &mut self,
        options: PrimitiveOptions<'_>,
        mut handle: impl FnMut(T) -> Result + 'static,
    ) -> Result<usize> {
        let id = self.handlers.len();
        let sender = self.sender.clone();
        let subscription = self.node.create_subscription(options, move |message: T| {
            let _ = sender.send((id, Box::new(message)));
        })?;
        self.subscriptions.push(Some(Box::new(subscription)));
        self.handlers.push(Some(Box::new(move |message| {
            message
                .downcast()
                .map_or(Ok(()), |message| handle(*message))
        })));
        Ok(id)
    }

    pub fn unsubscribe(&mut self, id: usize) {
        self.subscriptions[id] = None;
        self.handlers[id] = None;
    }

    /// Handles messages until `ready`, for at most `timeout` s of wall time.
    pub fn wait(
        &mut self,
        interrupts: &mut Interrupts,
        timeout: f64,
        mut ready: impl FnMut() -> Result<bool>,
    ) -> Result {
        let start = Instant::now();
        while start.elapsed().as_secs_f64() < timeout {
            interrupts.check()?;
            match self.receiver.recv_timeout(POLL) {
                Ok((id, message)) => {
                    if let Some(handle) = &mut self.handlers[id] {
                        handle(message)?;
                    }
                }
                Err(RecvTimeoutError::Timeout | RecvTimeoutError::Disconnected) => {}
            }
            if ready()? {
                return Ok(());
            }
        }
        Err(timed_out())
    }

    pub fn call<T: Service>(
        &mut self,
        interrupts: &mut Interrupts,
        timeout: f64,
        client: &Client<T>,
        request: T::Request,
    ) -> Result<T::Response> {
        self.wait(interrupts, timeout, || Ok(client.service_is_ready()?))?;
        let mut promise: Promise<T::Response> = client.call(request)?;
        let mut response = None;
        self.wait(interrupts, timeout, || {
            response = promise
                .try_recv()
                .map_err(|_| Error::runtime("service call was dropped"))?;
            Ok(response.is_some())
        })?;
        response.ok_or_else(timed_out)
    }
}

fn timed_out() -> Error {
    Error::runtime("timed out waiting for fresh ROS data/service; no success declared")
}

/// What a signal does to a command that has nothing else to stop: SIGINT kills it, and SIGTERM
/// ends the wait.
pub fn end_wait(signal: i32) -> Result {
    match signal {
        SIGINT => Err(Error::Interrupted),
        SIGTERM => Err(timed_out()),
        _ => Ok(()),
    }
}

impl Drop for Runtime {
    fn drop(&mut self) {
        self.subscriptions.clear();
        if let Some(stop) = self.stop.take() {
            let _ = stop.send(());
        }
        if let Some(spinner) = self.spinner.take() {
            let _ = spinner.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // One test: the environment is shared by every thread.
    #[test]
    fn only_a_sim_time_participant_uses_udp() {
        let during = |profile: Option<&str>| {
            let seen = || env::var(DDS_PROFILE).ok();
            with_dds_profile(profile.map(str::to_string), seen)
        };
        for existing in [None, Some("/etc/fastdds/profile.xml")] {
            match existing {
                Some(value) => env::set_var(DDS_PROFILE, value),
                None => env::remove_var(DDS_PROFILE),
            }
            assert_eq!(during(Some("/udp.xml")).as_deref(), Some("/udp.xml"));
            assert_eq!(env::var(DDS_PROFILE).ok().as_deref(), existing);
            assert_eq!(during(None).as_deref(), existing);
        }
        env::remove_var(DDS_PROFILE);

        let root = crate::operator::testing::TempDir::new("dds");
        let share = root.0.join("share/thornbots_pkg");
        std::fs::create_dir_all(&share).unwrap();
        let saved = env::var_os("AMENT_PREFIX_PATH");
        env::set_var(
            "AMENT_PREFIX_PATH",
            format!("/nonexistent:{}", root.0.display()),
        );
        for (remote, name) in [
            ("false", "fastdds_udp_only_local.xml"),
            ("true", "fastdds_udp_only.xml"),
        ] {
            env::set_var("THORNBOTS_REMOTE_DDS", remote);
            let expected = format!("{}/config/{name}", share.display());
            assert_eq!(sim_dds_profile().unwrap(), expected);
        }
        env::remove_var("THORNBOTS_REMOTE_DDS");
        if let Some(saved) = saved {
            env::set_var("AMENT_PREFIX_PATH", saved);
        }
    }
}

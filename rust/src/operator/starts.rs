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

//! Where each team's robot starts, from the launch file, its configured arguments and the command line.

use std::env;
use std::path::PathBuf;
use std::process::{Command, Stdio};

use serde_json::{Map, Value};

use crate::operator::error::{os_text, read_text, Error, Result};
use crate::operator::python;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Team {
    Red,
    Blue,
}

impl Team {
    pub fn parse(name: &str) -> Option<Self> {
        match name {
            "red" => Some(Self::Red),
            "blue" => Some(Self::Blue),
            _ => None,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Red => "red",
            Self::Blue => "blue",
        }
    }

    pub fn from_json(value: Option<&Value>) -> Option<Self> {
        value.and_then(Value::as_str).and_then(Self::parse)
    }
}

const ARGUMENTS: [&str; 4] = ["red_start_x", "red_start_y", "blue_start_x", "blue_start_y"];

/// Field coordinates, m.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Starts([f64; 4]);

impl Starts {
    pub fn new(red: [f64; 2], blue: [f64; 2]) -> Self {
        Self([red[0], red[1], blue[0], blue[1]])
    }

    #[cfg(test)]
    pub const fn symmetric(x: f64, y: f64) -> Self {
        Self([-x, y, x, y])
    }

    pub fn of(&self, team: Team) -> [f64; 2] {
        let [red_x, red_y, blue_x, blue_y] = self.0;
        match team {
            Team::Red => [red_x, red_y],
            Team::Blue => [blue_x, blue_y],
        }
    }

    pub fn to_json(self) -> Value {
        let pairs = ARGUMENTS.iter().zip(self.0);
        Value::Object(
            pairs
                .map(|(name, v)| (name.to_string(), v.into()))
                .collect(),
        )
    }

    pub fn from_json(value: &Value) -> Result<Self> {
        let mut starts = [0.0; 4];
        for (start, name) in starts.iter_mut().zip(ARGUMENTS) {
            let value = value.get(name).ok_or_else(|| Error::missing_key(name))?;
            *start = match value {
                Value::String(text) => parse(text)?,
                value => value
                    .as_f64()
                    .ok_or_else(|| Error::invalid(format!("{name} must be a number")))?,
            };
        }
        Ok(Self(starts))
    }

    pub fn launch_args(&self) -> Vec<String> {
        let pairs = ARGUMENTS.iter().zip(self.0);
        pairs
            .map(|(name, value)| format!("{name}:={}", python::float(value)))
            .collect()
    }

    /// Later arguments win.
    fn apply<'a>(&mut self, arguments: impl IntoIterator<Item = &'a String>) -> Result {
        // Only the last value of each counts, so an overridden one may be malformed.
        let mut given = [None; 4];
        for argument in arguments {
            let Some((name, value)) = argument.split_once(":=") else {
                continue;
            };
            if let Some(i) = ARGUMENTS.iter().position(|a| *a == name) {
                given[i] = Some(value);
            }
        }
        for (start, text) in self.0.iter_mut().zip(given) {
            if let Some(text) = text {
                *start = parse(text)?;
            }
        }
        if self.0.iter().any(|value| !value.is_finite()) {
            return Err(Error::invalid("team start coordinates must be finite"));
        }
        Ok(())
    }
}

fn parse(text: &str) -> Result<f64> {
    python::parse_float(text).ok_or_else(|| {
        let text = python::quoted(text);
        Error::invalid(format!("could not convert string to float: {text}"))
    })
}

/// True for an argument that sets a start, even without a value.
pub fn is_start_argument(argument: &str) -> bool {
    ARGUMENTS.contains(&name_of(argument))
}

pub fn name_of(argument: &str) -> &str {
    argument.split(":=").next().unwrap_or(argument)
}

/// Where the configuration comes from.
pub struct Config {
    /// AUTO_LAUNCH_ARGS, which hides `launch_env` even when it is empty.
    pub auto_launch_args: Option<String>,
    pub launch_env: PathBuf,
    pub launch_defaults: fn() -> Result<Starts>,
}

impl Config {
    pub fn from_environment() -> Self {
        Self {
            auto_launch_args: env::var_os("AUTO_LAUNCH_ARGS")
                .map(|value| value.to_string_lossy().into_owned()),
            launch_env: "/etc/thornbots/launch.env".into(),
            launch_defaults,
        }
    }

    fn configured_args(&self) -> Result<String> {
        if let Some(configured) = &self.auto_launch_args {
            return Ok(configured.clone());
        }
        let mut configured = String::new();
        if self.launch_env.is_file() {
            // Read as text, never executed.
            for line in read_text(&self.launch_env)?.lines() {
                let line = line.trim();
                let line = line.strip_prefix("export ").unwrap_or(line);
                if let Some(value) = line.strip_prefix("AUTO_LAUNCH_ARGS=") {
                    configured = python::split_shell(value, true)?.join(" ");
                }
            }
        }
        Ok(configured)
    }

    /// `captured` replaces the launch file's defaults.
    pub fn starts(&self, extra: &[String], captured: Option<Starts>) -> Result<Starts> {
        let configured = self.configured_args()?;
        let mut starts = match captured {
            Some(starts) => starts,
            None => (self.launch_defaults)()?,
        };
        let configured = python::split_shell(&configured, false)?;
        starts.apply(configured.iter().chain(extra))?;
        Ok(starts)
    }
}

const PRINT_DEFAULTS: &str = r#"
import json, sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
path = get_package_share_directory("thornbots_pkg") + "/launch/auto.launch.py"
context = LaunchContext()
for entity in PythonLaunchDescriptionSource(path).get_launch_description(context).entities:
    if isinstance(entity, DeclareLaunchArgument):
        entity.visit(context)
print(json.dumps({name: context.launch_configurations[name] for name in sys.argv[1:]}))
"#;

/// A launch file is a Python program, so only Python can read its defaults.
fn launch_defaults() -> Result<Starts> {
    let output = Command::new("python3")
        .args(["-c", PRINT_DEFAULTS])
        .args(ARGUMENTS)
        .stderr(Stdio::inherit())
        .output()
        .map_err(|e| Error::runtime(format!("{}: 'python3'", os_text(&e))))?;
    let text = String::from_utf8_lossy(&output.stdout);
    let defaults: Option<Map<String, Value>> = text
        .lines()
        .last()
        .and_then(|line| serde_json::from_str(line).ok());
    match defaults {
        Some(defaults) if output.status.success() => Starts::from_json(&defaults.into()),
        _ => Err(Error::runtime(
            "cannot read the team starts from auto.launch.py",
        )),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::operator::testing::{config, TempDir, DEFAULT_STARTS};

    fn args(list: &[&str]) -> Vec<String> {
        list.iter().map(|s| s.to_string()).collect()
    }

    #[test]
    fn start_configuration_precedence() {
        let root = TempDir::new("starts");
        let mut config = config(None);
        config.launch_env = root.0.join("launch.env");
        std::fs::write(
            &config.launch_env,
            "# config is parsed, never executed\n\
             AUTO_LAUNCH_ARGS=\"red_start_x:=-4.2 blue_start_y:=0.9\" # surveyed\n",
        )
        .unwrap();
        let starts = config.starts(&[], None).unwrap();
        assert_eq!(starts.of(Team::Red)[0], -4.2);
        config.auto_launch_args = Some("red_start_x:=-5.1 blue_start_y:=-1.3".into());
        let extra = args(&["red_start_x:=-6.2", "blue_start_x:=2.8"]);
        assert_eq!(
            config.starts(&extra, None).unwrap(),
            Starts::new([-6.2, -0.426], [2.8, -1.3])
        );
        config.auto_launch_args = Some(String::new());
        assert_eq!(config.starts(&[], None).unwrap(), DEFAULT_STARTS);
    }

    #[test]
    fn invalid_start_configuration_rejected() {
        for value in ["nan", "inf", "oops"] {
            let config = config(Some(&format!("blue_start_y:={value}")));
            assert!(matches!(config.starts(&[], None), Err(Error::Invalid(_))));
        }
    }

    #[test]
    fn captured_starts_replace_the_launch_defaults() {
        let mut config = config(Some(""));
        config.launch_defaults = || panic!("not needed");
        let captured = Starts::new([-4.2, 0.7], [2.8, -1.3]);
        let extra = args(&["red_start_y:=1.5"]);
        assert_eq!(
            config.starts(&extra, Some(captured)).unwrap(),
            Starts::new([-4.2, 1.5], [2.8, -1.3])
        );
        let json = captured.to_json();
        assert_eq!(Starts::from_json(&json).unwrap(), captured);
        assert_eq!(captured.launch_args()[0], "red_start_x:=-4.2");
    }
}

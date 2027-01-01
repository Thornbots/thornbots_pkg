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

use std::fmt;
use std::io;
use std::path::Path;

use crate::operator::python;

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Error {
    /// Something the operator gave us, or something observed, is wrong.
    Invalid(String),
    /// The robot, ROS or a child process did not do its part. A wait may reword these.
    Runtime(String),
    /// SIGINT: clean up, then die of it.
    Interrupted,
}

pub type Result<T = ()> = std::result::Result<T, Error>;

impl Error {
    pub fn invalid(text: impl Into<String>) -> Self {
        Self::Invalid(text.into())
    }

    pub fn runtime(text: impl Into<String>) -> Self {
        Self::Runtime(text.into())
    }

    pub fn missing_key(key: &str) -> Self {
        Self::Invalid(format!("'{key}'"))
    }

    pub fn file(error: &io::Error, path: &Path) -> Self {
        let path = python::quoted(&path.to_string_lossy());
        Self::Invalid(format!("{}: {path}", os_text(error)))
    }

    /// Replaces a runtime error's text and passes the others on.
    pub fn reworded(self, text: impl FnOnce() -> String) -> Self {
        match self {
            Self::Runtime(_) => Self::Runtime(text()),
            other => other,
        }
    }
}

/// `[Errno 2] No such file or directory`
pub fn os_text(error: &io::Error) -> String {
    let text = error.to_string();
    match error.raw_os_error() {
        Some(code) => format!(
            "[Errno {code}] {}",
            text.replace(&format!(" (os error {code})"), "")
        ),
        None => text,
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Invalid(text) | Self::Runtime(text) => f.write_str(text),
            Self::Interrupted => f.write_str("interrupted"),
        }
    }
}

impl std::error::Error for Error {}

impl From<rclrs::RclrsError> for Error {
    fn from(error: rclrs::RclrsError) -> Self {
        Self::Runtime(error.to_string())
    }
}

pub fn read_text(path: &Path) -> Result<String> {
    std::fs::read_to_string(path).map_err(|e| Error::file(&e, path))
}

pub fn write_file(path: &Path, data: impl AsRef<[u8]>) -> Result {
    std::fs::write(path, data).map_err(|e| Error::file(&e, path))
}

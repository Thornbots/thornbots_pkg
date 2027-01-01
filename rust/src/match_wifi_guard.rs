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

use std::fs::{self, OpenOptions};
use std::io::{self, Write};
use std::os::unix::fs::{OpenOptionsExt, PermissionsExt};
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

const BATTLE: u8 = 4;

#[derive(Default)]
pub struct MatchWifiGuard {
    consecutive: u32,
    fired: bool,
}

impl MatchWifiGuard {
    /// True once, on the third battle stage in a row.
    pub fn observe(&mut self, stage: u8) -> bool {
        if self.fired {
            return false;
        }
        self.consecutive = if stage == BATTLE {
            self.consecutive + 1
        } else {
            0
        };
        self.fired = self.consecutive >= 3;
        self.fired
    }
}

/// The host helper accepts only a 0600 file with exactly these bytes.
pub fn write_wifi_off_request(path: &Path) -> io::Result<()> {
    let temporary = temporary_beside(path);
    let written = write_request(&temporary).and_then(|()| fs::rename(&temporary, path));
    if written.is_err() {
        let _ = fs::remove_file(&temporary);
    }
    written
}

/// A name no other process uses, even one with our pid in another container.
pub fn temporary_beside(path: &Path) -> PathBuf {
    let since_epoch = SystemTime::now().duration_since(UNIX_EPOCH);
    let unique = since_epoch.map_or(0, |time| time.as_nanos());
    let mut name = path.as_os_str().to_owned();
    name.push(format!(".{}-{unique}", std::process::id()));
    name.into()
}

fn write_request(temporary: &Path) -> io::Result<()> {
    let mut file = OpenOptions::new()
        .write(true)
        .create_new(true)
        .mode(0o600)
        .open(temporary)?;
    file.set_permissions(fs::Permissions::from_mode(0o600))?;
    file.write_all(b"MATCH_BATTLE_WIFI_OFF\n")?;
    file.sync_all()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::unix::fs::MetadataExt;

    #[test]
    fn consecutive_battle_and_one_shot() {
        let mut guard = MatchWifiGuard::default();
        for stage in [4, 4, 3, 4, 4] {
            assert!(!guard.observe(stage));
        }
        assert!(guard.observe(4));
        for stage in [4, 5, 0, 4, 4, 4] {
            assert!(!guard.observe(stage));
        }
    }

    #[test]
    fn atomic_fixed_request_and_missing_directory() {
        let root = std::env::temp_dir().join(format!("match-wifi-core-{}", std::process::id()));
        fs::create_dir(&root).unwrap();
        let entries = || fs::read_dir(&root).unwrap().count();
        let request = root.join("wifi-off.request");
        assert!(write_wifi_off_request(&root.join("missing/request")).is_err());
        assert!(!root.join("missing").exists());
        write_wifi_off_request(&request).unwrap();
        let info = fs::metadata(&request).unwrap();
        assert_eq!(info.mode() & 0o7777, 0o600);
        assert_eq!(info.nlink(), 1);
        assert_eq!(fs::read(&request).unwrap(), b"MATCH_BATTLE_WIFI_OFF\n");
        assert_eq!(entries(), 1);
        let directory = root.join("directory");
        fs::create_dir(&directory).unwrap();
        assert!(write_wifi_off_request(&directory).is_err());
        assert_eq!(entries(), 2);
        fs::remove_dir_all(root).unwrap();
    }
}

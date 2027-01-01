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

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};

use serde_json::json;

use crate::operator::map::{MapInfo, Raster, FREE};
use crate::operator::python;
use crate::operator::starts::{Config, Starts};

pub const DEFAULT_STARTS: Starts = Starts::symmetric(3.53, -0.426);

pub fn config(auto_launch_args: Option<&str>) -> Config {
    Config {
        auto_launch_args: auto_launch_args.map(str::to_string),
        launch_env: "/nonexistent/launch.env".into(),
        launch_defaults: || Ok(DEFAULT_STARTS),
    }
}

pub struct TempDir(pub PathBuf);

impl TempDir {
    pub fn new(name: &str) -> Self {
        static NEXT: AtomicUsize = AtomicUsize::new(0);
        let n = NEXT.fetch_add(1, Ordering::Relaxed);
        let name = format!("operator-{name}-{}-{n}", std::process::id());
        let path = std::env::temp_dir().join(name);
        fs::create_dir(&path).unwrap();
        Self(path)
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

/// pytest.approx's tolerances.
pub fn assert_near(a: &[f64], b: &[f64]) {
    assert_eq!(a.len(), b.len());
    for (x, y) in a.iter().zip(b) {
        assert!((x - y).abs() <= (1e-6 * y.abs()).max(1e-12), "{a:?} {b:?}");
    }
}

/// 1 m cells from the origin.
pub fn unit_map() -> MapInfo {
    MapInfo::new("map.pgm", 1.0, [0.0; 3])
}

pub fn make_bundle(root: &Path) -> PathBuf {
    let source = root.join("source");
    fs::create_dir(&source).unwrap();
    unit_map()
        .write(&Raster::filled(10, 10, FREE), &source.join("map"))
        .unwrap();
    for suffix in ["data", "posegraph"] {
        fs::write(source.join("map").with_extension(suffix), "graph-data").unwrap();
    }
    let boot = json!({
        "root": [2, 2, 0],
        "chassis_yaw": std::f64::consts::FRAC_PI_2,
        "team": "red",
        "raw_odom": [0, 0],
        "session_id": "test-session",
    });
    fs::write(source.join("boot.json"), python::json_line(&boot)).unwrap();
    source
}

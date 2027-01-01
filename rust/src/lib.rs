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

//! Cores and ROS-light parts of this package's Rust nodes.

pub mod aim_frames;
pub mod armor_tracker;
pub mod epoch_zero;
pub mod lidar_tracker;
pub mod lidar_tracker_core;
pub mod match_wifi_guard;
pub mod mmm;
pub mod number_format;
pub mod operator;
pub mod point_to_cv_target;
pub mod pose_translator;
pub mod relocalizer;
pub mod room_check;
pub mod self_filter;
pub mod target_confidence;
pub mod target_manager;
pub mod target_selector;
pub mod target_tracker;

#[cfg(test)]
mod cpp_random;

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

use std::sync::Arc;
use std::time::Duration;

use rclrs::*;
use ros_env::dji_serial_bridge::msg::{PanelDetection, PanelDetectionArray, RefSysStatus};
use ros_env::geometry_msgs::msg::{Polygon, PolygonStamped};
use thornbots_nodes::target_selector::{
    centrality, cluster_centroid, group_panels, team_from_ref_sys, Cluster, Point3,
    RobotHysteresis, Scoring, Team,
};
use thornbots_ros::node::{self, Result};

struct Selector {
    node: Node,
    clock: Clock,
    scoring: Scoring,
    centrality_max_angle_rad: f64,
    panel_group_radius_m: f64,
    ref_sys_topic: String,
    hysteresis: RobotHysteresis,
    team: Option<Team>,
    panel: Publisher<PanelDetection>,
    robot_panels: Publisher<PanelDetectionArray>,
    polygon: Publisher<PolygonStamped>,
}

impl Selector {
    fn on_ref_sys(&mut self, message: &RefSysStatus) {
        let team = team_from_ref_sys(message.robot_id, message.is_on_blue_team);
        if team != self.team {
            match team {
                None => log_info!(
                    &*self.node,
                    "Team colour unknown (robot_id 0): passing all detections through"
                ),
                Some(Team::Blue) => log_info!(
                    &*self.node,
                    "Team colour set to BLUE (excluding class IDs 0-3)"
                ),
                Some(Team::Red) => log_info!(
                    &*self.node,
                    "Team colour set to RED (excluding class IDs 4-7)"
                ),
            }
        }
        self.team = team;
    }

    fn on_array(&mut self, message: PanelDetectionArray) {
        let header = message.header.clone();
        let detections = self.select(message).unwrap_or_default();
        node::publish(
            &self.node,
            &self.robot_panels,
            PanelDetectionArray { header, detections },
        );
    }

    /// The selected robot's panels, best first.
    fn select(&mut self, message: PanelDetectionArray) -> Option<Vec<PanelDetection>> {
        let any_detections = !message.detections.is_empty();
        let mut detections = Vec::new();
        let mut points = Vec::new();
        let mut scores = Vec::new();
        for detection in message.detections {
            let confidence = f64::from(detection.confidence);
            if !self
                .scoring
                .eligible(confidence, detection.class_id, self.team)
            {
                continue;
            }
            let point = Point3 {
                x: detection.center.x.into(),
                y: detection.center.y.into(),
                z: detection.center.z.into(),
            };
            scores.push(self.scoring.score(
                confidence,
                centrality(point, self.centrality_max_angle_rad),
                detection.class_id,
            ));
            points.push(point);
            detections.push(detection);
        }
        if detections.is_empty() {
            if self.team.is_none() && any_detections {
                log_warn!(
                    (&*self.node)
                        .throttle(Duration::from_secs(5))
                        .throttle_clock(ThrottleClock::Clock(&self.clock)),
                    "No robot ID on '{}' yet -- team colour unknown, passing all detections through",
                    self.ref_sys_topic
                );
            }
            return None;
        }

        let groups = group_panels(&points, self.panel_group_radius_m);
        let clusters: Vec<Cluster> = groups
            .iter()
            .map(|indices| {
                let mut key = indices[0];
                for &i in indices {
                    if scores[i] > scores[key] {
                        key = i;
                    }
                }
                Cluster {
                    key,
                    centroid: cluster_centroid(&points, indices),
                    score: scores[key],
                }
            })
            .collect();
        let key = self.hysteresis.update(&clusters)?;
        let members = groups.iter().find(|indices| indices.contains(&key))?;

        let mut winner = detections[key].clone();
        winner.robot_track_id = self.hysteresis.track_id();
        node::publish(&self.node, &self.panel, winner.clone());

        let polygon = PolygonStamped {
            header: winner.header.clone(),
            polygon: Polygon {
                points: winner.corners.to_vec(),
            },
        };
        node::publish(&self.node, &self.polygon, polygon);

        let others = members.iter().filter(|&&i| i != key);
        let mut robot: Vec<PanelDetection> = std::iter::once(winner)
            .chain(others.map(|&i| detections[i].clone()))
            .collect();
        for panel in &mut robot {
            panel.robot_track_id = self.hysteresis.track_id();
            panel.confidence = 1.0;
        }
        Some(robot)
    }
}

fn main() -> Result {
    let executor = Context::default_from_env()?.create_basic_executor();
    let node = node::create(&executor, "target_selector")?;
    let topic = |name, default| node::string_param(&node, name, default);
    let number = |name, default: f64| node::param(&node, name, default);

    let panel_array_topic = topic("panel_array_topic", "/cv/panel_detections")?;
    let panel_topic = topic("panel_topic", "/cv/panel_detection")?;
    let robot_panels_topic = topic("robot_panels_topic", "/cv/robot_panels")?;
    let polygon_topic = topic("polygon_topic", "/cv/panel_polygon")?;
    let ref_sys_topic = topic("ref_sys_topic", "/dji_serial_bridge/ref_sys")?;
    let ids: Arc<[i64]> = node::param(&node, "priority_class_ids", Arc::from([2, 6]))?;
    let scoring = Scoring {
        min_score: number("min_score", 0.0)?,
        center_weight: number("center_weight", 1.0)?,
        priority_class_bonus: number("priority_class_bonus", 0.5)?,
        priority_class_ids: ids.iter().map(|&id| id as i32).collect(),
    };
    let selector = Selector {
        node: Arc::clone(&node),
        clock: node.get_clock(),
        centrality_max_angle_rad: number("centrality_max_angle_rad", 45f64.to_radians())?,
        panel_group_radius_m: number("panel_group_radius_m", 0.5)?,
        ref_sys_topic: ref_sys_topic.clone(),
        hysteresis: RobotHysteresis::new(
            number("switch_margin", 0.3)?,
            node::param(&node, "switch_hold_frames", 5i64)?,
        ),
        team: None,
        panel: node.create_publisher(panel_topic.keep_last(10))?,
        robot_panels: node.create_publisher(robot_panels_topic.keep_last(10))?,
        polygon: node.create_publisher(polygon_topic.keep_last(10))?,
        scoring,
    };
    log_info!(
        &*node,
        "target_selector ready\n  {panel_array_topic} -> {panel_topic}, {robot_panels_topic}, \
         {polygon_topic}\n  score = conf + {}*centrality + {} if class in {:?}  (min_score={} \
         gates on raw confidence only)\n  panel_group_radius_m={}\n  team source: {ref_sys_topic}",
        selector.scoring.center_weight,
        selector.scoring.priority_class_bonus,
        selector.scoring.priority_class_ids,
        selector.scoring.min_score,
        selector.panel_group_radius_m,
    );

    let worker = node.create_worker(selector);
    let _panels = node::subscribe(
        &worker,
        panel_array_topic.keep_last(10),
        |selector: &mut Selector, message: PanelDetectionArray| selector.on_array(message),
    )?;
    let _ref_sys = node::subscribe(
        &worker,
        ref_sys_topic.sensor_data_qos(),
        |selector: &mut Selector, message: RefSysStatus| selector.on_ref_sys(&message),
    )?;
    node::spin(executor)
}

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

use ros_env::dji_serial_bridge::msg::RobotPose;
use ros_env::nav_msgs::msg::Odometry;
use ros_env::sensor_msgs::msg::JointState;

// m^2 and (m/s)^2. Unmeasured, but the EKF needs them non-zero to weight rf2o against it.
const POSE_VARIANCE: f64 = 0.01 * 0.01;
const TWIST_VARIANCE: f64 = 0.01 * 0.01;

pub struct PoseTranslator {
    dead_variance: f64,
}

impl PoseTranslator {
    /// `dead_std` replaces x, y, vx and vy's deviation while the pods are dead; 0 keeps it.
    pub fn new(dead_std: f64) -> Result<Self, &'static str> {
        if !dead_std.is_finite() || dead_std < 0.0 {
            return Err("dead_odom_std must be finite and nonnegative");
        }
        Ok(Self {
            dead_variance: dead_std * dead_std,
        })
    }

    pub fn translate(
        &self,
        pose: &RobotPose,
        odom_frame: &str,
        base_frame: &str,
    ) -> (Odometry, JointState) {
        // Codes 1 and 3 carry live drivetrain odometry, so they keep the normal covariance.
        let dead = self.dead_variance > 0.0 && pose.odom_status == RobotPose::ODOM_I2C_DEAD;
        let variance = |normal| if dead { self.dead_variance } else { normal };

        let mut odom = Odometry::default();
        odom.header.stamp = pose.header.stamp.clone();
        odom.header.frame_id = odom_frame.into();
        odom.child_frame_id = base_frame.into();
        odom.pose.pose.position.x = pose.x.into();
        odom.pose.pose.position.y = pose.y.into();
        // Heading-fixed: chassis yaw goes out only as a joint, or localization would see it.
        odom.pose.pose.orientation.w = 1.0;
        odom.twist.twist.linear.x = pose.vel_x.into();
        odom.twist.twist.linear.y = pose.vel_y.into();
        for i in [0, 7] {
            odom.pose.covariance[i] = variance(POSE_VARIANCE);
            odom.twist.covariance[i] = variance(TWIST_VARIANCE);
        }

        let mut joints = JointState::default();
        joints.header.stamp = pose.header.stamp.clone();
        joints.name = ["chassis_yaw", "headlink", "headpitch"]
            .map(String::from)
            .into();
        joints.position = [pose.chassis_yaw, pose.head_yaw, pose.head_pitch]
            .map(f64::from)
            .into();
        (odom, joints)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ros_env::builtin_interfaces::msg::Time;

    fn translate(pose: &RobotPose, dead_std: f64) -> (Odometry, JointState) {
        let translator = PoseTranslator::new(dead_std).unwrap();
        translator.translate(pose, "test_odom", "test_root")
    }

    #[test]
    fn keeps_the_source_stamp() {
        for (sec, nanosec) in [(12, 345_678_901), (0, 0), (-2, 300_000_000)] {
            let mut pose = RobotPose::default();
            pose.header.stamp = Time { sec, nanosec };
            let (odom, joints) = translate(&pose, 0.0);
            assert_eq!(odom.header.stamp, pose.header.stamp);
            assert_eq!(joints.header.stamp, pose.header.stamp);
        }
    }

    #[test]
    fn keeps_pose_velocity_joints_frames_and_covariance() {
        let pose = RobotPose {
            x: 1.25,
            y: -2.5,
            vel_x: -0.75,
            vel_y: 0.5,
            chassis_yaw: 0.25,
            head_yaw: -0.5,
            head_pitch: 0.125,
            ..Default::default()
        };
        let (odom, joints) = translate(&pose, 0.0);
        assert_eq!(odom.header.frame_id, "test_odom");
        assert_eq!(odom.child_frame_id, "test_root");
        let position = &odom.pose.pose.position;
        assert_eq!((position.x, position.y, position.z), (1.25, -2.5, 0.0));
        let q = &odom.pose.pose.orientation;
        assert_eq!((q.x, q.y, q.z, q.w), (0.0, 0.0, 0.0, 1.0));
        let linear = &odom.twist.twist.linear;
        assert_eq!((linear.x, linear.y), (-0.75, 0.5));
        for i in 0..36 {
            let variance = if i == 0 || i == 7 { 0.0001 } else { 0.0 };
            assert_eq!(odom.pose.covariance[i], variance);
            assert_eq!(odom.twist.covariance[i], variance);
        }
        assert_eq!(joints.name, ["chassis_yaw", "headlink", "headpitch"]);
        assert_eq!(joints.position, [0.25, -0.5, 0.125]);
    }

    #[test]
    fn dead_odometry_is_inflated_only_when_enabled_and_while_the_status_says_so() {
        for (status, std, variance) in [
            (RobotPose::ODOM_I2C_DEAD, 0.0, 0.0001),
            (RobotPose::ODOM_PODS, 10.0, 0.0001),
            (RobotPose::ODOM_I2C_DEAD, 10.0, 100.0),
            (RobotPose::ODOM_DRIVETRAIN, 10.0, 0.0001),
            (RobotPose::ODOM_I2C_DEAD_DRIVETRAIN, 10.0, 0.0001),
        ] {
            let pose = RobotPose {
                vel_x: 2.0,
                odom_status: status,
                ..Default::default()
            };
            let (odom, joints) = translate(&pose, std);
            for i in 0..36 {
                let expected = if i == 0 || i == 7 { variance } else { 0.0 };
                assert_eq!(odom.pose.covariance[i], expected, "{status} {i}");
                assert_eq!(odom.twist.covariance[i], expected, "{status} {i}");
            }
            assert_eq!(odom.twist.twist.linear.x, 2.0);
            assert_eq!(joints.position.len(), 3);
        }
    }

    #[test]
    fn rejects_an_unusable_dead_odometry_std() {
        for bad in [-1.0, f64::NAN, f64::INFINITY] {
            assert!(PoseTranslator::new(bad).is_err(), "{bad}");
        }
    }
}

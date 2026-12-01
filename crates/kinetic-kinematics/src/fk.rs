//! Forward kinematics.

use crate::error::KinematicsError;
use kinetic_model::math::{Mat3, Transform, Vec3};
use kinetic_model::robot::{JointKind, Robot};

/// The world frame of a joint and its motion axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointFrame {
    /// Joint frame in world coordinates, before applying joint motion.
    pub origin_pose: Transform,
    /// Joint axis in world coordinates. Zero for fixed joints.
    pub axis_world: Vec3,
    /// Configuration value applied at this joint.
    pub value: f64,
}

impl JointFrame {
    pub const ZERO: JointFrame = JointFrame {
        origin_pose: Transform::IDENTITY,
        axis_world: Vec3::ZERO,
        value: 0.0,
    };
}

/// Result of one forward-kinematics evaluation.
#[derive(Clone, Debug)]
pub struct FkResult {
    pub link_poses: Vec<Transform>,
    pub joint_frames: Vec<JointFrame>,
    pub ee_pose: Transform,
}

impl FkResult {
    pub fn link_pose(&self, link: usize) -> Option<Transform> {
        self.link_poses.get(link).copied()
    }

    pub fn joint_frame(&self, joint: usize) -> Option<JointFrame> {
        self.joint_frames.get(joint).copied()
    }
}

/// Validates that a configuration has the right length and finite values.
pub fn check_config(robot: &Robot, q: &[f64]) -> Result<(), KinematicsError> {
    if q.len() != robot.dof() {
        return Err(KinematicsError::new(format!(
            "configuration has {} values, robot needs {}",
            q.len(),
            robot.dof()
        )));
    }
    for (index, value) in q.iter().enumerate() {
        if !value.is_finite() {
            return Err(KinematicsError::new(format!(
                "configuration value {} is not finite",
                index
            )));
        }
    }
    Ok(())
}

/// Computes the planar base pose `(x, y, yaw)`.
pub fn base_pose(robot: &Robot, q: &[f64]) -> Result<Transform, KinematicsError> {
    check_config(robot, q)?;
    if robot.base_dof() == 0 {
        return Ok(Transform::IDENTITY);
    }
    let theta = q.get(2).copied().unwrap_or(0.0);
    Ok(Transform::from_translation(Vec3::new(
        q.first().copied().unwrap_or(0.0),
        q.get(1).copied().unwrap_or(0.0),
        0.0,
    ))
    .compose(Transform::from_rotation(Mat3::from_axis_angle(
        Vec3::UNIT_Z,
        theta,
    ))))
}

/// Evaluates forward kinematics for every link and joint.
pub fn fk(robot: &Robot, q: &[f64]) -> Result<FkResult, KinematicsError> {
    check_config(robot, q)?;
    let mut link_poses = vec![Transform::IDENTITY; robot.links.len()];
    let mut joint_frames = vec![JointFrame::ZERO; robot.joints.len()];
    let root_pose = base_pose(robot, q)?;
    if let Some(root) = link_poses.get_mut(robot.root) {
        *root = root_pose;
    }
    let mut stack = vec![robot.root];
    while let Some(link) = stack.pop() {
        let parent_pose = link_poses[link];
        for &joint_index in robot.child_joints(link) {
            let joint = match robot.joints.get(joint_index) {
                Some(joint) => joint,
                None => continue,
            };
            let origin_pose = parent_pose.compose(joint.origin);
            let value = joint
                .q_index
                .and_then(|index| q.get(index).copied())
                .unwrap_or(0.0);
            let motion = match joint.kind {
                JointKind::Revolute { axis } => {
                    Transform::from_rotation(Mat3::from_axis_angle(axis, value))
                }
                JointKind::Prismatic { axis } => Transform::from_translation(axis * value),
                JointKind::Fixed => Transform::IDENTITY,
            };
            let child_pose = origin_pose.compose(motion);
            let axis_world = match joint.kind {
                JointKind::Revolute { axis } | JointKind::Prismatic { axis } => {
                    origin_pose.transform_vector(axis)
                }
                JointKind::Fixed => Vec3::ZERO,
            };
            if let Some(slot) = link_poses.get_mut(joint.child) {
                *slot = child_pose;
            }
            if let Some(slot) = joint_frames.get_mut(joint_index) {
                *slot = JointFrame {
                    origin_pose,
                    axis_world,
                    value,
                };
            }
            stack.push(joint.child);
        }
    }
    let ee_pose = link_poses
        .get(robot.end_effector)
        .copied()
        .unwrap_or(Transform::IDENTITY);
    Ok(FkResult {
        link_poses,
        joint_frames,
        ee_pose,
    })
}

/// Convenience wrapper returning only the end-effector pose.
pub fn end_effector_pose(robot: &Robot, q: &[f64]) -> Result<Transform, KinematicsError> {
    Ok(fk(robot, q)?.ee_pose)
}

#[cfg(test)]
mod tests {
    use super::*;
    use kinetic_model::robots;

    fn close(a: Vec3, b: Vec3) -> bool {
        a.distance(b) < 1e-12
    }

    #[test]
    fn home_pose_of_arm6_is_upright() {
        let robot = robots::arm6();
        let home = robot.home();
        let result = fk(&robot, &home).expect("valid");
        assert!(close(result.ee_pose.translation, Vec3::new(0.0, 0.0, 1.5)));
        assert!(result.ee_pose.rotation.max_abs_difference(Mat3::IDENTITY) < 1e-12);
        assert_eq!(result.link_poses.len(), robot.links.len());
        assert_eq!(result.joint_frames.len(), robot.joints.len());
        assert!(result.link_pose(robot.end_effector).is_some());
        assert!(result.link_pose(999).is_none());
        assert!(result.joint_frame(999).is_none());
    }

    #[test]
    fn shoulder_rotation_moves_end_effector() {
        let robot = robots::arm6();
        let mut q = robot.home();
        q[1] = std::f64::consts::FRAC_PI_2;
        let ee = end_effector_pose(&robot, &q).expect("valid").translation;
        assert!(close(ee, Vec3::new(1.1, 0.0, 0.4)), "ee was {:?}", ee);
    }

    #[test]
    fn planar_base_composes_before_arm() {
        let robot = robots::mobile();
        let mut q = robot.home();
        q[0] = 1.0;
        q[1] = 2.0;
        q[2] = std::f64::consts::FRAC_PI_2;
        q[3] = 0.0;
        let ee = end_effector_pose(&robot, &q).expect("valid").translation;
        // The mast and arm lie along world X before the base yaw; a 90 degree
        // yaw maps that direction to world Y.
        assert!((ee.x - 1.0).abs() < 1e-12, "ee {:?}", ee);
        assert!((ee.y - (2.0 + 0.7)).abs() < 1e-12, "ee {:?}", ee);
        assert!((ee.z - 0.6).abs() < 1e-12, "ee {:?}", ee);
    }

    #[test]
    fn joint_frames_are_reported() {
        let robot = robots::arm6();
        let home = robot.home();
        let result = fk(&robot, &home).expect("valid");
        let shoulder = &result.joint_frames[1];
        assert!(close(
            shoulder.origin_pose.translation,
            Vec3::new(0.0, 0.0, 0.4)
        ));
        assert!((shoulder.axis_world - Vec3::UNIT_Y).norm() < 1e-12);
        assert_eq!(shoulder.value, 0.0);
    }

    #[test]
    fn fk_rejects_bad_configurations() {
        let robot = robots::arm6();
        assert!(fk(&robot, &[]).is_err());
        assert!(fk(&robot, &[f64::NAN; 6]).is_err());
        assert!(fk(&robot, &[0.0; 6]).is_ok());
        assert!(fk(&robot, &[0.0, 0.0]).is_err());
    }

    #[test]
    fn fixed_robot_evaluates() {
        let mut builder = kinetic_model::RobotBuilder::new("fixed", kinetic_model::BaseKind::Fixed);
        let link = builder.add_link(kinetic_model::Link::new("only"));
        let robot = builder.end_effector(link).build().expect("valid");
        let result = fk(&robot, &[]).expect("valid");
        assert_eq!(result.ee_pose, Transform::IDENTITY);
        assert_eq!(result.link_poses.len(), 1);
    }
}

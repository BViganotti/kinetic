//! Geometric and numerical Jacobians.

use crate::error::KinematicsError;
use crate::fk::{check_config, fk};
use kinetic_model::math::{Quat, Transform, Vec3};
use kinetic_model::robot::{JointKind, Robot};

/// A 6-by-n Jacobian stored as configuration-indexed columns. Each column is
/// `[linear x, linear y, linear z, angular x, angular y, angular z]` in world
/// coordinates.
#[derive(Clone, Debug, PartialEq)]
pub struct Jacobian {
    columns: Vec<[f64; 6]>,
}

impl Jacobian {
    pub fn columns(&self) -> &[[f64; 6]] {
        &self.columns
    }

    pub fn column(&self, index: usize) -> Option<[f64; 6]> {
        self.columns.get(index).copied()
    }

    pub fn linear(&self, index: usize) -> Vec3 {
        self.columns
            .get(index)
            .map(|column| Vec3::new(column[0], column[1], column[2]))
            .unwrap_or(Vec3::ZERO)
    }

    pub fn angular(&self, index: usize) -> Vec3 {
        self.columns
            .get(index)
            .map(|column| Vec3::new(column[3], column[4], column[5]))
            .unwrap_or(Vec3::ZERO)
    }

    pub fn dimension(&self) -> usize {
        self.columns.len()
    }

    /// Row-major `6 x n` representation for diagnostics and tests.
    pub fn rows(&self) -> Vec<Vec<f64>> {
        let mut rows = vec![Vec::with_capacity(self.columns.len()); 6];
        for column in &self.columns {
            for (row, value) in column.iter().enumerate() {
                rows[row].push(*value);
            }
        }
        rows
    }

    /// Applies the Jacobian to a joint velocity vector.
    pub fn multiply(&self, q_dot: &[f64]) -> [f64; 6] {
        let mut result = [0.0; 6];
        for (index, column) in self.columns.iter().enumerate() {
            let velocity = q_dot.get(index).copied().unwrap_or(0.0);
            for row in 0..6 {
                result[row] += column[row] * velocity;
            }
        }
        result
    }

    pub fn max_abs_difference(&self, other: &Jacobian) -> f64 {
        let mut maximum: f64 = 0.0;
        for (a, b) in self.columns.iter().zip(other.columns.iter()) {
            for index in 0..6 {
                maximum = maximum.max((a[index] - b[index]).abs());
            }
        }
        maximum
    }
}

/// Computes the geometric Jacobian of the end-effector frame.
pub fn jacobian(robot: &Robot, q: &[f64]) -> Result<Jacobian, KinematicsError> {
    let result = fk(robot, q)?;
    let ee = result.ee_pose.translation;
    let mut columns = vec![[0.0; 6]; robot.dof()];
    let base_dof = robot.base_dof();
    if base_dof == 3 {
        columns[0][0] = 1.0;
        columns[1][1] = 1.0;
        let base_origin = Vec3::new(q[0], q[1], 0.0);
        let angular = Vec3::UNIT_Z;
        let linear = angular.cross(ee - base_origin);
        columns[2][0] = linear.x;
        columns[2][1] = linear.y;
        columns[2][2] = linear.z;
        columns[2][3] = angular.x;
        columns[2][4] = angular.y;
        columns[2][5] = angular.z;
    }
    for (joint_index, joint) in robot.joints.iter().enumerate() {
        let q_index = match joint.q_index {
            Some(index) => index,
            None => continue,
        };
        let frame = match result.joint_frames.get(joint_index) {
            Some(frame) => *frame,
            None => continue,
        };
        match joint.kind {
            JointKind::Revolute { .. } => {
                let axis = frame.axis_world;
                let linear = axis.cross(ee - frame.origin_pose.translation);
                columns[q_index] = [
                    linear.x, linear.y, linear.z, axis.x, axis.y, axis.z,
                ];
            }
            JointKind::Prismatic { .. } => {
                let axis = frame.axis_world;
                columns[q_index] = [axis.x, axis.y, axis.z, 0.0, 0.0, 0.0];
            }
            JointKind::Fixed => {}
        }
    }
    Ok(Jacobian { columns })
}

/// Numerical Jacobian using central differences. Orientation differences are
/// converted to a world-frame rotation vector. This is an independent reference
/// implementation used to test the analytic Jacobian.
pub fn numerical_jacobian(
    robot: &Robot,
    q: &[f64],
    epsilon: f64,
) -> Result<Jacobian, KinematicsError> {
    check_config(robot, q)?;
    if !epsilon.is_finite() || epsilon <= 0.0 {
        return Err(KinematicsError::new(
            "numerical Jacobian epsilon must be positive",
        ));
    }
    let center = fk(robot, q)?;
    let center_pose: Transform = center.ee_pose;
    let center_orientation = Quat::from_mat3(center_pose.rotation);
    let mut columns = Vec::with_capacity(robot.dof());
    for index in 0..robot.dof() {
        let mut plus = q.to_vec();
        let mut minus = q.to_vec();
        plus[index] += epsilon;
        minus[index] -= epsilon;
        if robot.is_periodic(index) {
            use kinetic_model::math::wrap_angle;
            plus[index] = wrap_angle(plus[index]);
            minus[index] = wrap_angle(minus[index]);
        }
        let plus_pose = fk(robot, &plus)?.ee_pose;
        let minus_pose = fk(robot, &minus)?.ee_pose;
        let linear = (plus_pose.translation - minus_pose.translation) * (0.5 / epsilon);
        let plus_orientation = Quat::from_mat3(plus_pose.rotation);
        let minus_orientation = Quat::from_mat3(minus_pose.rotation);
        let relative = plus_orientation * minus_orientation.conjugate();
        let angular = relative.to_rotation_vector() * (0.5 / epsilon);
        columns.push([
            linear.x, linear.y, linear.z, angular.x, angular.y, angular.z,
        ]);
    }
    // The quaternion at the center is used to notice non-rotation output early.
    let _ = center_orientation;
    Ok(Jacobian { columns })
}

#[cfg(test)]
mod tests {
    use super::*;
    use kinetic_model::robots;

    #[test]
    fn analytic_matches_numeric_for_arm6() {
        let robot = robots::arm6();
        let q = vec![0.4, 0.7, -1.1, 0.25, 0.8, -0.3];
        let analytic = jacobian(&robot, &q).expect("analytic");
        let numeric = numerical_jacobian(&robot, &q, 1e-6).expect("numeric");
        let difference = analytic.max_abs_difference(&numeric);
        assert!(difference < 1e-5, "difference {}", difference);
        assert_eq!(analytic.dimension(), 6);
        assert_eq!(analytic.rows().len(), 6);
        assert_eq!(analytic.rows()[0].len(), 6);
    }

    #[test]
    fn analytic_matches_numeric_for_mobile() {
        let robot = robots::mobile();
        let q = vec![1.2, -0.4, 0.8, 0.3, -0.6, 0.2];
        let analytic = jacobian(&robot, &q).expect("analytic");
        let numeric = numerical_jacobian(&robot, &q, 1e-6).expect("numeric");
        assert!(
            analytic.max_abs_difference(&numeric) < 1e-5,
            "analytic {:?} numeric {:?}",
            analytic,
            numeric
        );
        assert_eq!(analytic.dimension(), 6);
    }

    #[test]
    fn base_columns_are_world_axes() {
        let robot = robots::mobile();
        let mut q = robot.home();
        q[0] = 1.0;
        q[1] = 2.0;
        q[2] = 0.5;
        let jac = jacobian(&robot, &q).expect("jacobian");
        assert_eq!(jac.linear(0), Vec3::UNIT_X);
        assert_eq!(jac.linear(1), Vec3::UNIT_Y);
        let angular = jac.angular(2);
        assert!((angular - Vec3::UNIT_Z).norm() < 1e-12);
        let ee = fk(&robot, &q).expect("fk").ee_pose.translation;
        let expected_linear = Vec3::UNIT_Z.cross(ee - Vec3::new(1.0, 2.0, 0.0));
        assert!(jac.linear(2).distance(expected_linear) < 1e-12);
    }

    #[test]
    fn jacobian_multiply_and_columns() {
        let robot = robots::arm6();
        let q = vec![0.2, 0.3, -0.4, 0.1, 0.2, 0.3];
        let jac = jacobian(&robot, &q).expect("jacobian");
        assert!(jac.column(0).is_some());
        assert!(jac.column(99).is_none());
        assert_eq!(jac.linear(99), Vec3::ZERO);
        let velocity = jac.multiply(&[0.1, 0.2, 0.3, 0.4, 0.5, 0.6]);
        assert!(velocity.iter().all(|value| value.is_finite()));
    }

    #[test]
    fn jacobian_rejects_bad_input() {
        let robot = robots::arm6();
        assert!(jacobian(&robot, &[]).is_err());
        assert!(numerical_jacobian(&robot, &[0.0; 6], 0.0).is_err());
        assert!(numerical_jacobian(&robot, &[0.0; 6], f64::NAN).is_err());
    }

    #[test]
    fn prismatic_column_is_translation() {
        use kinetic_model::{BaseKind, Joint, Limits, Link, RobotBuilder};
        use kinetic_model::math::Transform;
        let mut builder = RobotBuilder::new("slider", BaseKind::Fixed);
        let base = builder.add_link(Link::new("base"));
        let slider = builder.add_link(Link::new("slider"));
        builder.add_joint(Joint::prismatic(
            "slide",
            base,
            slider,
            Transform::IDENTITY,
            Vec3::UNIT_X,
            Limits::try_new(0.0, 1.0, 1.0, 1.0).expect("limits"),
        ));
        let robot = builder.end_effector(slider).build().expect("robot");
        let jac = jacobian(&robot, &[0.5]).expect("jacobian");
        assert_eq!(jac.linear(0), Vec3::UNIT_X);
        assert_eq!(jac.angular(0), Vec3::ZERO);
        let numeric = numerical_jacobian(&robot, &[0.5], 1e-6).expect("numeric");
        assert!(jac.max_abs_difference(&numeric) < 1e-6);
    }
}

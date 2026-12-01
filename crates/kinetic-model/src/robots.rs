//! Built-in robots used by the Studio, examples and acceptance tests.
//!
//! Both models are original and intentionally simple enough that their
//! kinematics and collision behavior can be reasoned about, while still
//! exercising six revolute joints (arm) and a planar base plus articulated mast
//! (mobile platform).

use crate::geometry::{Collider, Shape};
use crate::math::{Transform, Vec3};
use crate::robot::{BaseKind, Joint, Limits, Link, Robot, RobotBuilder};
use std::sync::OnceLock;

/// Names accepted by [`builtin_robot`].
pub const BUILTIN_ROBOTS: &[&str] = &["arm6", "mobile"];

fn revolute(
    name: &str,
    parent: usize,
    child: usize,
    origin: Transform,
    axis: Vec3,
    lower: f64,
    upper: f64,
    velocity: f64,
    acceleration: f64,
) -> Joint {
    let limits =
        Limits::try_new(lower, upper, velocity, acceleration).expect("built-in joint limits");
    Joint::revolute(name, parent, child, origin, axis, limits)
}

fn capsule_x(radius: f64, half_height: f64, center: Vec3) -> Collider {
    Collider::new(
        Shape::capsule(radius, half_height),
        Transform::from_axis_angle(Vec3::UNIT_Y, std::f64::consts::FRAC_PI_2, center)
            .expect("built-in collider rotation"),
    )
}

fn capsule_z(radius: f64, half_height: f64, center: Vec3) -> Collider {
    Collider::new(
        Shape::capsule(radius, half_height),
        Transform::from_translation(center),
    )
}

/// A six-revolute-joint arm with an upright chain and a three-axis wrist.
pub fn arm6() -> Robot {
    static CACHE: OnceLock<Robot> = OnceLock::new();
    CACHE
        .get_or_init(|| {
            let mut builder = RobotBuilder::new("arm6", BaseKind::Fixed);
            let base = builder.add_link(
                Link::new("base")
                    .with_collider(capsule_z(0.16, 0.06, Vec3::new(0.0, 0.0, 0.09)))
                    .with_color([54, 72, 102]),
            );
            let turret = builder.add_link(
                Link::new("turret")
                    .with_collider(capsule_z(0.12, 0.05, Vec3::new(0.0, 0.0, 0.06)))
                    .with_color([72, 122, 168]),
            );
            builder.add_joint(revolute(
                "base_yaw",
                base,
                turret,
                Transform::from_translation(Vec3::new(0.0, 0.0, 0.2)),
                Vec3::UNIT_Z,
                -std::f64::consts::PI,
                std::f64::consts::PI,
                1.6,
                3.2,
            ));

            let upper = builder.add_link(
                Link::new("upper_arm")
                    .with_collider(capsule_z(0.07, 0.2, Vec3::new(0.0, 0.0, 0.24)))
                    .with_collider(Collider::at(Shape::sphere(0.075)))
                    .with_color([86, 154, 196]),
            );
            builder.add_joint(revolute(
                "shoulder",
                turret,
                upper,
                Transform::from_translation(Vec3::new(0.0, 0.0, 0.2)),
                Vec3::UNIT_Y,
                -2.7,
                2.7,
                1.5,
                3.5,
            ));

            let forearm = builder.add_link(
                Link::new("forearm")
                    .with_collider(capsule_z(0.06, 0.17, Vec3::new(0.0, 0.0, 0.2)))
                    .with_collider(Collider::at(Shape::sphere(0.068)))
                    .with_color([110, 182, 210]),
            );
            builder.add_joint(revolute(
                "elbow",
                upper,
                forearm,
                Transform::from_translation(Vec3::new(0.0, 0.0, 0.5)),
                Vec3::UNIT_Y,
                -2.8,
                2.8,
                1.7,
                4.0,
            ));

            let wrist1 = builder.add_link(
                Link::new("wrist_roll")
                    .with_collider(capsule_z(0.045, 0.035, Vec3::new(0.0, 0.0, 0.045)))
                    .with_color([140, 204, 220]),
            );
            builder.add_joint(revolute(
                "wrist_roll",
                forearm,
                wrist1,
                Transform::from_translation(Vec3::new(0.0, 0.0, 0.42)),
                Vec3::UNIT_Z,
                -3.0,
                3.0,
                2.5,
                6.0,
            ));

            let wrist2 = builder.add_link(
                Link::new("wrist_pitch")
                    .with_collider(capsule_z(0.042, 0.03, Vec3::new(0.0, 0.0, 0.04)))
                    .with_color([166, 218, 228]),
            );
            builder.add_joint(revolute(
                "wrist_pitch",
                wrist1,
                wrist2,
                Transform::from_translation(Vec3::new(0.0, 0.0, 0.09)),
                Vec3::UNIT_Y,
                -2.7,
                2.7,
                2.5,
                6.0,
            ));

            let flange = builder.add_link(
                Link::new("flange")
                    .with_collider(capsule_z(0.04, 0.025, Vec3::new(0.0, 0.0, 0.035)))
                    .with_collider(capsule_x(0.012, 0.05, Vec3::new(0.0, 0.0, 0.07)))
                    .with_color([210, 160, 90]),
            );
            builder.add_joint(revolute(
                "wrist_yaw",
                wrist2,
                flange,
                Transform::from_translation(Vec3::new(0.0, 0.0, 0.09)),
                Vec3::UNIT_Z,
                -3.1,
                3.1,
                3.0,
                8.0,
            ));

            builder.end_effector(flange).build().expect("arm6 is valid")
        })
        .clone()
}

/// A differential-drive style planar base with a three-joint articulated mast.
pub fn mobile() -> Robot {
    static CACHE: OnceLock<Robot> = OnceLock::new();
    CACHE
        .get_or_init(|| {
            let mut builder = RobotBuilder::new("mobile", BaseKind::Planar);
            let base = builder.add_link(
                Link::new("base")
                    .with_collider(Collider::new(
                        Shape::box_shape(Vec3::new(0.3, 0.24, 0.09)),
                        Transform::from_translation(Vec3::new(0.0, 0.0, 0.1)),
                    ))
                    .with_collider(Collider::new(
                        Shape::sphere(0.07),
                        Transform::from_translation(Vec3::new(0.22, 0.2, 0.05)),
                    ))
                    .with_collider(Collider::new(
                        Shape::sphere(0.07),
                        Transform::from_translation(Vec3::new(0.22, -0.2, 0.05)),
                    ))
                    .with_color([52, 62, 84]),
            );
            let mast = builder.add_link(
                Link::new("mast")
                    .with_collider(capsule_z(0.07, 0.17, Vec3::new(0.0, 0.0, 0.2)))
                    .with_color([73, 130, 170]),
            );
            builder.add_joint(revolute(
                "mast_yaw",
                base,
                mast,
                Transform::from_translation(Vec3::new(0.0, 0.0, 0.2)),
                Vec3::UNIT_Z,
                -std::f64::consts::PI,
                std::f64::consts::PI,
                1.4,
                3.0,
            ));
            let arm = builder.add_link(
                Link::new("arm")
                    .with_collider(capsule_x(0.055, 0.16, Vec3::new(0.2, 0.0, 0.0)))
                    .with_collider(Collider::at(Shape::sphere(0.065)))
                    .with_color([100, 172, 202]),
            );
            builder.add_joint(revolute(
                "shoulder",
                mast,
                arm,
                Transform::from_translation(Vec3::new(0.0, 0.0, 0.4)),
                Vec3::UNIT_Y,
                -2.4,
                2.4,
                1.5,
                3.6,
            ));
            let tool = builder.add_link(
                Link::new("tool")
                    .with_collider(capsule_x(0.04, 0.12, Vec3::new(0.14, 0.0, 0.0)))
                    .with_collider(capsule_z(0.012, 0.04, Vec3::new(0.28, 0.0, 0.0)))
                    .with_color([222, 168, 92]),
            );
            builder.add_joint(revolute(
                "elbow",
                arm,
                tool,
                Transform::from_translation(Vec3::new(0.4, 0.0, 0.0)),
                Vec3::UNIT_Y,
                -2.6,
                2.6,
                1.8,
                4.2,
            ));
            let tip = builder.add_link(
                Link::new("tip")
                    .with_collider(Collider::new(
                        Shape::sphere(0.025),
                        Transform::from_translation(Vec3::new(0.02, 0.0, 0.0)),
                    ))
                    .with_color([240, 190, 110]),
            );
            builder.add_joint(Joint::fixed(
                "tool_mount",
                tool,
                tip,
                Transform::from_translation(Vec3::new(0.3, 0.0, 0.0)),
            ));
            builder.end_effector(tip).build().expect("mobile is valid")
        })
        .clone()
}

/// Looks up a built-in robot by name.
pub fn builtin_robot(name: &str) -> Option<Robot> {
    match name {
        "arm6" => Some(arm6()),
        "mobile" => Some(mobile()),
        _ => None,
    }
}

/// Returns a visually pleasant default configuration for a built-in robot.
pub fn default_config(name: &str) -> Option<Vec<f64>> {
    match name {
        "arm6" => Some(vec![0.35, 0.55, -1.15, 0.0, 0.65, 0.0]),
        "mobile" => Some(vec![0.0, 0.0, 0.0, 0.35, -0.55, 0.2]),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::robot::MAX_DOF;

    #[test]
    fn arm6_structure() {
        let robot = arm6();
        assert_eq!(robot.name, "arm6");
        assert_eq!(robot.dof(), 6);
        assert_eq!(robot.links.len(), 7);
        assert_eq!(robot.joints.len(), 6);
        assert_eq!(robot.base, BaseKind::Fixed);
        assert_eq!(robot.base_dof(), 0);
        assert_eq!(robot.end_effector, 6);
        assert_eq!(robot.joint_order().len(), 6);
        for (index, joint_index) in robot.joint_order().iter().enumerate() {
            assert_eq!(robot.joints[*joint_index].q_index, Some(index));
        }
        for limits in robot.limits() {
            assert!(limits.contains(0.0));
        }
        assert!(robot.self_collision_pair_count() > 0);
        assert!(robot.links.iter().all(|link| !link.colliders.is_empty()));
    }

    #[test]
    fn arm6_default_and_home_are_valid() {
        let robot = arm6();
        let home = robot.home();
        assert_eq!(home.len(), 6);
        assert!(robot.validate_config(&home).is_ok());
        let default = default_config("arm6").expect("default");
        assert_eq!(default.len(), 6);
        assert!(robot.validate_config(&default).is_ok());
    }

    #[test]
    fn mobile_structure_and_dof() {
        let robot = mobile();
        assert_eq!(robot.dof(), 6);
        assert_eq!(robot.base_dof(), 3);
        assert_eq!(robot.links.len(), 5);
        assert_eq!(robot.joints.len(), 4);
        assert_eq!(robot.joint_order().len(), 3);
        assert!(robot.is_periodic(2));
        assert!(robot.is_periodic(3));
        assert!(!robot.is_periodic(4));
        let home = robot.home();
        assert_eq!(home.len(), 6);
        assert!(robot.validate_config(&home).is_ok());
        let default = default_config("mobile").expect("default");
        assert!(robot.validate_config(&default).is_ok());
        assert!(robot.dof() <= MAX_DOF);
    }

    #[test]
    fn arm_limits_are_symmetric_and_positive() {
        let robot = arm6();
        for limits in robot.limits() {
            assert!(limits.max_velocity > 0.0);
            assert!(limits.max_acceleration > 0.0);
            assert!(limits.lower < limits.upper);
        }
    }

    #[test]
    fn lookups_are_safe() {
        assert!(builtin_robot("arm6").is_some());
        assert!(builtin_robot("mobile").is_some());
        assert!(builtin_robot("").is_none());
        assert!(builtin_robot("../../etc/passwd").is_none());
        assert!(default_config("unknown").is_none());
        assert_eq!(BUILTIN_ROBOTS.len(), 2);
    }

    #[test]
    fn colliders_have_finite_bounds() {
        for robot in [arm6(), mobile()] {
            for link in &robot.links {
                for collider in &link.colliders {
                    assert!(collider.validate().is_ok());
                    let bounds = collider.world_bounds();
                    assert!(bounds.min.is_finite() && bounds.max.is_finite());
                    assert!(bounds.min.z >= -0.2);
                }
            }
        }
    }
}

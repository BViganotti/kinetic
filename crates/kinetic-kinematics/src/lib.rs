//! Forward, inverse and differential kinematics for Kinetic.
//!
//! The implementation uses only planar rotations, rigid transforms and a small
//! dense linear solve. IK is damped least squares with deterministic restarts;
//! residual reporting is part of the public result, not an afterthought.

pub mod error;
pub mod fk;
pub mod ik;
pub mod jacobian;

pub use error::KinematicsError;
pub use fk::{base_pose, check_config, end_effector_pose, fk, FkResult, JointFrame};
pub use ik::{solve, solve_home, IkOptions, IkSolution};
pub use jacobian::{jacobian, numerical_jacobian, Jacobian};

//! Forward, inverse and differential kinematics for Kinetic.

pub mod error;
pub mod fk;
pub mod jacobian;

pub use error::KinematicsError;
pub use fk::{base_pose, check_config, end_effector_pose, fk, FkResult, JointFrame};
pub use jacobian::{jacobian, numerical_jacobian, Jacobian};

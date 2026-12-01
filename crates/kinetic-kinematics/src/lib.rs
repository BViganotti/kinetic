//! Forward, inverse and differential kinematics for Kinetic.

pub mod error;
pub mod fk;

pub use error::KinematicsError;
pub use fk::{base_pose, check_config, end_effector_pose, fk, FkResult, JointFrame};

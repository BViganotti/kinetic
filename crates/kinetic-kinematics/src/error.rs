//! Kinematics error type.

use std::fmt;

/// An error produced while evaluating kinematics or an IK request.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct KinematicsError {
    pub message: String,
}

impl KinematicsError {
    pub fn new(message: impl Into<String>) -> KinematicsError {
        KinematicsError {
            message: message.into(),
        }
    }
}

impl fmt::Display for KinematicsError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(&self.message)
    }
}

impl std::error::Error for KinematicsError {}

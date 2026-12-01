//! Robot, geometry and transform model for Kinetic.
//!
//! The model is intentionally explicit: a robot is a validated kinematic tree
//! of links and joints, and every geometric primitive carries dimensions that
//! are checked before it is used by kinematics, collision or rendering.

pub mod error;
pub mod geometry;
pub mod math;
pub mod robot;

pub use error::{ModelError, ModelResult};

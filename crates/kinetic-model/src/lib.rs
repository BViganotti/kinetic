//! Robot, geometry and transform model for Kinetic.
//!
//! The model is intentionally explicit: a robot is a validated kinematic tree
//! of links and joints, and every geometric primitive carries dimensions that
//! are checked before it is used by kinematics, collision or rendering.

pub mod error;
pub mod geometry;
pub mod math;
pub mod rng;
pub mod robot;
pub mod robots;

pub use error::{ModelError, ModelResult};
pub use geometry::{Aabb, Collider, Mesh, Shape};
pub use math::{Mat3, Pose, Quat, Transform, Vec2, Vec3};
pub use rng::Rng;
pub use robot::{BaseKind, Joint, JointKind, Limits, Link, Robot, RobotBuilder};

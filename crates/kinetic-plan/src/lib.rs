//! Motion planning, smoothing and time parameterization for Kinetic.

pub mod error;
pub mod space;

pub use error::PlanError;
pub use space::{
    CollisionSpace, MotionSpace, DEFAULT_EDGE_RESOLUTION, MAX_EDGE_SAMPLES,
};

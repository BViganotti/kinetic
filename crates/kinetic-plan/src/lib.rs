//! Motion planning, smoothing and time parameterization for Kinetic.

pub mod error;
pub mod planner;
pub mod rrt;
pub mod space;

pub use error::PlanError;
pub use planner::{path_length, PlanResult, PlanStats};
pub use rrt::{plan as plan_rrt, RrtOptions};
pub use space::{
    CollisionSpace, MotionSpace, DEFAULT_EDGE_RESOLUTION, MAX_EDGE_SAMPLES,
};

//! Motion planning, smoothing and time parameterization for Kinetic.

pub mod error;
pub mod pipeline;
pub mod planner;
pub mod prm;
pub mod grid;
pub mod rrt;
pub mod rrt_star;
pub mod smooth;
pub mod space;
pub mod task;
pub mod trajectory;

pub use error::PlanError;
pub use grid::GridSpace;
pub use pipeline::{
    check_result, run as run_pipeline, PipelineOptions, PipelineResult, PlannerSelection,
};
pub use planner::{path_length, PlanResult, PlanStats};
pub use task::{follow_path, pick_place, reach, TaskOptions, TaskResult, TaskStage};
pub use trajectory::{
    time_parameterize, validate_trajectory, TimeOptions, Trajectory, TrajectorySample,
    TrajectoryValidation, MAX_TRAJECTORY_SAMPLES,
};
pub use smooth::{blend_path, shortcut_path, smooth_path, SmoothOptions, SmoothResult};
pub use rrt::{plan as plan_rrt, RrtOptions};
pub use prm::{plan as plan_prm, PrmOptions};
pub use rrt_star::{plan as plan_rrt_star, RrtStarOptions};
pub use space::{
    CollisionSpace, MotionSpace, DEFAULT_EDGE_RESOLUTION, MAX_EDGE_SAMPLES,
};

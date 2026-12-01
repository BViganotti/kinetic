//! End-to-end planning pipeline: plan, smooth, validate, time-parameterize.

use crate::error::PlanError;
use crate::planner::{elapsed_ms, timer, PlanResult};
use crate::prm::{plan as plan_prm, PrmOptions};
use crate::rrt::{plan as plan_rrt, RrtOptions};
use crate::rrt_star::{plan as plan_rrt_star, RrtStarOptions};
use crate::smooth::{smooth_path, SmoothOptions, SmoothResult};
use crate::space::MotionSpace;
use crate::trajectory::{time_parameterize, TimeOptions, Trajectory, TrajectoryValidation};
use kinetic_model::robot::Robot;

/// The planner to use in the pipeline.
#[derive(Clone, Debug)]
pub enum PlannerSelection {
    Rrt(RrtOptions),
    RrtStar(RrtStarOptions),
    Prm(PrmOptions),
}

impl PlannerSelection {
    pub fn name(&self) -> &'static str {
        match self {
            PlannerSelection::Rrt(_) => "rrt",
            PlannerSelection::RrtStar(_) => "rrt_star",
            PlannerSelection::Prm(_) => "prm",
        }
    }
}

/// Full pipeline settings.
#[derive(Clone, Debug)]
pub struct PipelineOptions {
    pub planner: PlannerSelection,
    pub smooth: SmoothOptions,
    pub time: TimeOptions,
    /// Resolution used to re-validate the final path before timing it.
    pub final_validation_resolution: f64,
}

impl Default for PipelineOptions {
    fn default() -> PipelineOptions {
        PipelineOptions {
            planner: PlannerSelection::RrtStar(RrtStarOptions::default()),
            smooth: SmoothOptions::default(),
            time: TimeOptions::default(),
            final_validation_resolution: 0.02,
        }
    }
}

/// Result of the full pipeline. `success` is true only when planning, final path
/// validation, and trajectory validation all passed.
#[derive(Clone, Debug)]
pub struct PipelineResult {
    pub success: bool,
    pub message: String,
    pub plan: PlanResult,
    pub smooth: Option<SmoothResult>,
    pub trajectory: Option<Trajectory>,
    pub trajectory_validation: Option<TrajectoryValidation>,
    pub path_valid: bool,
    pub total_elapsed_ms: f64,
}

/// Runs planner, smoother and time parameterizer in sequence.
pub fn run(
    space: &mut dyn MotionSpace,
    robot: &Robot,
    start: &[f64],
    goal: &[f64],
    options: &PipelineOptions,
) -> PipelineResult {
    let started = timer();
    let plan = match &options.planner {
        PlannerSelection::Rrt(settings) => plan_rrt(space, start, goal, settings.clone()),
        PlannerSelection::RrtStar(settings) => plan_rrt_star(space, start, goal, settings.clone()),
        PlannerSelection::Prm(settings) => plan_prm(space, start, goal, settings.clone()),
    };
    if !plan.success {
        return PipelineResult {
            success: false,
            message: plan.message.clone(),
            plan,
            smooth: None,
            trajectory: None,
            trajectory_validation: None,
            path_valid: false,
            total_elapsed_ms: elapsed_ms(started),
        };
    }
    let smooth = match smooth_path(space, &plan.path, options.smooth.clone()) {
        Ok(result) => result,
        Err(error) => {
            return PipelineResult {
                success: false,
                message: format!("smoothing failed: {}", error.message),
                plan,
                smooth: None,
                trajectory: None,
                trajectory_validation: None,
                path_valid: false,
                total_elapsed_ms: elapsed_ms(started),
            }
        }
    };
    let resolution = if options.final_validation_resolution.is_finite()
        && options.final_validation_resolution > 0.0
    {
        options.final_validation_resolution
    } else {
        0.02
    };
    let chosen_path = if smooth.valid && space.path_is_valid(&smooth.path, resolution) {
        smooth.path.clone()
    } else {
        plan.path.clone()
    };
    let path_valid = space.path_is_valid(&chosen_path, resolution);
    if !path_valid {
        return PipelineResult {
            success: false,
            message: "final path failed collision validation".to_owned(),
            plan,
            smooth: Some(smooth),
            trajectory: None,
            trajectory_validation: None,
            path_valid,
            total_elapsed_ms: elapsed_ms(started),
        };
    }
    let trajectory = match time_parameterize(robot, &chosen_path, options.time.clone()) {
        Ok(trajectory) => trajectory,
        Err(error) => {
            return PipelineResult {
                success: false,
                message: format!("time parameterization failed: {}", error.message),
                plan,
                smooth: Some(smooth),
                trajectory: None,
                trajectory_validation: None,
                path_valid,
                total_elapsed_ms: elapsed_ms(started),
            }
        }
    };
    let validation = trajectory.validate();
    let success = validation.valid;
    let message = if success {
        String::new()
    } else {
        "trajectory validation failed".to_owned()
    };
    if success {
        let mut plan = plan;
        plan.stats.path_length = crate::planner::path_length(&smooth.path);
        plan.stats.waypoints = smooth.path.len();
        return PipelineResult {
            success,
            message,
            plan,
            smooth: Some(smooth),
            trajectory: Some(trajectory),
            trajectory_validation: Some(validation),
            path_valid,
            total_elapsed_ms: elapsed_ms(started),
        };
    }
    PipelineResult {
        success,
        message,
        plan,
        smooth: Some(smooth),
        trajectory: Some(trajectory),
        trajectory_validation: Some(validation),
        path_valid,
        total_elapsed_ms: elapsed_ms(started),
    }
}

/// A validation report for a pipeline result, useful to callers that want to
/// enforce acceptance gates without re-running the planners.
pub fn check_result(result: &PipelineResult) -> Result<(), PlanError> {
    if !result.success {
        return Err(PlanError::new(result.message.clone()));
    }
    if !result.path_valid {
        return Err(PlanError::new("path is not collision-free"));
    }
    match &result.trajectory_validation {
        Some(validation) if validation.valid => Ok(()),
        Some(validation) => Err(PlanError::new(format!(
            "trajectory invalid: {:?}",
            validation.violations
        ))),
        None => Err(PlanError::new("pipeline did not produce a trajectory")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::space::CollisionSpace;
    use kinetic_collision::{CollisionOptions, CollisionWorld, WorldObject};
    use kinetic_model::geometry::Shape;
    use kinetic_model::math::{Transform, Vec3};
    use kinetic_model::robots;

    fn options() -> PipelineOptions {
        PipelineOptions {
            planner: PlannerSelection::RrtStar(RrtStarOptions {
                rrt: RrtOptions {
                    max_iterations: 8_000,
                    step_size: 0.4,
                    goal_bias: 0.15,
                    seed: 5,
                    edge_resolution: 0.02,
                    goal_connect_radius: 0.7,
                    ..RrtOptions::default()
                },
                rewire_radius: 0.7,
                extra_iterations: 80,
            }),
            final_validation_resolution: 0.02,
            ..PipelineOptions::default()
        }
    }

    #[test]
    fn empty_world_pipeline_succeeds() {
        let robot = robots::arm6();
        let mut space = CollisionSpace::from_robot(robot.clone());
        let start = robot.home();
        let mut goal = start.clone();
        goal[1] = 0.6;
        goal[2] = -0.8;
        let result = run(&mut space, &robot, &start, &goal, &options());
        assert!(result.success, "{}", result.message);
        assert!(result.path_valid);
        let trajectory = result.trajectory.as_ref().expect("trajectory");
        assert!(trajectory.validate().valid);
        check_result(&result).expect("acceptance");
    }

    #[test]
    fn obstacle_world_pipeline_succeeds() {
        let robot = robots::arm6();
        let obstacle = WorldObject::fixed(
            "panel",
            Shape::box_shape(Vec3::new(0.15, 0.4, 0.3)),
            Transform::from_translation(Vec3::new(0.9, 0.0, 0.9)),
        )
        .expect("object");
        let world = CollisionWorld::new(vec![obstacle]).expect("world");
        let mut space = CollisionSpace::new(
            robot.clone(),
            world,
            CollisionOptions {
                margin: 0.01,
                ..CollisionOptions::default()
            },
        );
        let start = robot.home();
        let mut goal = start.clone();
        goal[1] = -0.9;
        goal[2] = 1.1;
        let result = run(&mut space, &robot, &start, &goal, &options());
        assert!(result.success, "{}", result.message);
        assert!(space.path_is_valid(&result.smooth.as_ref().unwrap().path, 0.02));
    }

    #[test]
    fn failing_planner_reports_failure() {
        let robot = robots::arm6();
        let mut space = CollisionSpace::from_robot(robot.clone());
        let start = robot.home();
        let mut goal = start.clone();
        goal[1] = 9.0;
        let mut settings = options();
        settings.planner = PlannerSelection::Rrt(RrtOptions {
            max_iterations: 1,
            max_nodes: 2,
            ..RrtOptions::default()
        });
        let result = run(&mut space, &robot, &start, &goal, &settings);
        assert!(!result.success);
        assert!(!result.message.is_empty());
        assert!(result.trajectory.is_none());
    }

    #[test]
    fn deterministic_pipeline_for_seed() {
        let robot = robots::arm6();
        let mut a = CollisionSpace::from_robot(robot.clone());
        let mut b = CollisionSpace::from_robot(robot.clone());
        let start = robot.home();
        let mut goal = start.clone();
        goal[2] = -1.0;
        let first = run(&mut a, &robot, &start, &goal, &options());
        let second = run(&mut b, &robot, &start, &goal, &options());
        assert!(first.success && second.success);
        assert_eq!(
            first.smooth.as_ref().map(|smooth| &smooth.path),
            second.smooth.as_ref().map(|smooth| &smooth.path)
        );
        assert_eq!(
            first
                .trajectory
                .as_ref()
                .map(|trajectory| &trajectory.samples),
            second
                .trajectory
                .as_ref()
                .map(|trajectory| &trajectory.samples)
        );
    }
}

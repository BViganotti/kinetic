//! Task scripts: reach, pick/place and follow-path.
//!
//! Tasks compose IK, planning, smoothing and time parameterization. A task only
//! reports success when every IK stage reached its tolerance, every planned
//! segment is collision-free at a fine resolution, and the final trajectory
//! passes validation.

use crate::pipeline::{run as run_pipeline, PipelineOptions};
use crate::smooth::{smooth_path, SmoothOptions};
use crate::space::{CollisionSpace, MotionSpace};
use crate::trajectory::{time_parameterize, TimeOptions, Trajectory, TrajectoryValidation};
use kinetic_kinematics::{solve, IkOptions, IkSolution};
use kinetic_model::math::{Pose, Quat, Vec3};
use kinetic_model::robot::Robot;

/// Maximum IK stages accepted by one task.
pub const MAX_TASK_STAGES: usize = 32;

/// Options shared by task scripts.
#[derive(Clone, Debug)]
pub struct TaskOptions {
    pub ik: IkOptions,
    pub pipeline: PipelineOptions,
    pub smoothing: SmoothOptions,
    pub time: TimeOptions,
    /// Height above grasp/place points for approach and retreat stages.
    pub approach_height: f64,
    /// Validation resolution for the stitched path.
    pub validation_resolution: f64,
}

impl Default for TaskOptions {
    fn default() -> TaskOptions {
        TaskOptions {
            ik: IkOptions::default(),
            pipeline: PipelineOptions::default(),
            smoothing: SmoothOptions::default(),
            time: TimeOptions::default(),
            approach_height: 0.18,
            validation_resolution: 0.02,
        }
    }
}

/// One resolved waypoint in a task.
#[derive(Clone, Debug)]
pub struct TaskStage {
    pub name: String,
    pub pose: Pose,
    pub q: Vec<f64>,
    pub position_error: f64,
    pub orientation_error: f64,
    pub reached: bool,
}

/// Result of a task script.
#[derive(Clone, Debug)]
pub struct TaskResult {
    pub success: bool,
    pub message: String,
    pub stages: Vec<TaskStage>,
    pub path: Vec<Vec<f64>>,
    pub trajectory: Option<Trajectory>,
    pub validation: Option<TrajectoryValidation>,
}

impl TaskResult {
    fn failure(message: impl Into<String>, stages: Vec<TaskStage>) -> TaskResult {
        TaskResult {
            success: false,
            message: message.into(),
            stages,
            path: Vec::new(),
            trajectory: None,
            validation: None,
        }
    }
}

fn down_orientation() -> Quat {
    Quat::from_axis_angle(Vec3::UNIT_Y, std::f64::consts::PI).unwrap_or(Quat::IDENTITY)
}

fn stage_from_solution(name: &str, pose: Pose, solution: &IkSolution) -> TaskStage {
    TaskStage {
        name: name.to_owned(),
        pose,
        q: solution.q.clone(),
        position_error: solution.position_error,
        orientation_error: solution.orientation_error,
        reached: solution.success,
    }
}

fn solve_stage(
    robot: &Robot,
    start: &[f64],
    name: &str,
    target: Pose,
    options: &TaskOptions,
) -> (TaskStage, bool) {
    let solution = match solve(robot, target, start, options.ik) {
        Ok(solution) => solution,
        Err(_) => {
            return (
                TaskStage {
                    name: name.to_owned(),
                    pose: target,
                    q: start.to_vec(),
                    position_error: f64::INFINITY,
                    orientation_error: f64::INFINITY,
                    reached: false,
                },
                false,
            );
        }
    };
    let stage = stage_from_solution(name, target, &solution);
    (stage, solution.success)
}

fn stitch(
    space: &mut CollisionSpace,
    robot: &Robot,
    start: &[f64],
    targets: &[TaskStage],
    options: &TaskOptions,
) -> Result<Vec<Vec<f64>>, String> {
    if targets.is_empty() || targets.len() > MAX_TASK_STAGES {
        return Err("task needs between 1 and 32 stages".to_owned());
    }
    let mut path = vec![start.to_vec()];
    let mut current = start.to_vec();
    for stage in targets {
        if !stage.reached {
            return Err(format!(
                "stage `{}` did not reach its IK target",
                stage.name
            ));
        }
        if space.distance(&current, &stage.q) <= 1e-9 {
            continue;
        }
        if space.edge_is_valid(&current, &stage.q, options.validation_resolution) {
            path.push(stage.q.clone());
            current = stage.q.clone();
            continue;
        }
        let result = run_pipeline(space, robot, &current, &stage.q, &options.pipeline);
        if !result.success {
            return Err(format!(
                "planning to stage `{}` failed: {}",
                stage.name, result.message
            ));
        }
        let segment = result
            .smooth
            .as_ref()
            .map(|smooth| smooth.path.clone())
            .unwrap_or_else(|| result.plan.path.clone());
        for point in segment.into_iter().skip(1) {
            path.push(point);
        }
        current = stage.q.clone();
    }
    Ok(path)
}

fn finish(
    space: &mut CollisionSpace,
    robot: &Robot,
    stages: Vec<TaskStage>,
    path: Vec<Vec<f64>>,
    options: &TaskOptions,
) -> TaskResult {
    if path.len() < 2 {
        return TaskResult::failure("task path has no motion", stages);
    }
    if !space.path_is_valid(&path, options.validation_resolution) {
        return TaskResult::failure("task path is not collision-free", stages);
    }
    let smoothed = match smooth_path(space, &path, options.smoothing.clone()) {
        Ok(result) => result,
        Err(error) => return TaskResult::failure(error.message, stages),
    };
    if !smoothed.valid {
        return TaskResult::failure("smoothed task path failed validation", stages);
    }
    let trajectory = match time_parameterize(robot, &smoothed.path, options.time.clone()) {
        Ok(trajectory) => trajectory,
        Err(error) => {
            return TaskResult::failure(
                format!("task time parameterization failed: {}", error.message),
                stages,
            )
        }
    };
    let validation = trajectory.validate();
    let success = validation.valid;
    let message = if success {
        String::new()
    } else {
        "task trajectory failed validation".to_owned()
    };
    TaskResult {
        success,
        message,
        stages,
        path: smoothed.path,
        trajectory: Some(trajectory),
        validation: Some(validation),
    }
}

/// Solves a reach task to a pose target.
pub fn reach(
    space: &mut CollisionSpace,
    start: &[f64],
    target: Pose,
    options: TaskOptions,
) -> TaskResult {
    let robot = space.robot().clone();
    if start.len() != robot.dof() || !space.is_valid(start) {
        return TaskResult::failure("start configuration is invalid", Vec::new());
    }
    if !target.is_finite() {
        return TaskResult::failure("reach target is not finite", Vec::new());
    }
    let (stage, reached) = solve_stage(&robot, start, "reach", target, &options);
    let stages = vec![stage.clone()];
    if !reached {
        return TaskResult::failure("IK did not reach the target", stages);
    }
    if !space.is_valid(&stage.q) {
        return TaskResult::failure("IK target is in collision", stages);
    }
    let path = match stitch(space, &robot, start, &stages, &options) {
        Ok(path) => path,
        Err(message) => return TaskResult::failure(message, stages),
    };
    finish(space, &robot, stages, path, &options)
}

/// Plans and executes a pick/place task between two world points.
pub fn pick_place(
    space: &mut CollisionSpace,
    start: &[f64],
    object: Vec3,
    place: Vec3,
    options: TaskOptions,
) -> TaskResult {
    let robot = space.robot().clone();
    if start.len() != robot.dof() || !space.is_valid(start) {
        return TaskResult::failure("start configuration is invalid", Vec::new());
    }
    if !object.is_finite() || !place.is_finite() {
        return TaskResult::failure("pick/place points must be finite", Vec::new());
    }
    if options.approach_height <= 0.0 || !options.approach_height.is_finite() {
        return TaskResult::failure("approach height must be positive", Vec::new());
    }
    let orientation = down_orientation();
    let height = options.approach_height;
    let targets = [
        (
            "approach_pick",
            Pose::new(object + Vec3::new(0.0, 0.0, height), orientation),
        ),
        ("grasp", Pose::new(object, orientation)),
        (
            "lift",
            Pose::new(object + Vec3::new(0.0, 0.0, height), orientation),
        ),
        (
            "approach_place",
            Pose::new(place + Vec3::new(0.0, 0.0, height), orientation),
        ),
        ("place", Pose::new(place, orientation)),
        (
            "retreat",
            Pose::new(place + Vec3::new(0.0, 0.0, height), orientation),
        ),
    ];
    let mut stages = Vec::new();
    let mut current = start.to_vec();
    for (name, pose) in targets {
        let (stage, reached) = solve_stage(&robot, &current, name, pose, &options);
        let reached = reached && space.is_valid(&stage.q);
        stages.push(TaskStage { reached, ..stage });
        if !reached {
            return TaskResult::failure(
                format!("stage `{}` is unreachable or in collision", name),
                stages,
            );
        }
        current = stages.last().expect("stage").q.clone();
        if stages.len() >= MAX_TASK_STAGES {
            return TaskResult::failure("task has too many stages", stages);
        }
    }
    let path = match stitch(space, &robot, start, &stages, &options) {
        Ok(path) => path,
        Err(message) => return TaskResult::failure(message, stages),
    };
    finish(space, &robot, stages, path, &options)
}

/// Solves IK along a sequence of Cartesian waypoints and plans between them.
pub fn follow_path(
    space: &mut CollisionSpace,
    start: &[f64],
    waypoints: &[Pose],
    options: TaskOptions,
) -> TaskResult {
    let robot = space.robot().clone();
    if start.len() != robot.dof() || !space.is_valid(start) {
        return TaskResult::failure("start configuration is invalid", Vec::new());
    }
    if waypoints.is_empty() || waypoints.len() > MAX_TASK_STAGES {
        return TaskResult::failure("follow_path needs between 1 and 32 waypoints", Vec::new());
    }
    let mut stages = Vec::new();
    let mut current = start.to_vec();
    for (index, target) in waypoints.iter().enumerate() {
        if !target.is_finite() {
            return TaskResult::failure(format!("waypoint {} is not finite", index), stages);
        }
        let (stage, reached) = solve_stage(
            &robot,
            &current,
            &format!("waypoint_{}", index),
            *target,
            &options,
        );
        let reached = reached && space.is_valid(&stage.q);
        stages.push(TaskStage { reached, ..stage });
        if !reached {
            return TaskResult::failure(format!("waypoint {} is unreachable", index), stages);
        }
        current = stages.last().expect("stage").q.clone();
    }
    let path = match stitch(space, &robot, start, &stages, &options) {
        Ok(path) => path,
        Err(message) => return TaskResult::failure(message, stages),
    };
    finish(space, &robot, stages, path, &options)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::space::CollisionSpace;
    use kinetic_kinematics::fk;
    use kinetic_model::robots;

    fn options() -> TaskOptions {
        TaskOptions {
            validation_resolution: 0.02,
            smoothing: SmoothOptions {
                edge_resolution: 0.02,
                ..SmoothOptions::default()
            },
            time: TimeOptions {
                path_resolution: 0.03,
                ..TimeOptions::default()
            },
            ..TaskOptions::default()
        }
    }

    #[test]
    fn reach_succeeds_for_a_reachable_pose() {
        let robot = robots::arm6();
        let mut space = CollisionSpace::from_robot(robot.clone());
        let start = robot.home();
        let known = vec![0.4, 0.6, -0.9, 0.2, 0.5, 0.1];
        let target = fk(&robot, &known).expect("fk").ee_pose.to_pose();
        let result = reach(&mut space, &start, target, options());
        assert!(result.success, "{}", result.message);
        assert_eq!(result.stages.len(), 1);
        assert!(result.stages[0].reached);
        assert!(result.trajectory.is_some());
        assert!(result.validation.as_ref().map(|v| v.valid).unwrap_or(false));
    }

    #[test]
    fn unreachable_reach_fails_cleanly() {
        let robot = robots::arm6();
        let mut space = CollisionSpace::from_robot(robot.clone());
        let target = Pose::new(Vec3::new(50.0, 0.0, 0.0), Quat::IDENTITY);
        let result = reach(&mut space, &robot.home(), target, options());
        assert!(!result.success);
        assert!(result.path.is_empty());
        assert!(result.trajectory.is_none());
    }

    #[test]
    fn pick_place_succeeds_between_reachable_points() {
        let robot = robots::arm6();
        let mut space = CollisionSpace::from_robot(robot.clone());
        let start = robot.home();
        let grasp_q = vec![0.0, 0.5, 1.0, 0.0, 1.6416, 0.0];
        let place_q = vec![0.35, 0.5, 1.0, 0.0, 1.6416, 0.0];
        let object = fk(&robot, &grasp_q).expect("fk").ee_pose.translation;
        let place = fk(&robot, &place_q).expect("fk").ee_pose.translation;
        let result = pick_place(&mut space, &start, object, place, options());
        assert!(result.success, "{}", result.message);
        assert_eq!(result.stages.len(), 6);
        assert!(result.stages.iter().all(|stage| stage.reached));
        assert!(result.trajectory.is_some());
    }

    #[test]
    fn follow_path_uses_each_waypoint() {
        let robot = robots::arm6();
        let mut space = CollisionSpace::from_robot(robot.clone());
        let start = robot.home();
        let first = fk(&robot, &[0.2, 0.5, -0.8, 0.0, 0.5, 0.0])
            .expect("fk")
            .ee_pose
            .to_pose();
        let second = fk(&robot, &[0.3, 0.4, -0.7, 0.1, 0.6, 0.1])
            .expect("fk")
            .ee_pose
            .to_pose();
        let result = follow_path(&mut space, &start, &[first, second], options());
        assert!(result.success, "{}", result.message);
        assert_eq!(result.stages.len(), 2);
        assert!(result.stages[0].position_error < 1e-6);
    }

    #[test]
    fn malformed_task_inputs_fail() {
        let robot = robots::arm6();
        let mut space = CollisionSpace::from_robot(robot.clone());
        assert!(!reach(&mut space, &[], Pose::IDENTITY, options()).success);
        assert!(
            !reach(
                &mut space,
                &robot.home(),
                Pose::new(Vec3::splat(f64::NAN), Quat::IDENTITY),
                options()
            )
            .success
        );
        assert!(!follow_path(&mut space, &robot.home(), &[], options()).success);
        assert!(
            !pick_place(
                &mut space,
                &robot.home(),
                Vec3::splat(f64::NAN),
                Vec3::ZERO,
                options()
            )
            .success
        );
    }
}

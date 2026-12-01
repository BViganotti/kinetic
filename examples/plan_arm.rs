//! Headless example: load a scene, plan, smooth, time-parameterize and report.

use kinetic_model::robots;
use kinetic_plan::run_pipeline;
use kinetic_studio::scene::{GoalSpec, Scenario};

fn main() {
    let text = include_str!("scenes/arm6_reach.json");
    let scenario = Scenario::from_json(text).expect("scene");
    let robot = scenario.robot.clone();
    let mut space = scenario.space();
    let start = scenario.spec.q.clone();
    let goal = match &scenario.spec.goal {
        GoalSpec::Joints(q) => q.clone(),
        GoalSpec::Pose(target) => {
            let solution = kinetic_kinematics::solve_home(
                &robot,
                *target,
                kinetic_kinematics::IkOptions::default(),
            )
            .expect("ik");
            assert!(solution.success, "goal pose is not reachable");
            solution.q
        }
    };
    let options = scenario.pipeline_options();
    let result = run_pipeline(&mut space, &robot, &start, &goal, &options);
    println!("scene: {}", scenario.spec.name);
    println!("success: {}", result.success);
    println!("message: {}", result.message);
    println!(
        "path waypoints: {}",
        result.smooth.as_ref().map(|s| s.path.len()).unwrap_or(0)
    );
    if let Some(validation) = &result.trajectory_validation {
        println!(
            "trajectory valid={} velocity_ratio={:.3} acceleration_ratio={:.3}",
            validation.valid, validation.max_velocity_ratio, validation.max_acceleration_ratio
        );
    }
    if let Some(trajectory) = &result.trajectory {
        println!(
            "duration: {:.3}s, samples: {}",
            trajectory.duration,
            trajectory.len()
        );
    }
    println!(
        "joint limits: {}",
        robots::default_config("arm6").map(|q| q.len()).unwrap_or(0)
    );
}

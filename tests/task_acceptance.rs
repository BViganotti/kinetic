//! Acceptance: task scripts compose IK, planning and trajectories reliably.

use kinetic_collision::CollisionOptions;
use kinetic_kinematics::fk;
use kinetic_kinematics::IkOptions;
use kinetic_model::rng::Rng;
use kinetic_model::robots;
use kinetic_plan::space::CollisionSpace;
use kinetic_plan::task::{follow_path, reach, TaskOptions};

fn options() -> TaskOptions {
    TaskOptions {
        ik: IkOptions {
            restarts: 24,
            tolerance: 1e-7,
            ..IkOptions::default()
        },
        ..TaskOptions::default()
    }
}

#[test]
fn twenty_reach_tasks_converge_and_time_parameterize() {
    let robot = robots::arm6();
    let mut space = CollisionSpace::new(
        robot.clone(),
        kinetic_collision::CollisionWorld::empty(),
        CollisionOptions::default(),
    );
    let start = robot.home();
    let limits = robot.limits().to_vec();
    let mut rng = Rng::new(0x7a5c);
    let mut solved = 0usize;
    for case in 0..20 {
        let mut q = vec![0.0; robot.dof()];
        for (joint, limit) in limits.iter().enumerate() {
            let margin = (limit.upper - limit.lower) * 0.12;
            q[joint] = rng.range(limit.lower + margin, limit.upper - margin);
        }
        let target = fk(&robot, &q).expect("fk").ee_pose.to_pose();
        let result = reach(&mut space, &start, target, options());
        assert!(result.success, "case {}: {}", case, result.message);
        assert!(result.validation.as_ref().map(|v| v.valid).unwrap_or(false));
        let trajectory = result.trajectory.as_ref().expect("trajectory");
        assert!(trajectory.validate().valid);
        assert!(trajectory.duration > 0.0);
        solved += 1;
    }
    assert_eq!(solved, 20);
}

#[test]
fn follow_path_task_hits_all_waypoints() {
    let robot = robots::arm6();
    let mut space = CollisionSpace::new(
        robot.clone(),
        kinetic_collision::CollisionWorld::empty(),
        CollisionOptions::default(),
    );
    let waypoints = [
        fk(&robot, &[0.15, 0.55, -0.9, 0.1, 0.5, 0.1])
            .expect("fk")
            .ee_pose
            .to_pose(),
        fk(&robot, &[0.25, 0.45, -0.8, 0.15, 0.6, 0.2])
            .expect("fk")
            .ee_pose
            .to_pose(),
        fk(&robot, &[0.35, 0.4, -0.7, 0.2, 0.55, 0.1])
            .expect("fk")
            .ee_pose
            .to_pose(),
    ];
    let result = follow_path(&mut space, &robot.home(), &waypoints, options());
    assert!(result.success, "{}", result.message);
    assert_eq!(result.stages.len(), 3);
    assert!(result.stages.iter().all(|stage| stage.reached));
    assert!(result.validation.as_ref().map(|v| v.valid).unwrap_or(false));
}

#[test]
fn unreachable_task_reports_failure() {
    let robot = robots::arm6();
    let mut space = CollisionSpace::new(
        robot.clone(),
        kinetic_collision::CollisionWorld::empty(),
        CollisionOptions::default(),
    );
    let target = kinetic_model::math::Pose::from_xyz_rpy(20.0, 0.0, 20.0, 0.0, 0.0, 0.0);
    let result = reach(&mut space, &robot.home(), target, options());
    assert!(!result.success);
    assert!(result.trajectory.is_none());
    assert!(result.message.contains("IK"));
}

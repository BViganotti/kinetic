//! Acceptance: time-parameterized trajectories are continuous and within limits.

use kinetic_collision::CollisionOptions;
use kinetic_model::rng::Rng;
use kinetic_model::robots;
use kinetic_plan::space::{CollisionSpace, MotionSpace};
use kinetic_plan::trajectory::{time_parameterize, TimeOptions};

#[test]
fn hundred_trajectories_are_continuous_and_bounded() {
    let robot = robots::arm6();
    let space = CollisionSpace::new(
        robot.clone(),
        kinetic_collision::CollisionWorld::empty(),
        CollisionOptions::default(),
    );
    let limits = robot.limits().to_vec();
    let mut rng = Rng::new(0x7_1a9e_c7);
    let mut checked = 0usize;
    for case in 0..100 {
        let mut path = Vec::new();
        for _ in 0..3 {
            let mut q = vec![0.0; robot.dof()];
            for (joint, limit) in limits.iter().enumerate() {
                q[joint] = rng.range(limit.lower * 0.7, limit.upper * 0.7);
            }
            path.push(q);
        }
        assert!(space.path_is_valid(&path, 0.02));
        let trajectory = time_parameterize(
            &robot,
            &path,
            TimeOptions {
                path_resolution: 0.035,
                time_step: 0.03,
                ..TimeOptions::default()
            },
        )
        .expect("trajectory");
        let validation = trajectory.validate();
        assert!(validation.valid, "case {}: {:?}", case, validation);
        assert!(validation.max_velocity_ratio <= 1.02);
        assert!(validation.max_acceleration_ratio <= 1.05);
        assert!(trajectory.duration > 0.0);
        assert!(trajectory.samples.len() >= 2);
        assert_eq!(trajectory.samples[0].time, 0.0);
        assert!((trajectory.samples.last().unwrap().time - trajectory.duration).abs() < 1e-6);
        assert!(trajectory.samples[0]
            .velocity
            .iter()
            .all(|value| value.abs() < 1e-9));
        assert!(trajectory
            .samples
            .last()
            .unwrap()
            .velocity
            .iter()
            .all(|value| value.abs() < 1e-9));
        let mut previous = f64::NEG_INFINITY;
        for sample in &trajectory.samples {
            assert!(sample.time > previous);
            assert!(sample.position.iter().all(|value| value.is_finite()));
            assert!(sample.velocity.iter().all(|value| value.is_finite()));
            previous = sample.time;
        }
        let midpoint = trajectory.duration * 0.5;
        let position = trajectory.position_at(midpoint).expect("position");
        assert_eq!(position.len(), robot.dof());
        assert!(position.iter().all(|value| value.is_finite()));
        checked += 1;
    }
    eprintln!("trajectory acceptance: {}/100 valid", checked);
    assert_eq!(checked, 100);
}

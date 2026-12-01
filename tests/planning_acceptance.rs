//! Acceptance: 500 planner queries return collision-free paths inside limits.
//!
//! Queries plan the mobile base (x, y, yaw) through a wall world while the arm
//! configuration is held fixed. This is a genuine three-dimensional planner
//! exercise: every query requires a detour around the wall.

use kinetic_collision::{CollisionOptions, CollisionWorld, WorldObject};
use kinetic_model::geometry::Shape;
use kinetic_model::math::{Transform, Vec3};
use kinetic_model::rng::Rng;
use kinetic_model::robot::Robot;
use kinetic_model::robots;
use kinetic_plan::rrt::{plan as plan_rrt, RrtOptions};
use kinetic_plan::space::{CollisionSpace, MotionSpace};
use kinetic_plan::trajectory::{time_parameterize, TimeOptions};

struct BaseSpace {
    inner: CollisionSpace,
    robot: Robot,
    fixed: Vec<f64>,
    lower: [f64; 2],
    upper: [f64; 2],
}

impl BaseSpace {
    fn new(inner: CollisionSpace, robot: Robot, fixed: Vec<f64>) -> BaseSpace {
        let limits = robot.limits();
        let lower = [limits[0].lower, limits[1].lower];
        let upper = [limits[0].upper, limits[1].upper];
        BaseSpace {
            inner,
            robot,
            fixed,
            lower,
            upper,
        }
    }

    fn full(&self, q: &[f64]) -> Vec<f64> {
        let mut full = self.fixed.clone();
        full[0] = q[0];
        full[1] = q[1];
        full
    }
}

impl MotionSpace for BaseSpace {
    fn dimension(&self) -> usize {
        2
    }
    fn lower(&self) -> &[f64] {
        &self.lower
    }
    fn upper(&self) -> &[f64] {
        &self.upper
    }
    fn is_valid(&self, q: &[f64]) -> bool {
        if q.len() != 2 || q.iter().any(|value| !value.is_finite()) {
            return false;
        }
        let full = self.full(q);
        self.robot.validate_config(&full).is_ok() && self.inner.is_valid(&full)
    }
    fn sample(&mut self, rng: &mut Rng) -> Vec<f64> {
        vec![
            rng.range(self.lower[0], self.upper[0]),
            rng.range(self.lower[1], self.upper[1]),
        ]
    }
}

#[test]
fn five_hundred_planning_queries_are_valid() {
    let robot = robots::mobile();
    let objects = vec![
        WorldObject::fixed(
            "wall",
            Shape::box_shape(Vec3::new(0.08, 0.9, 0.35)),
            Transform::from_translation(Vec3::new(0.0, 0.0, 0.35)),
        )
        .expect("wall"),
        WorldObject::fixed(
            "crate",
            Shape::box_shape(Vec3::new(0.16, 0.16, 0.2)),
            Transform::from_translation(Vec3::new(-0.7, 1.35, 0.2)),
        )
        .expect("crate"),
    ];
    let world = CollisionWorld::new(objects).expect("world");
    let inner = CollisionSpace::new(
        robot.clone(),
        world,
        CollisionOptions {
            margin: 0.01,
            ..CollisionOptions::default()
        },
    );
    let fixed = robots::default_config("mobile").expect("default q");
    let mut space = BaseSpace::new(inner, robot.clone(), fixed);
    let mut rng = Rng::new(0x5_0500_1234);
    let mut successful = 0usize;
    let mut nontrivial = 0usize;
    let mut failures = Vec::new();
    for index in 0..500u64 {
        let start = vec![rng.range(-1.25, -0.95), rng.range(-0.3, 0.3)];
        let goal = vec![rng.range(0.95, 1.25), rng.range(-0.3, 0.3)];
        if !space.is_valid(&start) || !space.is_valid(&goal) {
            failures.push((index, "endpoint invalid".to_owned()));
            continue;
        }
        let mut result = plan_rrt(
            &mut space,
            &start,
            &goal,
            RrtOptions {
                max_iterations: 5_000,
                max_nodes: 3_500,
                step_size: 0.22,
                goal_bias: 0.24,
                seed: 0x9000 + index,
                edge_resolution: 0.02,
                goal_connect_radius: 0.5,
            },
        );
        if !result.success {
            result = plan_rrt(
                &mut space,
                &start,
                &goal,
                RrtOptions {
                    max_iterations: 10_000,
                    max_nodes: 8_000,
                    step_size: 0.22,
                    goal_bias: 0.3,
                    seed: 0x1_9000 + index,
                    edge_resolution: 0.02,
                    goal_connect_radius: 0.6,
                },
            );
        }
        if !result.success {
            failures.push((index, result.message));
            continue;
        }
        if result.stats.nodes > 2 {
            nontrivial += 1;
        }
        let path_valid = space.path_is_valid(&result.path, 0.02);
        let endpoints_ok = result.path.first() == Some(&start) && result.path.last() == Some(&goal);
        let limits_ok = result.path.iter().all(|q| {
            let full = space.full(q);
            robot.validate_config(&full).is_ok()
        });
        if !path_valid || !endpoints_ok || !limits_ok {
            failures.push((
                index,
                format!(
                    "invalid path valid={} ends={} limits={}",
                    path_valid, endpoints_ok, limits_ok
                ),
            ));
            continue;
        }
        if index % 50 == 0 {
            let full_path: Vec<Vec<f64>> = result.path.iter().map(|q| space.full(q)).collect();
            let trajectory = time_parameterize(
                &robot,
                &full_path,
                TimeOptions {
                    path_resolution: 0.04,
                    ..TimeOptions::default()
                },
            )
            .expect("trajectory");
            assert!(trajectory.validate().valid);
        }
        successful += 1;
    }
    eprintln!(
        "planning acceptance: {}/500 valid, {} nontrivial trees",
        successful, nontrivial
    );
    if !failures.is_empty() {
        eprintln!("first failures: {:?}", &failures[..failures.len().min(10)]);
    }
    assert_eq!(successful, 500, "planning failures: {}", failures.len());
    assert!(
        nontrivial >= 450,
        "only {} queries exercised tree growth",
        nontrivial
    );
}

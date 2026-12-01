//! Deterministic benchmark workloads for Kinetic.
//!
//! All measurements use `std::time::Instant` and `std::hint::black_box`. The
//! reported numbers are wall-clock measurements from the host that ran the
//! suite; they are not synthetic estimates.

use kinetic_collision::{CollisionOptions, CollisionWorld, WorldObject};
use kinetic_json::parse;
use kinetic_kinematics::{fk, jacobian, solve_home, IkOptions};
use kinetic_model::geometry::Shape;
use kinetic_model::math::{Transform, Vec3};
use kinetic_model::rng::Rng;
use kinetic_model::robot::Robot;
use kinetic_model::robots;
use kinetic_plan::grid::GridSpace;
use kinetic_plan::rrt::RrtOptions;
use kinetic_plan::rrt_star::{plan as plan_rrt_star, RrtStarOptions};
use kinetic_plan::trajectory::{time_parameterize, TimeOptions};
use kinetic_studio::render::render_png;
use kinetic_studio::scene::SceneSpec;
use std::hint::black_box;
use std::time::Instant;

/// One benchmark result.
#[derive(Clone, Debug)]
pub struct BenchResult {
    pub name: String,
    pub iterations: usize,
    pub total_seconds: f64,
    pub per_operation_micros: f64,
    pub note: String,
}

impl BenchResult {
    pub fn per_operation_millis(&self) -> f64 {
        self.per_operation_micros / 1_000.0
    }

    pub fn ops_per_second(&self) -> f64 {
        if self.total_seconds > 0.0 {
            self.iterations as f64 / self.total_seconds
        } else {
            0.0
        }
    }
}

fn measure(name: &str, iterations: usize, mut workload: impl FnMut() -> f64) -> BenchResult {
    // Warm-up once so allocation caches and code pages are not counted.
    black_box(workload());
    let started = Instant::now();
    let mut checksum = 0.0;
    for _ in 0..iterations {
        checksum += workload();
    }
    let total_seconds = started.elapsed().as_secs_f64();
    black_box(checksum);
    BenchResult {
        name: name.to_owned(),
        iterations,
        total_seconds,
        per_operation_micros: total_seconds * 1_000_000.0 / iterations.max(1) as f64,
        note: String::new(),
    }
}

fn arm_targets(count: usize) -> Vec<(Vec<f64>, kinetic_model::math::Pose)> {
    let robot = robots::arm6();
    let mut rng = Rng::new(0xfeed_1234);
    let limits = robot.limits().to_vec();
    let mut targets = Vec::with_capacity(count);
    for _ in 0..count {
        let mut q = vec![0.0; robot.dof()];
        for (joint, limit) in limits.iter().enumerate() {
            let margin = (limit.upper - limit.lower) * 0.05;
            q[joint] = rng.range(limit.lower + margin, limit.upper - margin);
        }
        let target = fk(&robot, &q).expect("fk").ee_pose.to_pose();
        targets.push((q, target));
    }
    targets
}

fn obstacle_world(robot: &Robot) -> CollisionWorld {
    let _ = robot;
    CollisionWorld::new(vec![
        WorldObject::fixed(
            "panel",
            Shape::box_shape(Vec3::new(0.15, 0.35, 0.25)),
            Transform::from_translation(Vec3::new(0.95, 0.0, 1.0)),
        )
        .expect("object"),
        WorldObject::fixed(
            "orb",
            Shape::sphere(0.16),
            Transform::from_translation(Vec3::new(-0.35, 0.55, 0.9)),
        )
        .expect("object"),
        WorldObject::fixed(
            "post",
            Shape::capsule(0.08, 0.3),
            Transform::from_translation(Vec3::new(0.45, -0.55, 0.6)),
        )
        .expect("object"),
    ])
    .expect("world")
}

fn wall_grid() -> GridSpace {
    GridSpace::from_rows(&[
        "..................",
        ".####.#####.####..",
        ".#..........#....#",
        ".#.########.#.##.#",
        ".#.#......#.#.##.#",
        ".#.#.####.#.#....#",
        ".#...#..#.#.####.#",
        ".####.##.#.#....#.",
        ".........#.#.##...",
        "#######..#...#....",
        "........#####.....",
        "..................",
        "..######.#######..",
        "..................",
    ])
    .expect("grid")
}

fn planning_benchmark(queries: usize) -> (BenchResult, usize) {
    let mut successes = 0usize;
    let mut total_seconds = 0.0;
    let mut checksum = 0.0;
    for seed in 0..queries as u64 {
        let mut space = wall_grid();
        let start = space.config_of_cell(0, 0);
        let goal = space.config_of_cell(17, 13);
        let started = Instant::now();
        let result = plan_rrt_star(
            &mut space,
            &start,
            &goal,
            RrtStarOptions {
                rrt: RrtOptions {
                    max_iterations: 12_000,
                    max_nodes: 7_000,
                    step_size: 0.8,
                    goal_bias: 0.16,
                    seed: seed + 1,
                    edge_resolution: 0.02,
                    goal_connect_radius: 1.3,
                },
                rewire_radius: 0.9,
                extra_iterations: 50,
            },
        );
        total_seconds += started.elapsed().as_secs_f64();
        if result.success {
            successes += 1;
            checksum += result.stats.path_length;
        }
    }
    black_box(checksum);
    let result = BenchResult {
        name: format!("rrt_star_2d_worlds ({}/{})", successes, queries),
        iterations: queries,
        total_seconds,
        per_operation_micros: total_seconds * 1_000_000.0 / queries.max(1) as f64,
        note: format!("{} successful 2D plans", successes),
    };
    (result, successes)
}

/// Runs the full deterministic suite.
pub fn run_suite() -> Vec<BenchResult> {
    let robot = robots::arm6();
    let home = robots::default_config("arm6").expect("default q");
    let mut results = Vec::new();

    results.push(measure("forward_kinematics_arm6", 100_000, || {
        let state = fk(&robot, &home).expect("fk");
        state.ee_pose.translation.x + state.ee_pose.translation.z
    }));

    results.push(measure("jacobian_arm6", 50_000, || {
        let jac = jacobian(&robot, &home).expect("jacobian");
        jac.linear(5).norm() + jac.angular(4).norm()
    }));

    let targets = arm_targets(200);
    let ik_options = IkOptions {
        tolerance: 1e-7,
        restarts: 12,
        seed: 44,
        ..IkOptions::default()
    };
    results.push(measure("ik_200_reachable_targets", 5, || {
        let mut successes = 0.0;
        for (_, target) in &targets {
            if let Ok(solution) = solve_home(&robot, *target, ik_options) {
                if solution.success {
                    successes += 1.0;
                }
            }
        }
        successes
    }));

    let empty_world = CollisionWorld::empty();
    results.push(measure("collision_empty_world_arm6", 10_000, || {
        let report = empty_world
            .check_robot(&robot, &home, CollisionOptions::default())
            .expect("check");
        report.checked_pairs as f64 + if report.colliding { 1.0 } else { 0.0 }
    }));

    let world = obstacle_world(&robot);
    results.push(measure("collision_obstacle_world_arm6", 5_000, || {
        let report = world
            .check_robot(&robot, &home, CollisionOptions::default())
            .expect("check");
        report.checked_pairs as f64
            + report.broadphase_candidates as f64
            + if report.colliding { 1.0 } else { 0.0 }
    }));

    let scenario =
        kinetic_studio::scene::Scenario::build(SceneSpec::default_arm()).expect("scenario");
    let scene_json = scenario.spec.to_json();
    results.push(measure("json_scene_round_trip", 10_000, || {
        let parsed = parse(&scene_json).expect("json");
        black_box(parsed.len()) as f64
    }));

    let path = vec![home.clone(), robots::default_config("arm6").expect("goal")];
    let time_options = TimeOptions::default();
    results.push(measure("time_parameterization_arm6", 200, || {
        let trajectory =
            time_parameterize(&robot, &path, time_options.clone()).expect("trajectory");
        trajectory.duration + trajectory.samples.len() as f64
    }));

    results.push(measure("render_png_320x240", 10, || {
        let png = render_png(&scenario, &scenario.spec.q, 320, 240).expect("render");
        png.len() as f64
    }));

    let (planning, _) = planning_benchmark(30);
    results.push(planning);
    results
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn suite_is_finite_and_populated() {
        let results = run_suite();
        assert!(results.len() >= 8);
        for result in results {
            assert!(result.iterations > 0);
            assert!(result.total_seconds >= 0.0);
            assert!(result.per_operation_micros.is_finite());
            assert!(!result.name.is_empty());
        }
    }
}

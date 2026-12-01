//! Acceptance: deterministic seeds reproduce planner and IK results.

use kinetic_kinematics::{fk, solve_home, IkOptions};
use kinetic_model::robots;
use kinetic_model::rng::Rng;
use kinetic_plan::grid::GridSpace;
use kinetic_plan::prm::{plan as plan_prm, PrmOptions};
use kinetic_plan::rrt::RrtOptions;
use kinetic_plan::rrt_star::{plan as plan_rrt_star, RrtStarOptions};

fn wall_grid(seed: u64) -> GridSpace {
    let mut grid = GridSpace::random(18, 14, 0.14, seed).expect("grid");
    for (x, y) in [(0, 0), (1, 0), (0, 1), (17, 13), (16, 13), (17, 12)] {
        grid.set_free(x, y, true);
    }
    grid
}

#[test]
fn rrt_star_reproduces_plans_for_the_same_seed() {
    for seed in 0..10u64 {
        let mut a = wall_grid(seed + 100);
        let mut b = wall_grid(seed + 100);
        let start = a.config_of_cell(0, 0);
        let goal = a.config_of_cell(17, 13);
        if a.plan_bfs((0, 0), (17, 13), false).is_none() {
            continue;
        }
        let options = RrtStarOptions {
            rrt: RrtOptions {
                max_iterations: 8_000,
                step_size: 0.75,
                goal_bias: 0.16,
                seed,
                edge_resolution: 0.02,
                goal_connect_radius: 1.2,
                ..RrtOptions::default()
            },
            rewire_radius: 0.9,
            extra_iterations: 40,
        };
        let first = plan_rrt_star(&mut a, &start, &goal, options.clone());
        let second = plan_rrt_star(&mut b, &start, &goal, options);
        assert_eq!(first.success, second.success);
        assert_eq!(first.path, second.path);
        assert_eq!(first.stats.iterations, second.stats.iterations);
        assert_eq!(first.stats.nodes, second.stats.nodes);
        assert_eq!(first.stats.edges_checked, second.stats.edges_checked);
    }
}

#[test]
fn prm_reproduces_roadmaps_and_paths() {
    for seed in 0..5u64 {
        let mut a = wall_grid(seed + 300);
        let mut b = wall_grid(seed + 300);
        let start = a.config_of_cell(0, 0);
        let goal = a.config_of_cell(17, 13);
        if a.plan_bfs((0, 0), (17, 13), false).is_none() {
            continue;
        }
        let options = PrmOptions {
            samples: 200,
            neighbors: 6,
            connection_radius: 3.0,
            seed,
            edge_resolution: 0.02,
            max_edges: 4_000,
        };
        let first = plan_prm(&mut a, &start, &goal, options.clone());
        let second = plan_prm(&mut b, &start, &goal, options);
        assert_eq!(first.success, second.success);
        assert_eq!(first.path, second.path);
        assert_eq!(first.stats.nodes, second.stats.nodes);
    }
}

#[test]
fn ik_reproduces_the_same_solution() {
    let robot = robots::arm6();
    let mut rng = Rng::new(77);
    let limits = robot.limits().to_vec();
    for _ in 0..20 {
        let mut q = vec![0.0; robot.dof()];
        for (joint, limit) in limits.iter().enumerate() {
            q[joint] = rng.range(limit.lower * 0.8, limit.upper * 0.8);
        }
        let target = fk(&robot, &q).expect("fk").ee_pose.to_pose();
        let options = IkOptions {
            seed: 1234,
            restarts: 6,
            ..IkOptions::default()
        };
        let first = solve_home(&robot, target, options).expect("ik");
        let second = solve_home(&robot, target, options).expect("ik");
        assert_eq!(first.q, second.q);
        assert_eq!(first.success, second.success);
        assert_eq!(first.iterations, second.iterations);
    }
}

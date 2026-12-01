//! Completeness checks on discretized grid worlds with an exact BFS oracle.
//!
//! The oracle only decides solvability on the grid; the sampling planner runs in
//! continuous configuration space. We count a query as successful only when the
//! planner returns a path that passes continuous edge validation at a fine
//! resolution.

use kinetic_plan::grid::GridSpace;
use kinetic_plan::rrt::{plan as plan_rrt, RrtOptions};
use kinetic_plan::rrt_star::{plan as plan_rrt_star, RrtStarOptions};
use kinetic_plan::space::MotionSpace;

fn rrt_options(seed: u64) -> RrtStarOptions {
    RrtStarOptions {
        rrt: RrtOptions {
            max_iterations: 12_000,
            max_nodes: 7_000,
            step_size: 0.8,
            goal_bias: 0.16,
            seed,
            edge_resolution: 0.02,
            goal_connect_radius: 1.3,
        },
        rewire_radius: 0.9,
        extra_iterations: 60,
    }
}

#[test]
fn rrt_star_completeness_on_solvable_grid_worlds() {
    let mut solvable = 0usize;
    let mut solved = 0usize;
    let mut failures = Vec::new();
    for seed in 0..100u64 {
        let mut grid = GridSpace::random(20, 15, 0.16, seed).expect("grid");
        // Keep a guaranteed free start/goal neighborhood; the BFS oracle still
        // decides whether the world is solvable.
        for (x, y) in [(0, 0), (1, 0), (0, 1), (19, 14), (18, 14), (19, 13)] {
            grid.set_free(x, y, true);
        }
        let start_cell = grid.start_cell();
        let goal_cell = grid.goal_cell();
        if grid.plan_bfs(start_cell, goal_cell, false).is_none() {
            continue;
        }
        solvable += 1;
        let start = grid.config_of_cell(start_cell.0, start_cell.1);
        let goal = grid.config_of_cell(goal_cell.0, goal_cell.1);
        let result = plan_rrt_star(&mut grid, &start, &goal, rrt_options(seed * 17 + 3));
        if result.success && grid.path_is_valid(&result.path, 0.02) {
            solved += 1;
        } else {
            eprintln!(
                "fail seed {} success={} pathlen={} valid={} stats={:?} msg={}",
                seed,
                result.success,
                result.path.len(),
                grid.path_is_valid(&result.path, 0.02),
                result.stats,
                result.message
            );
            for (i, w) in result.path.windows(2).enumerate() {
                if !grid.edge_is_valid(&w[0], &w[1], 0.05) {
                    eprintln!(
                        "  bad segment {} {:?} -> {:?} dist {:.3} valid08={}",
                        i,
                        w[0],
                        w[1],
                        grid.distance(&w[0], &w[1]),
                        grid.edge_is_valid(&w[0], &w[1], 0.08)
                    );
                    break;
                }
            }
            failures.push(seed);
        }
    }
    assert!(solvable >= 60, "only {} solvable worlds", solvable);
    let ratio = solved as f64 / solvable as f64;
    eprintln!(
        "RRT* completeness: {}/{} = {:.3} (failures {:?})",
        solved, solvable, ratio, failures
    );
    assert!(
        ratio >= 0.99,
        "completeness {:.3} is below 0.99 (failures {:?})",
        ratio,
        failures
    );
}

#[test]
fn plain_rrt_completes_easy_grid_worlds() {
    let mut solvable = 0usize;
    let mut solved = 0usize;
    for seed in 0..40u64 {
        let mut grid = GridSpace::random(14, 10, 0.1, seed + 500).expect("grid");
        for (x, y) in [(0, 0), (1, 0), (0, 1), (13, 9), (12, 9), (13, 8)] {
            grid.set_free(x, y, true);
        }
        let start_cell = grid.start_cell();
        let goal_cell = grid.goal_cell();
        if grid.plan_bfs(start_cell, goal_cell, false).is_none() {
            continue;
        }
        solvable += 1;
        let start = grid.config_of_cell(start_cell.0, start_cell.1);
        let goal = grid.config_of_cell(goal_cell.0, goal_cell.1);
        let result = plan_rrt(
            &mut grid,
            &start,
            &goal,
            RrtOptions {
                max_iterations: 8_000,
                step_size: 0.8,
                goal_bias: 0.18,
                seed: seed + 900,
                edge_resolution: 0.02,
                goal_connect_radius: 1.3,
                ..RrtOptions::default()
            },
        );
        if result.success && grid.path_is_valid(&result.path, 0.02) {
            solved += 1;
        }
    }
    assert!(solvable >= 20);
    let ratio = solved as f64 / solvable as f64;
    eprintln!("RRT completeness: {}/{} = {:.3}", solved, solvable, ratio);
    assert!(ratio >= 0.99, "RRT completeness {:.3}", ratio);
}

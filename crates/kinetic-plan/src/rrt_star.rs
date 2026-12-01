//! RRT*: goal-biased sampling with best-parent selection and rewiring.

use crate::planner::{
    elapsed_ms, endpoints_ok, nearest, path_length, steer, timer, PlanResult, PlanStats,
};
use crate::rrt::{reconstruct, RrtOptions, TreeNode};
use crate::space::MotionSpace;
use kinetic_model::rng::Rng;

/// RRT* options; the inner `rrt` options control sampling and edges.
#[derive(Clone, Debug)]
pub struct RrtStarOptions {
    pub rrt: RrtOptions,
    pub rewire_radius: f64,
    /// Iterations spent improving after the first connection to the goal.
    pub extra_iterations: usize,
}

impl Default for RrtStarOptions {
    fn default() -> RrtStarOptions {
        RrtStarOptions {
            rrt: RrtOptions::default(),
            rewire_radius: 0.65,
            extra_iterations: 200,
        }
    }
}

impl RrtStarOptions {
    fn sanitized(self) -> RrtStarOptions {
        let rrt = self.rrt.sanitized();
        RrtStarOptions {
            rrt,
            rewire_radius: if self.rewire_radius.is_finite() {
                self.rewire_radius.clamp(1e-3, 10.0)
            } else {
                0.65
            },
            extra_iterations: self.extra_iterations.min(100_000),
        }
    }
}

fn is_ancestor(nodes: &[TreeNode], ancestor: usize, mut node: usize) -> bool {
    let mut guard = 0usize;
    while let Some(current) = nodes.get(node) {
        if node == ancestor {
            return true;
        }
        node = match current.parent {
            Some(parent) => parent,
            None => return false,
        };
        guard += 1;
        if guard > nodes.len() {
            return false;
        }
    }
    false
}

/// Plans a path with RRT*.
pub fn plan(
    space: &mut dyn MotionSpace,
    start: &[f64],
    goal: &[f64],
    options: RrtStarOptions,
) -> PlanResult {
    let started = timer();
    let options = options.sanitized();
    let mut stats = PlanStats::default();
    if start.len() != space.dimension() || goal.len() != space.dimension() {
        stats.elapsed_ms = elapsed_ms(started);
        return PlanResult::failure("rrt_star", "start or goal has the wrong dimension", stats);
    }
    if !endpoints_ok(space, start, goal) {
        stats.elapsed_ms = elapsed_ms(started);
        return PlanResult::failure("rrt_star", "start or goal is invalid", stats);
    }
    let direct_distance = space.distance(start, goal);
    if direct_distance <= 1e-9 {
        stats.valid_states = 1;
        stats.elapsed_ms = elapsed_ms(started);
        return PlanResult::success("rrt_star", vec![start.to_vec()], stats);
    }
    stats.edges_checked += 1;
    if space.edge_is_valid(start, goal, options.rrt.edge_resolution) {
        stats.nodes = 2;
        stats.valid_states = 2;
        stats.elapsed_ms = elapsed_ms(started);
        return PlanResult::success("rrt_star", vec![start.to_vec(), goal.to_vec()], stats);
    }
    let mut nodes = vec![TreeNode::root(start.to_vec())];
    let mut rng = Rng::new(options.rrt.seed);
    let mut best_goal: Option<(usize, f64)> = None;
    let mut iterations = 0usize;
    let mut extra_used = 0usize;
    let mut first_goal_found: Option<usize> = None;
    while iterations < options.rrt.max_iterations && nodes.len() < options.rrt.max_nodes {
        iterations += 1;
        if let Some(first) = first_goal_found {
            if extra_used >= options.extra_iterations {
                let _ = first;
                break;
            }
            extra_used += 1;
        }
        let sample = if rng.chance(options.rrt.goal_bias) {
            goal.to_vec()
        } else {
            space.sample(&mut rng)
        };
        if !space.is_valid(&sample) {
            stats.invalid_states += 1;
            continue;
        }
        let (nearest_index, nearest_distance) =
            match nearest(nodes.iter().map(|node| &node.q), &sample, space) {
                Some(value) => value,
                None => continue,
            };
        if nearest_distance <= 1e-12 {
            continue;
        }
        let candidate = match steer(
            space,
            &nodes[nearest_index].q,
            &sample,
            options.rrt.step_size,
        ) {
            Some(candidate) => candidate,
            None => continue,
        };
        if !space.is_valid(&candidate) {
            stats.invalid_states += 1;
            continue;
        }
        let mut neighbors: Vec<(usize, f64)> = Vec::new();
        for (index, node) in nodes.iter().enumerate() {
            let distance = space.distance(&node.q, &candidate);
            if distance.is_finite() && distance <= options.rewire_radius {
                neighbors.push((index, distance));
            }
        }
        neighbors.sort_by(|a, b| {
            a.1.partial_cmp(&b.1)
                .unwrap_or(std::cmp::Ordering::Equal)
                .then(a.0.cmp(&b.0))
        });
        neighbors.truncate(32);
        let mut parent_index = nearest_index;
        let mut parent_cost = nodes[nearest_index].cost + nearest_distance;
        for &(index, distance) in &neighbors {
            let candidate_cost = nodes[index].cost + distance;
            if candidate_cost + 1e-12 >= parent_cost {
                continue;
            }
            stats.edges_checked += 1;
            if space.edge_is_valid(&nodes[index].q, &candidate, options.rrt.edge_resolution) {
                parent_index = index;
                parent_cost = candidate_cost;
            }
        }
        stats.edges_checked += 1;
        if !space.edge_is_valid(
            &nodes[parent_index].q,
            &candidate,
            options.rrt.edge_resolution,
        ) {
            stats.invalid_states += 1;
            continue;
        }
        let new_index = nodes.len();
        nodes.push(TreeNode::child(candidate, parent_index, parent_cost));
        stats.valid_states += 1;
        // Rewire nearby nodes through the new node when that shortens them.
        for &(index, distance) in &neighbors {
            if index == new_index || is_ancestor(&nodes, index, new_index) {
                continue;
            }
            let new_cost = parent_cost + distance;
            if new_cost + 1e-12 >= nodes[index].cost {
                continue;
            }
            stats.edges_checked += 1;
            if space.edge_is_valid(
                &nodes[new_index].q,
                &nodes[index].q,
                options.rrt.edge_resolution,
            ) {
                nodes[index].parent = Some(new_index);
                nodes[index].cost = new_cost;
            }
        }
        let goal_distance = space.distance(&nodes[new_index].q, goal);
        if goal_distance <= options.rrt.goal_connect_radius {
            stats.edges_checked += 1;
            if space.edge_is_valid(&nodes[new_index].q, goal, options.rrt.edge_resolution) {
                let cost = nodes[new_index].cost + goal_distance;
                let better = match best_goal {
                    Some((_, best_cost)) => cost + 1e-12 < best_cost,
                    None => true,
                };
                if better {
                    best_goal = Some((new_index, cost));
                    if first_goal_found.is_none() {
                        first_goal_found = Some(iterations);
                    }
                }
            }
        }
    }
    stats.iterations = iterations;
    stats.nodes = nodes.len();
    stats.elapsed_ms = elapsed_ms(started);
    match best_goal {
        Some((index, _)) => {
            let path = reconstruct(&nodes, index, goal);
            let mut stats = stats;
            stats.path_length = path_length(&path);
            PlanResult::success("rrt_star", path, stats)
        }
        None => PlanResult::failure(
            "rrt_star",
            "iteration or node budget exhausted before connecting to the goal",
            stats,
        ),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::space::MotionSpace;
    use kinetic_model::rng::Rng;

    struct WallSpace;

    impl MotionSpace for WallSpace {
        fn dimension(&self) -> usize {
            2
        }
        fn lower(&self) -> &[f64] {
            &[0.0, 0.0]
        }
        fn upper(&self) -> &[f64] {
            &[1.0, 1.0]
        }
        fn is_valid(&self, q: &[f64]) -> bool {
            if q.len() != 2 || q.iter().any(|value| !value.is_finite()) {
                return false;
            }
            if q[0] < 0.0 || q[0] > 1.0 || q[1] < 0.0 || q[1] > 1.0 {
                return false;
            }
            !(q[0] > 0.42 && q[0] < 0.58 && q[1] < 0.75)
        }
        fn sample(&mut self, rng: &mut Rng) -> Vec<f64> {
            vec![rng.range(0.0, 1.0), rng.range(0.0, 1.0)]
        }
    }

    fn options(seed: u64) -> RrtStarOptions {
        RrtStarOptions {
            rrt: RrtOptions {
                max_iterations: 15_000,
                max_nodes: 8_000,
                step_size: 0.09,
                goal_bias: 0.08,
                seed,
                edge_resolution: 0.02,
                goal_connect_radius: 0.2,
            },
            rewire_radius: 0.25,
            extra_iterations: 150,
        }
    }

    #[test]
    fn finds_a_valid_path_around_wall() {
        let mut space = WallSpace;
        let result = plan(&mut space, &[0.1, 0.1], &[0.9, 0.1], options(3));
        assert!(result.success, "{}", result.message);
        assert!(result.path.len() >= 2);
        assert!(space.path_is_valid(&result.path, 0.02));
        assert!(result.stats.valid_states > 0);
    }

    #[test]
    fn deterministic_for_seed() {
        let mut a = WallSpace;
        let mut b = WallSpace;
        let first = plan(&mut a, &[0.1, 0.1], &[0.9, 0.1], options(99));
        let second = plan(&mut b, &[0.1, 0.1], &[0.9, 0.1], options(99));
        assert_eq!(first.success, second.success);
        assert_eq!(first.path, second.path);
        assert_eq!(first.stats.iterations, second.stats.iterations);
    }

    #[test]
    fn direct_path_is_optimal_trivial_case() {
        let mut space = WallSpace;
        let result = plan(&mut space, &[0.1, 0.9], &[0.9, 0.9], options(1));
        assert!(result.success);
        assert_eq!(result.path.len(), 2);
    }

    #[test]
    fn fails_cleanly_with_no_budget() {
        let mut space = WallSpace;
        let result = plan(
            &mut space,
            &[0.1, 0.1],
            &[0.9, 0.1],
            RrtStarOptions {
                rrt: RrtOptions {
                    max_iterations: 1,
                    max_nodes: 2,
                    ..RrtOptions::default()
                },
                ..RrtStarOptions::default()
            },
        );
        assert!(!result.success);
    }

    #[test]
    fn invalid_goal_is_rejected() {
        let mut space = WallSpace;
        let result = plan(&mut space, &[0.1, 0.1], &[0.5, 0.1], options(1));
        assert!(!result.success);
    }
}

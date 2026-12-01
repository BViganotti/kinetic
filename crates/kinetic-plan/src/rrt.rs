//! Rapidly-exploring random trees.

use crate::planner::{
    elapsed_ms, endpoints_ok, nearest, path_length, steer, timer, PlanResult, PlanStats,
};
use crate::space::{MotionSpace, DEFAULT_EDGE_RESOLUTION};
use kinetic_model::rng::Rng;

/// Options shared by the sampling planners.
#[derive(Clone, Debug)]
pub struct RrtOptions {
    pub max_iterations: usize,
    pub max_nodes: usize,
    pub step_size: f64,
    pub goal_bias: f64,
    pub seed: u64,
    pub edge_resolution: f64,
    pub goal_connect_radius: f64,
}

impl Default for RrtOptions {
    fn default() -> RrtOptions {
        RrtOptions {
            max_iterations: 5_000,
            max_nodes: 4_000,
            step_size: 0.35,
            goal_bias: 0.12,
            seed: 0x4b49_4e45_5449_43,
            edge_resolution: DEFAULT_EDGE_RESOLUTION,
            goal_connect_radius: 0.75,
        }
    }
}

impl RrtOptions {
    pub fn sanitized(mut self) -> RrtOptions {
        self.max_iterations = self.max_iterations.clamp(1, 1_000_000);
        self.max_nodes = self.max_nodes.clamp(1, 200_000);
        self.step_size = if self.step_size.is_finite() {
            self.step_size.clamp(1e-3, 4.0)
        } else {
            0.35
        };
        self.goal_bias = if self.goal_bias.is_finite() {
            self.goal_bias.clamp(0.0, 1.0)
        } else {
            0.1
        };
        self.edge_resolution = if self.edge_resolution.is_finite() && self.edge_resolution > 0.0 {
            self.edge_resolution.clamp(1e-3, 2.0)
        } else {
            DEFAULT_EDGE_RESOLUTION
        };
        self.goal_connect_radius = if self.goal_connect_radius.is_finite() {
            self.goal_connect_radius.clamp(1e-3, 10.0)
        } else {
            0.75
        };
        self
    }
}

#[derive(Clone, Debug)]
pub(crate) struct TreeNode {
    pub q: Vec<f64>,
    pub parent: Option<usize>,
    pub cost: f64,
}

impl TreeNode {
    pub fn root(q: Vec<f64>) -> TreeNode {
        TreeNode {
            q,
            parent: None,
            cost: 0.0,
        }
    }

    pub fn child(q: Vec<f64>, parent: usize, cost: f64) -> TreeNode {
        TreeNode {
            q,
            parent: Some(parent),
            cost,
        }
    }
}

pub(crate) fn reconstruct(nodes: &[TreeNode], goal_node: usize, goal: &[f64]) -> Vec<Vec<f64>> {
    let mut chain = Vec::new();
    let mut current = Some(goal_node);
    while let Some(index) = current {
        if let Some(node) = nodes.get(index) {
            chain.push(node.q.clone());
            current = node.parent;
        } else {
            break;
        }
    }
    chain.reverse();
    chain.push(goal.to_vec());
    chain
}

/// Plans a path with a single-tree RRT.
pub fn plan(
    space: &mut dyn MotionSpace,
    start: &[f64],
    goal: &[f64],
    options: RrtOptions,
) -> PlanResult {
    let started = timer();
    let options = options.sanitized();
    let mut stats = PlanStats::default();
    if start.len() != space.dimension() || goal.len() != space.dimension() {
        stats.elapsed_ms = elapsed_ms(started);
        return PlanResult::failure("rrt", "start or goal has the wrong dimension", stats);
    }
    if !endpoints_ok(space, start, goal) {
        stats.elapsed_ms = elapsed_ms(started);
        return PlanResult::failure("rrt", "start or goal is invalid", stats);
    }
    let direct_distance = space.distance(start, goal);
    if direct_distance <= 1e-9 {
        stats.valid_states = 1;
        stats.elapsed_ms = elapsed_ms(started);
        return PlanResult::success("rrt", vec![start.to_vec()], stats);
    }
    stats.edges_checked += 1;
    if space.edge_is_valid(start, goal, options.edge_resolution) {
        stats.nodes = 2;
        stats.valid_states = 2;
        stats.elapsed_ms = elapsed_ms(started);
        return PlanResult::success("rrt", vec![start.to_vec(), goal.to_vec()], stats);
    }
    let mut nodes = vec![TreeNode::root(start.to_vec())];
    let mut rng = Rng::new(options.seed);
    let mut found: Option<usize> = None;
    let mut iterations = 0usize;
    while iterations < options.max_iterations && nodes.len() < options.max_nodes {
        iterations += 1;
        let sample = if rng.chance(options.goal_bias) {
            goal.to_vec()
        } else {
            space.sample(&mut rng)
        };
        if !space.is_valid(&sample) {
            stats.invalid_states += 1;
            continue;
        }
        let (nearest_index, nearest_distance) = match nearest(nodes.iter().map(|node| &node.q), &sample, space) {
            Some(value) => value,
            None => continue,
        };
        if nearest_distance <= 1e-12 {
            continue;
        }
        let candidate = match steer(space, &nodes[nearest_index].q, &sample, options.step_size) {
            Some(candidate) => candidate,
            None => continue,
        };
        let segment_distance = space.distance(&nodes[nearest_index].q, &candidate);
        if segment_distance <= 1e-12 {
            continue;
        }
        if !space.is_valid(&candidate) {
            stats.invalid_states += 1;
            continue;
        }
        stats.edges_checked += 1;
        if !space.edge_is_valid(
            &nodes[nearest_index].q,
            &candidate,
            options.edge_resolution,
        ) {
            stats.invalid_states += 1;
            continue;
        }
        let new_index = nodes.len();
        nodes.push(TreeNode::child(
            candidate,
            nearest_index,
            nodes[nearest_index].cost + segment_distance,
        ));
        stats.valid_states += 1;
        let goal_distance = space.distance(&nodes[new_index].q, goal);
        if goal_distance <= options.goal_connect_radius {
            stats.edges_checked += 1;
            if space.edge_is_valid(&nodes[new_index].q, goal, options.edge_resolution) {
                found = Some(new_index);
                break;
            }
        }
    }
    stats.iterations = iterations;
    stats.nodes = nodes.len();
    stats.elapsed_ms = elapsed_ms(started);
    match found {
        Some(index) => {
            let path = reconstruct(&nodes, index, goal);
            let mut stats = stats;
            stats.path_length = path_length(&path);
            PlanResult::success("rrt", path, stats)
        }
        None => PlanResult::failure(
            "rrt",
            "iteration or node budget exhausted before connecting to the goal",
            stats,
        ),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::space::MotionSpace;

    struct WallSpace {
        height: f64,
    }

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
            // Vertical wall with a gap at the top.
            !(q[0] > 0.45 && q[0] < 0.55 && q[1] < 0.8)
        }
        fn sample(&mut self, rng: &mut Rng) -> Vec<f64> {
            vec![rng.range(0.0, 1.0), rng.range(0.0, self.height.min(1.0))]
        }
    }
    impl WallSpace {
        fn new() -> WallSpace {
            WallSpace { height: 1.0 }
        }
    }

    #[test]
    fn direct_edge_is_found_immediately() {
        let mut space = WallSpace::new();
        let result = plan(
            &mut space,
            &[0.1, 0.1],
            &[0.1, 0.9],
            RrtOptions::default(),
        );
        assert!(result.success);
        assert_eq!(result.path.len(), 2);
        assert_eq!(result.stats.nodes, 2);
    }

    #[test]
    fn plans_around_a_wall() {
        let mut space = WallSpace::new();
        let options = RrtOptions {
            max_iterations: 20_000,
            max_nodes: 10_000,
            step_size: 0.08,
            goal_bias: 0.05,
            seed: 9,
            edge_resolution: 0.02,
            goal_connect_radius: 0.15,
        };
        let result = plan(&mut space, &[0.1, 0.1], &[0.9, 0.1], options);
        assert!(result.success, "{}", result.message);
        assert!(result.path.len() > 2);
        assert!(space.path_is_valid(&result.path, 0.01));
    }

    #[test]
    fn deterministic_seed_reproduces_path() {
        let mut space_a = WallSpace::new();
        let mut space_b = WallSpace::new();
        let options = RrtOptions {
            max_iterations: 20_000,
            step_size: 0.1,
            seed: 44,
            ..RrtOptions::default()
        };
        let a = plan(&mut space_a, &[0.1, 0.1], &[0.9, 0.1], options.clone());
        let b = plan(&mut space_b, &[0.1, 0.1], &[0.9, 0.1], options);
        assert_eq!(a.success, b.success);
        assert_eq!(a.path, b.path);
        assert_eq!(a.stats.iterations, b.stats.iterations);
    }

    #[test]
    fn invalid_endpoints_fail_cleanly() {
        let mut space = WallSpace::new();
        let result = plan(&mut space, &[0.5, 0.1], &[0.9, 0.1], RrtOptions::default());
        assert!(!result.success);
        assert!(result.path.is_empty());
        let wrong = plan(&mut space, &[0.0], &[0.9, 0.1], RrtOptions::default());
        assert!(!wrong.success);
    }

    #[test]
    fn tight_budget_fails_without_claiming_success() {
        let mut space = WallSpace::new();
        let result = plan(
            &mut space,
            &[0.1, 0.1],
            &[0.9, 0.1],
            RrtOptions {
                max_iterations: 2,
                max_nodes: 3,
                ..RrtOptions::default()
            },
        );
        assert!(!result.success);
        assert!(result.stats.iterations <= 2);
    }
}

//! Probabilistic roadmaps with deterministic sampling and Dijkstra queries.

use crate::planner::{
    elapsed_ms, endpoints_ok, path_length, timer, PlanResult, PlanStats,
};
use crate::space::{MotionSpace, DEFAULT_EDGE_RESOLUTION};
use kinetic_model::rng::Rng;
use std::cmp::Ordering;
use std::collections::BinaryHeap;

/// Options for roadmap construction and querying.
#[derive(Clone, Debug)]
pub struct PrmOptions {
    pub samples: usize,
    pub neighbors: usize,
    pub connection_radius: f64,
    pub seed: u64,
    pub edge_resolution: f64,
    pub max_edges: usize,
}

impl Default for PrmOptions {
    fn default() -> PrmOptions {
        PrmOptions {
            samples: 700,
            neighbors: 10,
            connection_radius: 2.5,
            seed: 0x5052_4d,
            edge_resolution: DEFAULT_EDGE_RESOLUTION,
            max_edges: 20_000,
        }
    }
}

impl PrmOptions {
    fn sanitized(self) -> PrmOptions {
        PrmOptions {
            samples: self.samples.min(20_000),
            neighbors: self.neighbors.clamp(1, 128),
            connection_radius: if self.connection_radius.is_finite() {
                self.connection_radius.clamp(1e-3, 100.0)
            } else {
                2.5
            },
            seed: self.seed,
            edge_resolution: if self.edge_resolution.is_finite() && self.edge_resolution > 0.0 {
                self.edge_resolution.clamp(1e-3, 2.0)
            } else {
                DEFAULT_EDGE_RESOLUTION
            },
            max_edges: self.max_edges.clamp(1, 1_000_000),
        }
    }
}

#[derive(Clone, Copy, PartialEq)]
struct QueueState {
    cost: f64,
    node: usize,
}

impl Eq for QueueState {}

impl Ord for QueueState {
    fn cmp(&self, other: &QueueState) -> Ordering {
        other
            .cost
            .total_cmp(&self.cost)
            .then_with(|| self.node.cmp(&other.node))
    }
}

impl PartialOrd for QueueState {
    fn partial_cmp(&self, other: &QueueState) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

fn dijkstra(adjacency: &[Vec<(usize, f64)>], start: usize, goal: usize) -> Option<Vec<usize>> {
    let count = adjacency.len();
    let mut distance = vec![f64::INFINITY; count];
    let mut previous: Vec<Option<usize>> = vec![None; count];
    let mut queue = BinaryHeap::new();
    if start >= count || goal >= count {
        return None;
    }
    distance[start] = 0.0;
    queue.push(QueueState {
        cost: 0.0,
        node: start,
    });
    while let Some(state) = queue.pop() {
        if state.cost > distance[state.node] + 1e-15 {
            continue;
        }
        if state.node == goal {
            break;
        }
        for &(next, weight) in &adjacency[state.node] {
            let candidate = state.cost + weight;
            if candidate + 1e-15 < distance[next] {
                distance[next] = candidate;
                previous[next] = Some(state.node);
                queue.push(QueueState {
                    cost: candidate,
                    node: next,
                });
            }
        }
    }
    if !distance[goal].is_finite() {
        return None;
    }
    let mut chain = Vec::new();
    let mut current = Some(goal);
    let mut guard = 0usize;
    while let Some(node) = current {
        chain.push(node);
        current = previous[node];
        guard += 1;
        if guard > count {
            return None;
        }
    }
    chain.reverse();
    Some(chain)
}

/// Builds a roadmap and plans between start and goal.
pub fn plan(
    space: &mut dyn MotionSpace,
    start: &[f64],
    goal: &[f64],
    options: PrmOptions,
) -> PlanResult {
    let started = timer();
    let options = options.sanitized();
    let mut stats = PlanStats::default();
    if start.len() != space.dimension() || goal.len() != space.dimension() {
        stats.elapsed_ms = elapsed_ms(started);
        return PlanResult::failure("prm", "start or goal has the wrong dimension", stats);
    }
    if !endpoints_ok(space, start, goal) {
        stats.elapsed_ms = elapsed_ms(started);
        return PlanResult::failure("prm", "start or goal is invalid", stats);
    }
    if space.distance(start, goal) <= 1e-9 {
        stats.elapsed_ms = elapsed_ms(started);
        return PlanResult::success("prm", vec![start.to_vec()], stats);
    }
    stats.edges_checked += 1;
    if space.edge_is_valid(start, goal, options.edge_resolution) {
        stats.nodes = 2;
        stats.elapsed_ms = elapsed_ms(started);
        return PlanResult::success("prm", vec![start.to_vec(), goal.to_vec()], stats);
    }
    let mut nodes: Vec<Vec<f64>> = vec![start.to_vec(), goal.to_vec()];
    let mut adjacency: Vec<Vec<(usize, f64)>> = vec![Vec::new(), Vec::new()];
    let mut rng = Rng::new(options.seed);
    let mut edge_count = 0usize;
    let mut attempts = 0usize;
    while nodes.len() < options.samples.saturating_add(2) && attempts < options.samples.saturating_mul(8).max(1) {
        attempts += 1;
        let sample = space.sample(&mut rng);
        if !space.is_valid(&sample) {
            stats.invalid_states += 1;
            continue;
        }
        let mut duplicate = false;
        for node in &nodes {
            if space.distance(node, &sample) <= 1e-9 {
                duplicate = true;
                break;
            }
        }
        if duplicate {
            continue;
        }
        let index = nodes.len();
        let mut candidates: Vec<(usize, f64)> = nodes
            .iter()
            .enumerate()
            .filter_map(|(other, node)| {
                let distance = space.distance(node, &sample);
                if distance.is_finite()
                    && distance > 1e-9
                    && distance <= options.connection_radius
                {
                    Some((other, distance))
                } else {
                    None
                }
            })
            .collect();
        candidates.sort_by(|a, b| {
            a.1.partial_cmp(&b.1)
                .unwrap_or(Ordering::Equal)
                .then(a.0.cmp(&b.0))
        });
        candidates.truncate(options.neighbors);
        nodes.push(sample);
        adjacency.push(Vec::new());
        stats.valid_states += 1;
        for (other, distance) in candidates {
            if edge_count >= options.max_edges {
                break;
            }
            stats.edges_checked += 1;
            if space.edge_is_valid(&nodes[other], &nodes[index], options.edge_resolution) {
                adjacency[index].push((other, distance));
                adjacency[other].push((index, distance));
                edge_count += 1;
            }
        }
    }
    stats.iterations = attempts;
    stats.nodes = nodes.len();
    stats.elapsed_ms = elapsed_ms(started);
    let chain = match dijkstra(&adjacency, 0, 1) {
        Some(chain) => chain,
        None => {
            return PlanResult::failure("prm", "roadmap does not connect start to goal", stats);
        }
    };
    let path: Vec<Vec<f64>> = chain.iter().map(|&index| nodes[index].clone()).collect();
    if !space.path_is_valid(&path, options.edge_resolution) {
        return PlanResult::failure("prm", "roadmap query produced an invalid path", stats);
    }
    let mut stats = stats;
    stats.path_length = path_length(&path);
    PlanResult::success("prm", path, stats)
}

#[cfg(test)]
mod tests {
    use super::*;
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

    fn options(seed: u64) -> PrmOptions {
        PrmOptions {
            samples: 800,
            neighbors: 8,
            connection_radius: 0.3,
            seed,
            edge_resolution: 0.02,
            max_edges: 8_000,
        }
    }

    #[test]
    fn roadmap_solves_wall_world() {
        let mut space = WallSpace;
        let result = plan(&mut space, &[0.1, 0.1], &[0.9, 0.1], options(5));
        assert!(result.success, "{}", result.message);
        assert!(space.path_is_valid(&result.path, 0.02));
        assert!(result.stats.nodes >= 2);
        assert!(result.stats.edges_checked > 0);
    }

    #[test]
    fn deterministic_for_seed() {
        let mut a = WallSpace;
        let mut b = WallSpace;
        let first = plan(&mut a, &[0.1, 0.1], &[0.9, 0.1], options(123));
        let second = plan(&mut b, &[0.1, 0.1], &[0.9, 0.1], options(123));
        assert_eq!(first.success, second.success);
        assert_eq!(first.path, second.path);
        assert_eq!(first.stats.edges_checked, second.stats.edges_checked);
    }

    #[test]
    fn empty_roadmap_fails_cleanly() {
        let mut space = WallSpace;
        let result = plan(
            &mut space,
            &[0.1, 0.1],
            &[0.9, 0.1],
            PrmOptions {
                samples: 0,
                ..options(1)
            },
        );
        assert!(!result.success);
        assert!(result.path.is_empty());
    }

    #[test]
    fn direct_and_degenerate_queries() {
        let mut space = WallSpace;
        let direct = plan(&mut space, &[0.1, 0.9], &[0.9, 0.9], options(1));
        assert!(direct.success);
        assert_eq!(direct.path.len(), 2);
        let same = plan(&mut space, &[0.1, 0.9], &[0.1, 0.9], options(1));
        assert!(same.success);
        assert_eq!(same.path.len(), 1);
    }

    #[test]
    fn invalid_endpoints_are_rejected() {
        let mut space = WallSpace;
        let result = plan(&mut space, &[0.5, 0.1], &[0.9, 0.1], options(1));
        assert!(!result.success);
        let wrong = plan(&mut space, &[], &[0.9, 0.1], options(1));
        assert!(!wrong.success);
    }

    #[test]
    fn dijkstra_is_deterministic() {
        let adjacency = vec![
            vec![(1, 1.0), (2, 5.0)],
            vec![(0, 1.0), (2, 1.0)],
            vec![(0, 5.0), (1, 1.0)],
        ];
        assert_eq!(dijkstra(&adjacency, 0, 2), Some(vec![0, 1, 2]));
        assert_eq!(dijkstra(&adjacency, 2, 0), Some(vec![2, 1, 0]));
        assert_eq!(dijkstra(&adjacency, 0, 9), None);
    }
}

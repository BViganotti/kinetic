//! Shared planner result types and helpers.

use crate::space::MotionSpace;
use std::time::Instant;

/// Statistics from one planner run. Elapsed time is the only non-deterministic
/// field; seeds and iteration counts are reproducible.
#[derive(Clone, Debug, Default)]
pub struct PlanStats {
    pub planner: String,
    pub iterations: usize,
    pub nodes: usize,
    pub edges_checked: usize,
    pub valid_states: usize,
    pub invalid_states: usize,
    pub elapsed_ms: f64,
    pub path_length: f64,
    pub waypoints: usize,
}

/// A planner outcome. Failure carries the best-effort statistics and a reason.
#[derive(Clone, Debug)]
pub struct PlanResult {
    pub success: bool,
    pub path: Vec<Vec<f64>>,
    pub message: String,
    pub stats: PlanStats,
}

impl PlanResult {
    pub fn failure(planner: &str, message: impl Into<String>, stats: PlanStats) -> PlanResult {
        PlanResult {
            success: false,
            path: Vec::new(),
            message: message.into(),
            stats: PlanStats {
                planner: planner.to_owned(),
                ..stats
            },
        }
    }

    pub fn success(planner: &str, path: Vec<Vec<f64>>, stats: PlanStats) -> PlanResult {
        let mut stats = stats;
        stats.planner = planner.to_owned();
        stats.waypoints = path.len();
        stats.path_length = path_length(&path);
        PlanResult {
            success: true,
            path,
            message: String::new(),
            stats,
        }
    }
}

/// Starts a timer for planner statistics.
pub fn timer() -> Instant {
    Instant::now()
}

pub fn elapsed_ms(started: Instant) -> f64 {
    started.elapsed().as_secs_f64() * 1000.0
}

/// Total Euclidean polyline length.
pub fn path_length(path: &[Vec<f64>]) -> f64 {
    let mut total = 0.0;
    for window in path.windows(2) {
        let mut sum = 0.0;
        for (a, b) in window[0].iter().zip(window[1].iter()) {
            let delta = b - a;
            sum += delta * delta;
        }
        let length = sum.sqrt();
        if length.is_finite() {
            total += length;
        }
    }
    total
}

/// Validates that endpoints have the expected dimension and finite values.
pub fn endpoints_ok(space: &dyn MotionSpace, start: &[f64], goal: &[f64]) -> bool {
    start.len() == space.dimension()
        && goal.len() == space.dimension()
        && start.iter().all(|value| value.is_finite())
        && goal.iter().all(|value| value.is_finite())
        && space.is_valid(start)
        && space.is_valid(goal)
}

/// Steers from `from` toward `to` by at most `step`.
pub fn steer(
    space: &dyn MotionSpace,
    from: &[f64],
    to: &[f64],
    step: f64,
) -> Option<Vec<f64>> {
    let distance = space.distance(from, to);
    if !distance.is_finite() {
        return None;
    }
    if distance <= 1e-12 {
        return Some(from.to_vec());
    }
    let ratio = if distance <= step { 1.0 } else { step / distance };
    let mut out = vec![0.0; space.dimension()];
    space.interpolate(from, to, ratio, &mut out);
    if out.iter().all(|value| value.is_finite()) {
        Some(out)
    } else {
        None
    }
}

/// Finds the nearest node, returning `(index, distance)`.
pub fn nearest<'a, I>(nodes: I, sample: &[f64], space: &dyn MotionSpace) -> Option<(usize, f64)>
where
    I: IntoIterator<Item = &'a Vec<f64>>,
{
    let mut best: Option<(usize, f64)> = None;
    for (index, node) in nodes.into_iter().enumerate() {
        let distance = space.distance(node, sample);
        if !distance.is_finite() {
            continue;
        }
        match best {
            Some((_, best_distance)) if distance >= best_distance => {}
            _ => best = Some((index, distance)),
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn path_length_sums_segments() {
        let path = vec![
            vec![0.0, 0.0],
            vec![1.0, 0.0],
            vec![1.0, 2.0],
        ];
        assert!((path_length(&path) - 3.0).abs() < 1e-12);
        assert_eq!(path_length(&[]), 0.0);
        assert_eq!(path_length(&[vec![1.0, 2.0]]), 0.0);
    }

    #[test]
    fn failure_carries_stats() {
        let result = PlanResult::failure("rrt", "no path", PlanStats::default());
        assert!(!result.success);
        assert_eq!(result.stats.planner, "rrt");
        assert_eq!(result.message, "no path");
    }
}

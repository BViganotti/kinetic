//! Configuration spaces and path validation.

use crate::error::PlanError;
use kinetic_collision::{CollisionOptions, CollisionReport, CollisionWorld};
use kinetic_model::math::wrap_angle;
use kinetic_model::rng::Rng;
use kinetic_model::robot::{Limits, Robot};

/// Maximum number of samples used to validate one edge.
pub const MAX_EDGE_SAMPLES: usize = 4_096;
/// Default resolution for edge validation, in configuration-space units.
pub const DEFAULT_EDGE_RESOLUTION: f64 = 0.04;

/// A continuous configuration space usable by the planners.
///
/// Implementations are expected to be deterministic. `is_valid` must never
/// report an invalid state as valid; returning `false` for an internal error is
/// the conservative behavior.
pub trait MotionSpace {
    fn dimension(&self) -> usize;
    fn lower(&self) -> &[f64];
    fn upper(&self) -> &[f64];

    fn is_periodic(&self, _index: usize) -> bool {
        false
    }

    fn is_valid(&self, q: &[f64]) -> bool;

    /// Euclidean distance, using shortest arcs for periodic variables.
    fn distance(&self, a: &[f64], b: &[f64]) -> f64 {
        let dimension = self.dimension();
        if a.len() != dimension || b.len() != dimension {
            return f64::INFINITY;
        }
        let mut sum = 0.0;
        for index in 0..dimension {
            let mut delta = b[index] - a[index];
            if self.is_periodic(index) {
                delta = wrap_angle(delta);
            }
            if !delta.is_finite() {
                return f64::INFINITY;
            }
            sum += delta * delta;
        }
        sum.sqrt()
    }

    /// Linear interpolation with shortest arc handling for periodic variables.
    fn interpolate(&self, a: &[f64], b: &[f64], t: f64, out: &mut [f64]) {
        let dimension = self.dimension();
        for index in 0..dimension {
            let start = a.get(index).copied().unwrap_or(0.0);
            let end = b.get(index).copied().unwrap_or(start);
            let mut delta = end - start;
            if self.is_periodic(index) {
                delta = wrap_angle(delta);
            }
            let value = start + delta * t;
            if let Some(slot) = out.get_mut(index) {
                *slot = if self.is_periodic(index) {
                    wrap_angle(value)
                } else {
                    value
                };
            }
        }
    }

    /// Uniform sample inside the bounds.
    fn sample(&mut self, rng: &mut Rng) -> Vec<f64> {
        let dimension = self.dimension();
        let mut q = vec![0.0; dimension];
        for index in 0..dimension {
            let low = self.lower().get(index).copied().unwrap_or(0.0);
            let high = self.upper().get(index).copied().unwrap_or(low);
            q[index] = rng.range(low, high);
            if self.is_periodic(index) {
                q[index] = wrap_angle(q[index]);
            }
        }
        q
    }

    fn clamp(&self, q: &mut [f64]) {
        for index in 0..self.dimension() {
            if let Some(value) = q.get_mut(index) {
                let low = self.lower().get(index).copied().unwrap_or(0.0);
                let high = self.upper().get(index).copied().unwrap_or(low);
                if self.is_periodic(index) {
                    *value = wrap_angle(*value).clamp(low, high);
                } else {
                    *value = value.clamp(low, high);
                }
            }
        }
    }

    /// Samples every segment of a path at a fixed resolution.
    fn path_is_valid(&self, path: &[Vec<f64>], resolution: f64) -> bool {
        if path.is_empty() {
            return false;
        }
        if !self.is_valid(&path[0]) {
            return false;
        }
        for window in path.windows(2) {
            if !self.edge_is_valid(&window[0], &window[1], resolution) {
                return false;
            }
        }
        true
    }

    /// Checks a straight segment in configuration space, including endpoints.
    fn edge_is_valid(&self, a: &[f64], b: &[f64], resolution: f64) -> bool {
        let resolution = if resolution.is_finite() && resolution > 0.0 {
            resolution.clamp(1e-4, 5.0)
        } else {
            DEFAULT_EDGE_RESOLUTION
        };
        if a.len() != self.dimension() || b.len() != self.dimension() {
            return false;
        }
        if !self.is_valid(a) || !self.is_valid(b) {
            return false;
        }
        let distance = self.distance(a, b);
        if !distance.is_finite() {
            return false;
        }
        let steps = ((distance / resolution).ceil() as usize).clamp(1, MAX_EDGE_SAMPLES);
        let mut sample = vec![0.0; self.dimension()];
        for step in 1..steps {
            let t = step as f64 / steps as f64;
            self.interpolate(a, b, t, &mut sample);
            if !self.is_valid(&sample) {
                return false;
            }
        }
        true
    }

    /// Densifies a polyline so no segment exceeds `max_step`.
    fn densify(&self, path: &[Vec<f64>], max_step: f64) -> Result<Vec<Vec<f64>>, PlanError> {
        if path.is_empty() {
            return Err(PlanError::new("path is empty"));
        }
        let max_step = if max_step.is_finite() && max_step > 0.0 {
            max_step.clamp(1e-4, 10.0)
        } else {
            0.05
        };
        let mut output = Vec::new();
        output.push(path[0].clone());
        let mut sample = vec![0.0; self.dimension()];
        for window in path.windows(2) {
            let distance = self.distance(&window[0], &window[1]);
            if !distance.is_finite() {
                return Err(PlanError::new("path contains a non-finite segment"));
            }
            let steps = ((distance / max_step).ceil() as usize).clamp(1, MAX_EDGE_SAMPLES);
            for step in 1..=steps {
                let t = step as f64 / steps as f64;
                self.interpolate(&window[0], &window[1], t, &mut sample);
                output.push(sample.clone());
            }
        }
        if output.len() < 2 {
            output.push(path[path.len() - 1].clone());
        }
        Ok(output)
    }
}

/// A robot configuration space backed by the collision world.
#[derive(Clone, Debug)]
pub struct CollisionSpace {
    robot: Robot,
    world: CollisionWorld,
    options: CollisionOptions,
    lower: Vec<f64>,
    upper: Vec<f64>,
    periodic: Vec<bool>,
}

impl CollisionSpace {
    pub fn new(robot: Robot, world: CollisionWorld, options: CollisionOptions) -> CollisionSpace {
        let limits = robot.limits();
        let lower = limits.iter().map(|limit| limit.lower).collect();
        let upper = limits.iter().map(|limit| limit.upper).collect();
        let periodic = (0..robot.dof())
            .map(|index| robot.is_periodic(index))
            .collect();
        CollisionSpace {
            robot,
            world,
            options,
            lower,
            upper,
            periodic,
        }
    }

    pub fn from_robot(robot: Robot) -> CollisionSpace {
        CollisionSpace::new(robot, CollisionWorld::empty(), CollisionOptions::default())
    }

    pub fn robot(&self) -> &Robot {
        &self.robot
    }

    pub fn world(&self) -> &CollisionWorld {
        &self.world
    }

    pub fn options(&self) -> CollisionOptions {
        self.options
    }

    pub fn limits(&self) -> &[Limits] {
        self.robot.limits()
    }

    pub fn check(&self, q: &[f64]) -> Result<CollisionReport, PlanError> {
        self.world
            .check_robot(&self.robot, q, self.options)
            .map_err(|error| PlanError::new(error.message))
    }

    /// Minimum checked clearance at a configuration.
    pub fn clearance(&self, q: &[f64]) -> Result<f64, PlanError> {
        Ok(self.check(q)?.min_clearance)
    }

    pub fn home(&self) -> Vec<f64> {
        self.robot.home()
    }
}

impl MotionSpace for CollisionSpace {
    fn dimension(&self) -> usize {
        self.robot.dof()
    }

    fn lower(&self) -> &[f64] {
        &self.lower
    }

    fn upper(&self) -> &[f64] {
        &self.upper
    }

    fn is_periodic(&self, index: usize) -> bool {
        self.periodic.get(index).copied().unwrap_or(false)
    }

    fn is_valid(&self, q: &[f64]) -> bool {
        if q.len() != self.robot.dof() {
            return false;
        }
        if q.iter().any(|value| !value.is_finite()) {
            return false;
        }
        if self.robot.validate_config(q).is_err() {
            return false;
        }
        match self.world.check_robot(&self.robot, q, self.options) {
            Ok(report) => !report.colliding,
            Err(_) => false,
        }
    }

    fn sample(&mut self, rng: &mut Rng) -> Vec<f64> {
        let mut q = vec![0.0; self.robot.dof()];
        for index in 0..q.len() {
            q[index] = rng.range(self.lower[index], self.upper[index]);
            if self.periodic[index] {
                q[index] = wrap_angle(q[index]);
            }
        }
        q
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kinetic_model::robots;

    #[test]
    fn collision_space_reports_bounds_and_validity() {
        let robot = robots::arm6();
        let mut space = CollisionSpace::from_robot(robot);
        assert_eq!(space.dimension(), 6);
        assert_eq!(space.lower().len(), 6);
        assert_eq!(space.upper().len(), 6);
        assert!(space.is_valid(&space.home()));
        assert!(!space.is_valid(&[]));
        assert!(!space.is_valid(&[f64::NAN; 6]));
        assert!(!space.is_valid(&[99.0; 6]));
        let sample = space.sample(&mut Rng::new(1));
        assert_eq!(sample.len(), 6);
        assert!(sample.iter().all(|value| value.is_finite()));
    }

    #[test]
    fn distance_uses_shortest_arc_for_periodic_variables() {
        let robot = robots::mobile();
        let space = CollisionSpace::from_robot(robot);
        let a = vec![0.0, 0.0, 3.1, 0.0, 0.0, 0.0];
        let b = vec![0.0, 0.0, -3.1, 0.0, 0.0, 0.0];
        let distance = space.distance(&a, &b);
        assert!(distance < 0.1, "distance was {}", distance);
        let mut output = vec![0.0; 6];
        space.interpolate(&a, &b, 0.5, &mut output);
        assert!(output[2].abs() > 3.0);
        assert_eq!(space.distance(&a, &[0.0; 3]), f64::INFINITY);
    }

    #[test]
    fn edge_validation_samples_the_interior() {
        let robot = robots::arm6();
        let space = CollisionSpace::from_robot(robot);
        let start = space.home();
        let mut end = start.clone();
        end[0] = 0.5;
        assert!(space.edge_is_valid(&start, &end, 0.05));
        assert!(space.path_is_valid(&[start.clone(), end.clone()], 0.05));
        assert!(!space.path_is_valid(&[], 0.05));
        assert!(!space.path_is_valid(&[start, vec![f64::INFINITY; 6]], 0.05));
    }

    #[test]
    fn densify_produces_bounded_steps() {
        let robot = robots::arm6();
        let space = CollisionSpace::from_robot(robot);
        let a = space.home();
        let mut b = a.clone();
        b[1] = 1.0;
        let dense = space.densify(&[a, b], 0.05).expect("densify");
        assert!(dense.len() > 10);
        for window in dense.windows(2) {
            assert!(space.distance(&window[0], &window[1]) <= 0.06);
        }
        assert!(space.densify(&[], 0.05).is_err());
    }

    #[test]
    fn malformed_resolutions_are_sanitized() {
        let robot = robots::arm6();
        let space = CollisionSpace::from_robot(robot);
        let a = space.home();
        let b = a.clone();
        assert!(space.edge_is_valid(&a, &b, 0.0));
        assert!(space.edge_is_valid(&a, &b, f64::NAN));
    }
}

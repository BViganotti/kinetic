//! Time parameterization and trajectory validation.
//!
//! A planned geometric path is densified, given a velocity/acceleration-feasible
//! speed profile, and sampled into a timed trajectory. Validation is independent
//! of construction: it measures every sample against the robot's limits and the
//! constructor dilates time until the discrete trajectory passes.

use crate::error::PlanError;
use kinetic_model::math::wrap_angle;
use kinetic_model::robot::{Limits, Robot};

/// Maximum samples in one trajectory.
pub const MAX_TRAJECTORY_SAMPLES: usize = 50_000;
/// Maximum knots after densification.
pub const MAX_TRAJECTORY_KNOTS: usize = 4_096;

/// Time parameterization settings.
#[derive(Clone, Debug)]
pub struct TimeOptions {
    /// Maximum configuration-space step while densifying the geometric path.
    pub path_resolution: f64,
    /// Fraction of each joint velocity limit used by the profile.
    pub velocity_fraction: f64,
    /// Fraction of each joint acceleration limit used by the profile.
    pub acceleration_fraction: f64,
    /// Target time between emitted samples, in seconds.
    pub time_step: f64,
    /// Maximum uniform time dilations attempted to satisfy validation.
    pub max_dilation_steps: usize,
}

impl Default for TimeOptions {
    fn default() -> TimeOptions {
        TimeOptions {
            path_resolution: 0.04,
            velocity_fraction: 0.7,
            acceleration_fraction: 0.5,
            time_step: 0.04,
            max_dilation_steps: 30,
        }
    }
}

impl TimeOptions {
    fn sanitized(self) -> TimeOptions {
        TimeOptions {
            path_resolution: if self.path_resolution.is_finite() && self.path_resolution > 0.0 {
                self.path_resolution.clamp(1e-4, 1.0)
            } else {
                0.04
            },
            velocity_fraction: if self.velocity_fraction.is_finite() {
                self.velocity_fraction.clamp(0.01, 1.0)
            } else {
                0.7
            },
            acceleration_fraction: if self.acceleration_fraction.is_finite() {
                self.acceleration_fraction.clamp(0.01, 1.0)
            } else {
                0.5
            },
            time_step: if self.time_step.is_finite() && self.time_step > 0.0 {
                self.time_step.clamp(1e-4, 1.0)
            } else {
                0.04
            },
            max_dilation_steps: self.max_dilation_steps.min(200),
        }
    }
}

/// One timed sample.
#[derive(Clone, Debug, PartialEq)]
pub struct TrajectorySample {
    pub time: f64,
    pub position: Vec<f64>,
    pub velocity: Vec<f64>,
}

/// A time-parameterized trajectory with per-joint limits.
#[derive(Clone, Debug)]
pub struct Trajectory {
    pub samples: Vec<TrajectorySample>,
    pub duration: f64,
    pub dof: usize,
    pub limits: Vec<Limits>,
    pub periodic: Vec<bool>,
}

impl Trajectory {
    pub fn len(&self) -> usize {
        self.samples.len()
    }

    pub fn is_empty(&self) -> bool {
        self.samples.is_empty()
    }

    pub fn start_position(&self) -> Option<&[f64]> {
        self.samples
            .first()
            .map(|sample| sample.position.as_slice())
    }

    pub fn end_position(&self) -> Option<&[f64]> {
        self.samples.last().map(|sample| sample.position.as_slice())
    }

    /// Linear position interpolation at a wall-clock time.
    pub fn position_at(&self, time: f64) -> Option<Vec<f64>> {
        if self.samples.len() < 2 {
            return self.samples.first().map(|sample| sample.position.clone());
        }
        let (index, fraction) = self.locate(time)?;
        let a = &self.samples[index].position;
        let b = &self.samples[index + 1].position;
        let mut out = Vec::with_capacity(self.dof);
        for joint in 0..self.dof {
            let start = a.get(joint).copied().unwrap_or(0.0);
            let end = b.get(joint).copied().unwrap_or(start);
            out.push(start + (end - start) * fraction);
        }
        Some(out)
    }

    /// Linear velocity interpolation at a wall-clock time.
    pub fn velocity_at(&self, time: f64) -> Option<Vec<f64>> {
        if self.samples.len() < 2 {
            return self.samples.first().map(|sample| sample.velocity.clone());
        }
        let (index, fraction) = self.locate(time)?;
        let a = &self.samples[index].velocity;
        let b = &self.samples[index + 1].velocity;
        let mut out = Vec::with_capacity(self.dof);
        for joint in 0..self.dof {
            let start = a.get(joint).copied().unwrap_or(0.0);
            let end = b.get(joint).copied().unwrap_or(start);
            out.push(start + (end - start) * fraction);
        }
        Some(out)
    }

    fn locate(&self, time: f64) -> Option<(usize, f64)> {
        if self.samples.len() < 2 || !time.is_finite() {
            return self.samples.first().map(|_| (0, 0.0));
        }
        if time <= self.samples[0].time {
            return Some((0, 0.0));
        }
        let last = self.samples.len() - 1;
        if time >= self.samples[last].time {
            return Some((last.saturating_sub(1), 1.0));
        }
        let mut low = 0usize;
        let mut high = last;
        while low + 1 < high {
            let middle = (low + high) / 2;
            if self.samples[middle].time <= time {
                low = middle;
            } else {
                high = middle;
            }
        }
        let span = self.samples[high].time - self.samples[low].time;
        if span <= 0.0 {
            return Some((low, 0.0));
        }
        Some((low, (time - self.samples[low].time) / span))
    }

    /// Uniformly scales the time axis, reducing velocities and accelerations.
    pub fn dilate_time(&mut self, factor: f64) {
        if !factor.is_finite() || factor <= 0.0 {
            return;
        }
        for sample in &mut self.samples {
            sample.time *= factor;
            for velocity in &mut sample.velocity {
                *velocity /= factor;
            }
        }
        self.duration *= factor;
    }

    pub fn validate(&self) -> TrajectoryValidation {
        validate_trajectory(self)
    }
}

/// Independent trajectory validation result.
#[derive(Clone, Debug)]
pub struct TrajectoryValidation {
    pub valid: bool,
    pub max_velocity_ratio: f64,
    pub max_acceleration_ratio: f64,
    pub max_position_jump: f64,
    pub violations: Vec<String>,
}

impl TrajectoryValidation {
    fn empty() -> TrajectoryValidation {
        TrajectoryValidation {
            valid: true,
            max_velocity_ratio: 0.0,
            max_acceleration_ratio: 0.0,
            max_position_jump: 0.0,
            violations: Vec::new(),
        }
    }

    fn violate(&mut self, message: impl Into<String>) {
        self.valid = false;
        if self.violations.len() < 16 {
            self.violations.push(message.into());
        }
    }
}

/// Validates a trajectory against its stored limits.
pub fn validate_trajectory(trajectory: &Trajectory) -> TrajectoryValidation {
    let mut validation = TrajectoryValidation::empty();
    if trajectory.samples.is_empty() {
        validation.violate("trajectory has no samples");
        return validation;
    }
    if trajectory.samples.len() > MAX_TRAJECTORY_SAMPLES {
        validation.violate("trajectory sample count exceeds the limit");
    }
    if trajectory.limits.len() != trajectory.dof {
        validation.violate("trajectory limits do not match DOF");
        return validation;
    }
    if trajectory.duration <= 0.0 || !trajectory.duration.is_finite() {
        validation.violate("trajectory duration must be positive");
    }
    let mut previous_time = f64::NEG_INFINITY;
    for (index, sample) in trajectory.samples.iter().enumerate() {
        if !sample.time.is_finite() || sample.time < previous_time {
            validation.violate(format!("sample {} has a non-monotonic time", index));
            break;
        }
        if sample.position.len() != trajectory.dof || sample.velocity.len() != trajectory.dof {
            validation.violate(format!("sample {} has the wrong dimension", index));
            break;
        }
        if sample.position.iter().any(|value| !value.is_finite())
            || sample.velocity.iter().any(|value| !value.is_finite())
        {
            validation.violate(format!("sample {} contains non-finite values", index));
        }
        for (joint, limits) in trajectory.limits.iter().enumerate() {
            let speed = sample.velocity[joint].abs();
            let ratio = speed / limits.max_velocity;
            validation.max_velocity_ratio = validation.max_velocity_ratio.max(ratio);
            if ratio > 1.02 {
                validation.violate(format!(
                    "joint {} velocity ratio {:.3} at sample {}",
                    joint, ratio, index
                ));
            }
        }
        previous_time = sample.time;
    }
    if trajectory.samples.len() < 2 {
        if trajectory.duration > 0.0 {
            validation.violate("trajectory with a positive duration needs two samples");
        }
        return validation;
    }
    if (trajectory.samples[0].time).abs() > 1e-9 {
        validation.violate("trajectory must start at time zero");
    }
    if (trajectory
        .samples
        .last()
        .map(|sample| sample.time)
        .unwrap_or(0.0)
        - trajectory.duration)
        .abs()
        > 1e-6
    {
        validation.violate("trajectory duration does not match the final sample time");
    }
    for window in trajectory.samples.windows(2) {
        let dt = window[1].time - window[0].time;
        if !dt.is_finite() || dt <= 0.0 {
            validation.violate("trajectory has a non-positive time step");
            continue;
        }
        let mut distance_squared = 0.0;
        for (a, b) in window[0].position.iter().zip(window[1].position.iter()) {
            let delta = b - a;
            distance_squared += delta * delta;
        }
        let jump = distance_squared.sqrt();
        validation.max_position_jump = validation.max_position_jump.max(jump);
        let speed_estimate = {
            let a = window[0]
                .velocity
                .iter()
                .fold(0.0f64, |acc, value| acc + value * value)
                .sqrt();
            let b = window[1]
                .velocity
                .iter()
                .fold(0.0f64, |acc, value| acc + value * value)
                .sqrt();
            a.max(b)
        };
        if jump > speed_estimate * dt * 2.0 + 1e-6 {
            validation.violate(format!(
                "position jump {:.6} exceeds velocity bound at t={:.6}",
                jump, window[0].time
            ));
        }
        for (joint, limits) in trajectory.limits.iter().enumerate() {
            let delta_speed = window[1].velocity[joint] - window[0].velocity[joint];
            let acceleration = delta_speed.abs() / dt;
            let ratio = acceleration / limits.max_acceleration;
            validation.max_acceleration_ratio = validation.max_acceleration_ratio.max(ratio);
            if ratio > 1.05 {
                validation.violate(format!(
                    "joint {} acceleration ratio {:.3} at sample {}",
                    joint, ratio, window[0].time
                ));
            }
        }
    }
    validation
}

fn distance(a: &[f64], b: &[f64], periodic: &[bool]) -> f64 {
    let mut sum = 0.0;
    for index in 0..a.len().min(b.len()) {
        let mut delta = b[index] - a[index];
        if periodic.get(index).copied().unwrap_or(false) {
            delta = wrap_angle(delta);
        }
        sum += delta * delta;
    }
    sum.sqrt()
}

fn interpolate(a: &[f64], b: &[f64], fraction: f64, periodic: &[bool], out: &mut [f64]) {
    for index in 0..out.len() {
        let start = a.get(index).copied().unwrap_or(0.0);
        let end = b.get(index).copied().unwrap_or(start);
        let mut delta = end - start;
        if periodic.get(index).copied().unwrap_or(false) {
            delta = wrap_angle(delta);
        }
        let value = start + delta * fraction;
        out[index] = if periodic.get(index).copied().unwrap_or(false) {
            wrap_angle(value)
        } else {
            value
        };
    }
}

fn densify(
    robot: &Robot,
    path: &[Vec<f64>],
    resolution: f64,
    periodic: &[bool],
) -> Result<Vec<Vec<f64>>, PlanError> {
    if path.is_empty() {
        return Err(PlanError::new("a trajectory needs at least one path point"));
    }
    let mut knots: Vec<Vec<f64>> = Vec::new();
    knots.push(path[0].clone());
    let mut buffer = vec![0.0; robot.dof()];
    for window in path.windows(2) {
        let length = distance(&window[0], &window[1], periodic);
        if !length.is_finite() {
            return Err(PlanError::new("path contains a non-finite segment"));
        }
        if length <= 1e-12 {
            continue;
        }
        let steps = ((length / resolution).ceil() as usize).clamp(1, MAX_TRAJECTORY_KNOTS);
        for step in 1..steps {
            interpolate(
                &window[0],
                &window[1],
                step as f64 / steps as f64,
                periodic,
                &mut buffer,
            );
            knots.push(buffer.clone());
            if knots.len() >= MAX_TRAJECTORY_KNOTS {
                return Err(PlanError::new("path densification exceeded the knot limit"));
            }
        }
        knots.push(window[1].clone());
        if knots.len() >= MAX_TRAJECTORY_KNOTS {
            return Err(PlanError::new("path densification exceeded the knot limit"));
        }
    }
    if knots.len() < 2 {
        return Err(PlanError::new("path has zero length"));
    }
    Ok(knots)
}

/// Time-parameterizes a collision-valid geometric path.
pub fn time_parameterize(
    robot: &Robot,
    path: &[Vec<f64>],
    options: TimeOptions,
) -> Result<Trajectory, PlanError> {
    let options = options.sanitized();
    if path.is_empty() {
        return Err(PlanError::new("a trajectory needs at least one path point"));
    }
    if path
        .iter()
        .any(|q| q.len() != robot.dof() || q.iter().any(|value| !value.is_finite()))
    {
        return Err(PlanError::new(
            "path points must be finite and match the robot DOF",
        ));
    }
    let mut periodic = Vec::with_capacity(robot.dof());
    for index in 0..robot.dof() {
        periodic.push(robot.is_periodic(index));
    }
    let stationary = path
        .windows(2)
        .all(|window| distance(&window[0], &window[1], &periodic) <= 1e-12);
    if stationary {
        let mut zero = vec![0.0; robot.dof()];
        for (index, point) in path[0].iter().enumerate() {
            if index < zero.len() {
                zero[index] = *point;
            }
        }
        let samples = vec![
            TrajectorySample {
                time: 0.0,
                position: zero.clone(),
                velocity: vec![0.0; robot.dof()],
            },
            TrajectorySample {
                time: 0.001,
                position: zero,
                velocity: vec![0.0; robot.dof()],
            },
        ];
        return Ok(Trajectory {
            samples,
            duration: 0.001,
            dof: robot.dof(),
            limits: robot.limits().to_vec(),
            periodic,
        });
    }
    // Unwrap periodic variables into one continuous branch. The trajectory is a
    // physical motion; consumers can wrap positions for display. This avoids
    // artificial 2*pi jumps at the joint range boundary.
    let mut continuous_path = path.to_vec();
    for point in 1..continuous_path.len() {
        for joint in 0..robot.dof() {
            if periodic[joint] {
                let previous = continuous_path[point - 1][joint];
                let delta = wrap_angle(continuous_path[point][joint] - previous);
                continuous_path[point][joint] = previous + delta;
            }
        }
    }
    let continuous_periodic = vec![false; robot.dof()];
    let mut knots = densify(
        robot,
        &continuous_path,
        options.path_resolution,
        &continuous_periodic,
    )?;
    if knots.len() == 2 {
        let mut midpoint = vec![0.0; robot.dof()];
        interpolate(
            &knots[0],
            &knots[1],
            0.5,
            &continuous_periodic,
            &mut midpoint,
        );
        knots.insert(1, midpoint);
    }
    let knot_count = knots.len();
    let mut deltas: Vec<Vec<f64>> = Vec::with_capacity(knot_count - 1);
    let mut lengths: Vec<f64> = Vec::with_capacity(knot_count - 1);
    let mut speed_caps: Vec<f64> = Vec::with_capacity(knot_count - 1);
    let mut acceleration_caps: Vec<f64> = Vec::with_capacity(knot_count - 1);
    for window in knots.windows(2) {
        let mut delta = vec![0.0; robot.dof()];
        let mut squared = 0.0;
        for joint in 0..robot.dof() {
            let mut value = window[1][joint] - window[0][joint];
            if periodic[joint] {
                value = wrap_angle(value);
            }
            delta[joint] = value;
            squared += value * value;
        }
        let length = squared.sqrt();
        if !length.is_finite() || length <= 1e-12 {
            continue;
        }
        let mut speed_cap = f64::INFINITY;
        let mut acceleration_cap = f64::INFINITY;
        let limits = robot.limits();
        for joint in 0..robot.dof() {
            let tangent = (delta[joint] / length).abs();
            if tangent <= 1e-12 {
                continue;
            }
            speed_cap =
                speed_cap.min(limits[joint].max_velocity * options.velocity_fraction / tangent);
            acceleration_cap = acceleration_cap
                .min(limits[joint].max_acceleration * options.acceleration_fraction / tangent);
        }
        if !speed_cap.is_finite() || speed_cap <= 0.0 {
            return Err(PlanError::new("path segment has no feasible speed cap"));
        }
        if !acceleration_cap.is_finite() || acceleration_cap <= 0.0 {
            return Err(PlanError::new(
                "path segment has no feasible acceleration cap",
            ));
        }
        speed_caps.push(speed_cap.min(10_000.0));
        acceleration_caps.push(acceleration_cap.clamp(1e-4, 1_000_000.0));
        lengths.push(length);
        deltas.push(delta);
    }
    if lengths.is_empty() {
        return Err(PlanError::new("path has zero length"));
    }
    let segment_count = lengths.len();
    let mut speeds = vec![0.0f64; segment_count + 1];
    for knot in 1..segment_count {
        let incoming = speed_caps[knot - 1];
        let outgoing = speed_caps[knot];
        let mut cap = incoming.min(outgoing);
        let in_dir = &deltas[knot - 1];
        let out_dir = &deltas[knot];
        let dot = in_dir
            .iter()
            .zip(out_dir.iter())
            .map(|(a, b)| a * b)
            .sum::<f64>()
            / (lengths[knot - 1] * lengths[knot]);
        // Slow down at sharp turns; this reduces acceleration spikes without
        // stopping the whole trajectory.
        if dot.is_finite() && dot < 0.75 {
            cap *= 0.35;
        }
        speeds[knot] = cap;
    }
    speeds[0] = 0.0;
    speeds[segment_count] = 0.0;
    for index in 1..=segment_count {
        let previous = speeds[index - 1];
        let acceleration = acceleration_caps[index - 1];
        let limit = (previous * previous + 2.0 * acceleration * lengths[index - 1]).sqrt();
        speeds[index] = speeds[index].min(limit);
    }
    for index in (0..segment_count).rev() {
        let next = speeds[index + 1];
        let acceleration = acceleration_caps[index];
        let limit = (next * next + 2.0 * acceleration * lengths[index]).sqrt();
        speeds[index] = speeds[index].min(limit);
    }
    speeds[0] = 0.0;
    speeds[segment_count] = 0.0;
    if speeds
        .iter()
        .any(|value| !value.is_finite() || *value < 0.0)
    {
        return Err(PlanError::new("speed profile produced non-finite values"));
    }
    let mut samples: Vec<TrajectorySample> = Vec::new();
    let mut time = 0.0f64;
    let mut position = vec![0.0; robot.dof()];
    let mut velocity = vec![0.0; robot.dof()];
    let mut buffer = vec![0.0; robot.dof()];
    samples.push(TrajectorySample {
        time,
        position: knots[0].clone(),
        velocity: vec![0.0; robot.dof()],
    });
    for segment in 0..segment_count {
        let ds = lengths[segment];
        let v0 = speeds[segment];
        let v1 = speeds[segment + 1];
        let sum = v0 + v1;
        let dt = if sum > 1e-9 {
            2.0 * ds / sum
        } else {
            (2.0 * ds / acceleration_caps[segment]).sqrt()
        };
        if !dt.is_finite() || dt <= 0.0 {
            return Err(PlanError::new("segment timing is not finite"));
        }
        let acceleration = (v1 * v1 - v0 * v0) / (2.0 * ds);
        let tangent = &deltas[segment];
        let steps = ((dt / options.time_step).ceil() as usize).clamp(1, 32);
        for step in 1..=steps {
            let local_time = dt * step as f64 / steps as f64;
            let travelled =
                (v0 * local_time + 0.5 * acceleration * local_time * local_time).clamp(0.0, ds);
            let fraction = travelled / ds;
            if step == steps {
                position.clone_from(&knots[segment + 1]);
                let speed = v1;
                for joint in 0..robot.dof() {
                    velocity[joint] = tangent[joint] / ds * speed;
                }
            } else {
                interpolate(
                    &knots[segment],
                    &knots[segment + 1],
                    fraction,
                    &continuous_periodic,
                    &mut buffer,
                );
                position.clone_from(&buffer);
                let speed = (v0 * v0 + 2.0 * acceleration * travelled).max(0.0).sqrt();
                for joint in 0..robot.dof() {
                    velocity[joint] = tangent[joint] / ds * speed;
                }
            }
            time += dt / steps as f64;
            if samples.len() >= MAX_TRAJECTORY_SAMPLES {
                return Err(PlanError::new("trajectory sample count exceeded the limit"));
            }
            samples.push(TrajectorySample {
                time,
                position: position.clone(),
                velocity: velocity.clone(),
            });
        }
    }
    let mut trajectory = Trajectory {
        samples,
        duration: time,
        dof: robot.dof(),
        limits: robot.limits().to_vec(),
        periodic,
    };
    let mut validation = validate_trajectory(&trajectory);
    let mut dilations = 0usize;
    while !validation.valid && dilations < options.max_dilation_steps {
        trajectory.dilate_time(1.35);
        dilations += 1;
        if trajectory.duration > 1e9 {
            break;
        }
        validation = validate_trajectory(&trajectory);
    }
    if !validation.valid {
        return Err(PlanError::new(format!(
            "trajectory failed validation after {} dilations: {:?}",
            dilations, validation.violations
        )));
    }
    Ok(trajectory)
}

#[cfg(test)]
mod tests {
    use super::*;
    use kinetic_model::robots;

    #[test]
    fn straight_path_is_time_parameterized() {
        let robot = robots::arm6();
        let mut start = robot.home();
        start[1] = 0.4;
        start[2] = -0.8;
        let mut end = start.clone();
        end[1] = 1.0;
        end[3] = 0.6;
        let trajectory = time_parameterize(
            &robot,
            &[start.clone(), end.clone()],
            TimeOptions::default(),
        )
        .expect("trajectory");
        assert_eq!(trajectory.start_position(), Some(start.as_slice()));
        assert_eq!(trajectory.end_position(), Some(end.as_slice()));
        assert!(trajectory.duration > 0.0);
        let validation = trajectory.validate();
        assert!(validation.valid, "{:?}", validation);
        assert!(validation.max_velocity_ratio <= 1.02);
        assert!(validation.max_acceleration_ratio <= 1.05);
        assert_eq!(trajectory.samples[0].velocity, vec![0.0; 6]);
        let last = trajectory.samples.last().expect("last");
        assert!(last.velocity.iter().all(|value| value.abs() < 1e-9));
    }

    #[test]
    fn sharp_corners_are_validated() {
        let robot = robots::arm6();
        let mut a = robot.home();
        a[1] = 0.3;
        let mut b = a.clone();
        b[1] = 1.2;
        b[3] = 1.0;
        let mut c = b.clone();
        c[1] = 0.2;
        c[3] = -1.0;
        let trajectory = time_parameterize(
            &robot,
            &[a, b, c],
            TimeOptions {
                time_step: 0.02,
                ..TimeOptions::default()
            },
        )
        .expect("trajectory");
        let validation = trajectory.validate();
        assert!(validation.valid, "{:?}", validation);
    }

    #[test]
    fn interpolation_is_continuous() {
        let robot = robots::arm6();
        let start = robot.home();
        let mut end = start.clone();
        end[0] = 0.8;
        let trajectory = time_parameterize(
            &robot,
            &[start, end],
            TimeOptions {
                path_resolution: 0.02,
                ..TimeOptions::default()
            },
        )
        .expect("trajectory");
        let midpoint = trajectory
            .position_at(trajectory.duration * 0.5)
            .expect("midpoint");
        assert_eq!(midpoint.len(), 6);
        let at_start = trajectory.position_at(-1.0).expect("start");
        assert_eq!(at_start, trajectory.samples[0].position);
        let at_end = trajectory
            .position_at(trajectory.duration + 1.0)
            .expect("end");
        assert_eq!(at_end, trajectory.end_position().expect("end").to_vec());
        assert!(trajectory.velocity_at(trajectory.duration * 0.5).is_some());
    }

    #[test]
    fn deterministic_output() {
        let robot = robots::arm6();
        let start = robot.home();
        let mut end = start.clone();
        end[2] = -0.7;
        let a = time_parameterize(
            &robot,
            &[start.clone(), end.clone()],
            TimeOptions::default(),
        )
        .expect("a");
        let b = time_parameterize(&robot, &[start, end], TimeOptions::default()).expect("b");
        assert_eq!(a.duration, b.duration);
        assert_eq!(a.samples, b.samples);
    }

    #[test]
    fn malformed_paths_are_rejected() {
        let robot = robots::arm6();
        assert!(time_parameterize(&robot, &[], TimeOptions::default()).is_err());
        let stationary = time_parameterize(&robot, &[robot.home()], TimeOptions::default())
            .expect("stationary path");
        assert!(stationary.validate().valid);
        assert_eq!(stationary.start_position(), stationary.end_position());
        assert!(time_parameterize(
            &robot,
            &[vec![0.0; 3], robot.home()],
            TimeOptions::default()
        )
        .is_err());
        let mut bad = robot.home();
        bad[2] = f64::NAN;
        assert!(time_parameterize(&robot, &[robot.home(), bad], TimeOptions::default()).is_err());
        let same = robot.home();
        let stationary = time_parameterize(&robot, &[same.clone(), same], TimeOptions::default())
            .expect("stationary path");
        assert!(stationary.validate().valid);
    }

    #[test]
    fn validation_detects_velocity_violation() {
        let robot = robots::arm6();
        let limits = robot.limits().to_vec();
        let mut trajectory = Trajectory {
            samples: vec![
                TrajectorySample {
                    time: 0.0,
                    position: vec![0.0; 6],
                    velocity: vec![0.0; 6],
                },
                TrajectorySample {
                    time: 1.0,
                    position: vec![1.0; 6],
                    velocity: vec![100.0; 6],
                },
            ],
            duration: 1.0,
            dof: 6,
            limits,
            periodic: vec![false; 6],
        };
        let validation = validate_trajectory(&trajectory);
        assert!(!validation.valid);
        assert!(validation.max_velocity_ratio > 1.0);
        trajectory.dilate_time(100.0);
        assert!(trajectory.samples[0].time == 0.0);
    }

    #[test]
    fn speed_profile_respects_fractions() {
        let robot = robots::arm6();
        let mut start = robot.home();
        start[1] = 0.2;
        let mut end = start.clone();
        end[1] = 1.4;
        let trajectory = time_parameterize(
            &robot,
            &[start, end],
            TimeOptions {
                velocity_fraction: 0.25,
                acceleration_fraction: 0.25,
                ..TimeOptions::default()
            },
        )
        .expect("trajectory");
        let validation = trajectory.validate();
        assert!(validation.valid);
        assert!(validation.max_velocity_ratio <= 0.3);
    }
}

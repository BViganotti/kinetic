//! Damped-least-squares inverse kinematics with deterministic restarts.
//!
//! The solver is numerical and honest: it reports the achieved position and
//! orientation residuals, the number of attempts and a `success` flag. It never
//! claims a target is reachable when the residual is above tolerance.

use crate::error::KinematicsError;
use crate::fk::{check_config, fk};
use crate::jacobian::{jacobian, Jacobian};
use kinetic_model::math::{wrap_angle, Pose, Quat, Vec3};
use kinetic_model::rng::Rng;
use kinetic_model::robot::Robot;

/// Inverse-kinematics solver settings.
#[derive(Clone, Copy, Debug)]
pub struct IkOptions {
    /// Maximum position residual in meters and orientation residual in radians.
    pub tolerance: f64,
    /// Iterations per attempt.
    pub max_iterations: usize,
    /// Additional random restarts after the supplied initial guess.
    pub restarts: usize,
    /// Deterministic seed for restarts.
    pub seed: u64,
    /// Base damping for the damped-least-squares step.
    pub damping: f64,
    /// Maximum norm of one configuration step.
    pub max_step: f64,
}

impl Default for IkOptions {
    fn default() -> IkOptions {
        IkOptions {
            tolerance: 1e-8,
            max_iterations: 180,
            restarts: 8,
            seed: 0x6b69_6e65_7469_63,
            damping: 1e-4,
            max_step: 0.35,
        }
    }
}

impl IkOptions {
    fn sanitized(self) -> IkOptions {
        IkOptions {
            tolerance: if self.tolerance.is_finite() && self.tolerance > 0.0 {
                self.tolerance.clamp(1e-12, 1.0)
            } else {
                1e-8
            },
            max_iterations: self.max_iterations.clamp(1, 10_000),
            restarts: self.restarts.min(64),
            seed: self.seed,
            damping: if self.damping.is_finite() && self.damping > 0.0 {
                self.damping.clamp(1e-12, 1.0)
            } else {
                1e-4
            },
            max_step: if self.max_step.is_finite() && self.max_step > 0.0 {
                self.max_step.clamp(1e-6, 2.0)
            } else {
                0.35
            },
        }
    }
}

/// The best solution found by an IK request.
#[derive(Clone, Debug)]
pub struct IkSolution {
    pub q: Vec<f64>,
    pub position_error: f64,
    pub orientation_error: f64,
    pub iterations: usize,
    pub attempts: usize,
    pub success: bool,
}

impl IkSolution {
    pub fn residual(&self) -> f64 {
        self.position_error.max(self.orientation_error)
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct PoseError {
    position: Vec3,
    rotation: Vec3,
}

impl PoseError {
    fn metric(self) -> f64 {
        (self.position.norm_squared() + self.rotation.norm_squared()).sqrt()
    }

    fn position_norm(self) -> f64 {
        self.position.norm()
    }

    fn rotation_norm(self) -> f64 {
        self.rotation.norm()
    }

    fn converged(self, tolerance: f64) -> bool {
        self.position_norm() <= tolerance && self.rotation_norm() <= tolerance
    }
}

/// Solves IK from a required initial configuration.
pub fn solve(
    robot: &Robot,
    target: Pose,
    initial: &[f64],
    options: IkOptions,
) -> Result<IkSolution, KinematicsError> {
    check_config(robot, initial)?;
    if !target.is_finite() {
        return Err(KinematicsError::new("IK target must be finite"));
    }
    let orientation = target
        .orientation
        .normalized()
        .ok_or_else(|| KinematicsError::new("IK target orientation is degenerate"))?;
    let target = Pose::new(target.position, orientation);
    let options = options.sanitized();
    if robot.dof() == 0 {
        let error = pose_error(robot, initial, target)?;
        return Ok(IkSolution {
            q: initial.to_vec(),
            position_error: error.position_norm(),
            orientation_error: error.rotation_norm(),
            iterations: 0,
            attempts: 1,
            success: error.converged(options.tolerance),
        });
    }
    let mut rng = Rng::new(options.seed);
    let lower: Vec<f64> = robot.limits().iter().map(|limits| limits.lower).collect();
    let upper: Vec<f64> = robot.limits().iter().map(|limits| limits.upper).collect();
    let mut best_q = robot.sanitize(initial);
    let mut best_error = pose_error(robot, &best_q, target)?;
    let mut best_attempt = 0;
    let mut total_iterations = 0;
    let total_attempts = options.restarts.saturating_add(1);

    for attempt in 0..total_attempts {
        let mut q = if attempt == 0 {
            robot.sanitize(initial)
        } else {
            let mut sample = vec![0.0; robot.dof()];
            rng.sample_box(&lower, &upper, &mut sample);
            robot.sanitize(&sample)
        };
        let mut error = pose_error(robot, &q, target)?;
        let mut attempt_best = error;
        let mut attempt_best_q = q.clone();
        for _ in 0..options.max_iterations {
            total_iterations += 1;
            if error.converged(options.tolerance) {
                break;
            }
            let jac = match jacobian(robot, &q) {
                Ok(jac) => jac,
                Err(_) => break,
            };
            let step = match dls_step(&jac, error, options.damping) {
                Some(step) => step,
                None => break,
            };
            let step_norm = step
                .iter()
                .fold(0.0f64, |acc, value| acc + value * value)
                .sqrt();
            if !step_norm.is_finite() || step_norm <= 1e-14 {
                break;
            }
            let scale = if step_norm > options.max_step {
                options.max_step / step_norm
            } else {
                1.0
            };
            let mut improved = false;
            let mut alpha = scale;
            for _ in 0..8 {
                let mut candidate = vec![0.0; q.len()];
                for index in 0..q.len() {
                    let raw = q[index] + alpha * step[index];
                    candidate[index] = if robot.is_periodic(index) {
                        wrap_angle(raw)
                    } else {
                        robot.limits()[index].clamp(raw)
                    };
                }
                let candidate_error = pose_error(robot, &candidate, target)?;
                if candidate_error.metric() + 1e-15 < error.metric() {
                    q = candidate;
                    error = candidate_error;
                    improved = true;
                    break;
                }
                alpha *= 0.5;
            }
            if error.metric() + 1e-15 < attempt_best.metric() {
                attempt_best = error;
                attempt_best_q = q.clone();
            }
            if !improved {
                break;
            }
        }
        if attempt_best.metric() < best_error.metric() {
            best_error = attempt_best;
            best_q = attempt_best_q;
            best_attempt = attempt;
        }
        if best_error.converged(options.tolerance) {
            break;
        }
    }
    Ok(IkSolution {
        q: best_q,
        position_error: best_error.position_norm(),
        orientation_error: best_error.rotation_norm(),
        iterations: total_iterations,
        attempts: best_attempt + 1,
        success: best_error.converged(options.tolerance),
    })
}

/// Solves IK starting from the robot's home configuration.
pub fn solve_home(
    robot: &Robot,
    target: Pose,
    options: IkOptions,
) -> Result<IkSolution, KinematicsError> {
    solve(robot, target, &robot.home(), options)
}

fn pose_error(robot: &Robot, q: &[f64], target: Pose) -> Result<PoseError, KinematicsError> {
    let current = fk(robot, q)?.ee_pose;
    let current_orientation = Quat::from_mat3(current.rotation);
    let relative = target.orientation * current_orientation.conjugate();
    Ok(PoseError {
        position: target.position - current.translation,
        rotation: relative.to_rotation_vector(),
    })
}

fn dls_step(jac: &Jacobian, error: PoseError, damping: f64) -> Option<Vec<f64>> {
    let dimension = jac.dimension();
    if dimension == 0 {
        return None;
    }
    let columns = jac.columns();
    let mut normal = [[0.0f64; 6]; 6];
    for row in 0..6 {
        for column in 0..6 {
            let mut sum = 0.0;
            for joint in 0..dimension {
                sum += columns[joint][row] * columns[joint][column];
            }
            normal[row][column] = sum;
        }
    }
    let damping_squared = damping * damping;
    for diagonal in 0..6 {
        normal[diagonal][diagonal] += damping_squared;
    }
    let rhs = [
        error.position.x,
        error.position.y,
        error.position.z,
        error.rotation.x,
        error.rotation.y,
        error.rotation.z,
    ];
    let solved = solve6(normal, rhs)?;
    let mut step = vec![0.0; dimension];
    for joint in 0..dimension {
        let mut sum = 0.0;
        for row in 0..6 {
            sum += columns[joint][row] * solved[row];
        }
        step[joint] = sum;
    }
    if step.iter().all(|value| value.is_finite()) {
        Some(step)
    } else {
        None
    }
}

/// Gaussian elimination with partial pivoting for a 6x6 system.
fn solve6(mut matrix: [[f64; 6]; 6], mut rhs: [f64; 6]) -> Option<[f64; 6]> {
    for column in 0..6 {
        let mut pivot = column;
        let mut best = matrix[column][column].abs();
        for row in (column + 1)..6 {
            let value = matrix[row][column].abs();
            if value > best {
                best = value;
                pivot = row;
            }
        }
        if !best.is_finite() || best < 1e-12 {
            return None;
        }
        if pivot != column {
            matrix.swap(column, pivot);
            rhs.swap(column, pivot);
        }
        let divisor = matrix[column][column];
        for entry in column..6 {
            matrix[column][entry] /= divisor;
        }
        rhs[column] /= divisor;
        for row in 0..6 {
            if row == column {
                continue;
            }
            let factor = matrix[row][column];
            if factor == 0.0 {
                continue;
            }
            for entry in column..6 {
                matrix[row][entry] -= factor * matrix[column][entry];
            }
            rhs[row] -= factor * rhs[column];
        }
    }
    if rhs.iter().all(|value| value.is_finite()) {
        Some(rhs)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kinetic_model::rng::Rng;
    use kinetic_model::robots;

    fn options() -> IkOptions {
        IkOptions {
            tolerance: 1e-7,
            max_iterations: 220,
            restarts: 10,
            seed: 11,
            ..IkOptions::default()
        }
    }

    #[test]
    fn reaches_known_reachable_pose() {
        let robot = robots::arm6();
        let known = vec![0.6, 0.4, -1.0, 0.3, 0.7, -0.2];
        let target = fk(&robot, &known).expect("fk").ee_pose.to_pose();
        let solution = solve_home(&robot, target, options()).expect("solve");
        assert!(solution.success, "residual {:?}", solution);
        assert!(solution.position_error < 1e-6);
        assert!(solution.orientation_error < 1e-6);
        let achieved = fk(&robot, &solution.q).expect("fk").ee_pose.to_pose();
        assert!(achieved.difference(target).0 < 1e-6);
        assert!(robot.validate_config(&solution.q).is_ok());
    }

    #[test]
    fn solves_a_batch_of_random_targets() {
        let robot = robots::arm6();
        let mut rng = Rng::new(2024);
        let mut solved = 0;
        let mut worst: f64 = 0.0;
        let total = 60;
        for _ in 0..total {
            let lower: Vec<f64> = robot.limits().iter().map(|limits| limits.lower).collect();
            let upper: Vec<f64> = robot.limits().iter().map(|limits| limits.upper).collect();
            let mut q = vec![0.0; robot.dof()];
            rng.sample_box(&lower, &upper, &mut q);
            let target = fk(&robot, &q).expect("fk").ee_pose.to_pose();
            let solution = solve_home(&robot, target, options()).expect("solve");
            if solution.success {
                solved += 1;
                worst = worst.max(solution.residual());
            }
        }
        assert!(solved * 100 >= total * 95, "solved {}/{}", solved, total);
        assert!(worst < 1e-6, "worst residual {}", worst);
    }

    #[test]
    fn deterministic_with_same_seed() {
        let robot = robots::arm6();
        let target = Pose::from_xyz_rpy(0.4, 0.2, 1.3, 0.3, 0.4, 0.5);
        let a = solve_home(&robot, target, options()).expect("solve");
        let b = solve_home(&robot, target, options()).expect("solve");
        assert_eq!(a.q, b.q);
        assert_eq!(a.iterations, b.iterations);
        assert_eq!(a.attempts, b.attempts);
        assert_eq!(a.success, b.success);
    }

    #[test]
    fn reports_unreachable_targets_without_claiming_success() {
        let robot = robots::arm6();
        let target = Pose::from_xyz_rpy(50.0, 0.0, 50.0, 0.0, 0.0, 0.0);
        let solution = solve_home(
            &robot,
            target,
            IkOptions {
                max_iterations: 20,
                restarts: 1,
                ..options()
            },
        )
        .expect("solve returns a solution");
        assert!(!solution.success);
        assert!(solution.position_error > 1.0);
    }

    #[test]
    fn rejects_malformed_inputs() {
        let robot = robots::arm6();
        assert!(solve(&robot, Pose::IDENTITY, &[], options()).is_err());
        let nan_target = Pose::new(Vec3::new(f64::NAN, 0.0, 0.0), Quat::IDENTITY);
        assert!(solve(&robot, nan_target, &robot.home(), options()).is_err());
        let degenerate = Pose::new(Vec3::ZERO, Quat::new(0.0, 0.0, 0.0, 0.0));
        assert!(solve(&robot, degenerate, &robot.home(), options()).is_err());
    }

    #[test]
    fn sanitizes_extreme_options() {
        let robot = robots::arm6();
        let target = Pose::from_xyz_rpy(0.0, 0.3, 1.2, 0.0, 0.5, 0.0);
        let wild = IkOptions {
            tolerance: f64::NAN,
            max_iterations: 0,
            restarts: 100_000,
            seed: 3,
            damping: -1.0,
            max_step: 0.0,
        };
        let solution = solve_home(&robot, target, wild).expect("solve");
        assert!(solution.iterations <= 10_000);
        assert!(solution.q.iter().all(|value| value.is_finite()));
    }

    #[test]
    fn solve6_singular_system_returns_none() {
        let matrix = [[0.0f64; 6]; 6];
        assert_eq!(solve6(matrix, [1.0; 6]), None);
        let mut identity = [[0.0f64; 6]; 6];
        for index in 0..6 {
            identity[index][index] = 1.0;
        }
        let solution = solve6(identity, [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]).expect("solve");
        assert!((solution[0] - 1.0).abs() < 1e-12);
    }
}

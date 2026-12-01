//! Acceptance: 1,000 reachable IK targets must converge to tight residuals.

use kinetic_kinematics::{fk, solve_home, IkOptions};
use kinetic_model::rng::Rng;
use kinetic_model::robots;

#[test]
fn thousand_ik_targets_converge_below_one_micrometer_and_microradian() {
    let robot = robots::arm6();
    let mut rng = Rng::new(0x1_0000_1c);
    let limits = robot.limits().to_vec();
    let mut solved = 0usize;
    let mut worst = 0.0f64;
    let mut failures = Vec::new();
    let total = 1_000usize;
    let options = IkOptions {
        tolerance: 1e-7,
        max_iterations: 320,
        restarts: 48,
        seed: 0xabc_def,
        damping: 1e-4,
        max_step: 0.35,
    };
    for index in 0..total {
        let mut q = vec![0.0; robot.dof()];
        for (joint, limit) in limits.iter().enumerate() {
            // Keep targets strictly inside the limits so that solver boundary
            // effects do not masquerade as unreachable poses.
            let margin = (limit.upper - limit.lower) * 0.03;
            q[joint] = rng.range(limit.lower + margin, limit.upper - margin);
        }
        let target = fk(&robot, &q)
            .expect("forward kinematics")
            .ee_pose
            .to_pose();
        let solution = solve_home(&robot, target, options).expect("solver");
        if solution.success && solution.residual() < 1e-6 {
            solved += 1;
            worst = worst.max(solution.residual());
        } else {
            failures.push((
                index,
                solution.position_error,
                solution.orientation_error,
                solution.attempts,
            ));
        }
    }
    eprintln!(
        "IK acceptance: {}/{} solved, worst residual {:.3e}",
        solved, total, worst
    );
    if !failures.is_empty() {
        eprintln!("first failures: {:?}", &failures[..failures.len().min(8)]);
    }
    assert_eq!(solved, total, "IK failures: {}", failures.len());
    assert!(worst < 1e-6);
}

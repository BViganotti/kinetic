# Testing

Kinetic uses only internal oracles: analytic reference distance formulas,
numerical Jacobians, breadth-first grid search, invariants, property samples and
independent validation. There is no external planner, collision library or test
oracle.

## Commands

```sh
cargo test --workspace
cargo test --workspace --release
cargo run -p kinetic-fuzz
cargo run --release -p kinetic-bench
./scripts/e2e.sh
```

The top-level acceptance files are:

| Test | Gate |
|---|---|
| `tests/ik_acceptance.rs` | 1,000 reachable IK targets, residual < 1e-6 |
| `tests/planning_acceptance.rs` | 500 mobile-base plans, collision-free and in limits |
| `tests/malformed_acceptance.rs` | 1,000 malformed scenes and 1,000 random texts, no panics |
| `tests/determinism_acceptance.rs` | identical seeds reproduce paths and IK |
| `tests/trajectory_acceptance.rs` | 100 trajectories continuous, velocity/acceleration bounded |
| `crates/kinetic-plan/tests/completeness.rs` | ≥99% of solvable grid worlds planned |
| `e2e/studio.cjs` | Playwright Studio flow: edit, plan, replan, validate, snapshot |

## Unit and property coverage

- JSON: round-trip, unicode, surrogate pairs, duplicate keys, depth/byte/string
  limits, malformed containers, non-finite numbers.
- Math: rotation orthonormality, quaternion/matrix round-trips, slerp,
  transform inversion, angle wrapping.
- Geometry: AABB operations, shape bounds, mesh validation.
- Robot: tree validation, cycles, duplicate names, configuration indexing,
  limits, sanitization, adjacency.
- Kinematics: golden FK poses, planar base composition, analytic vs numerical
  Jacobian, IK residual and deterministic restarts.
- Collision: analytic distances, segment/AABB exactness, triangle features,
  box SAT, mesh queries, symmetry, broadphase superset, direct-vs-report pairs.
- Planning: direct paths, wall detours, RRT/RRT*/PRM determinism, edge
  validation, budget failure, grid completeness.
- Smoothing: shortcut validity, blend validity, invalid path rejection.
- Trajectory: velocity/acceleration ratios, stationary paths, sharp corners,
  time dilation, malformed input.
- Studio: scene round-trip, API payloads, HTTP parsing, SSE lag, jobs, render
  dimensions, server token checks.

## What is not proven

- Sampling planners are probabilistically complete, not guaranteed on every
  instance. Completeness is measured against BFS on 2D grid worlds.
- Collision between configurations is discrete-time edge sampling. Thin
  obstacles smaller than the validation resolution can be missed; the 0.02
  resolution is documented and configurable.
- Mesh/mesh distance uses a bounded pair budget and reports intersection when
  the budget is exhausted.
- Box/box distance is a conservative separating-axis lower bound, not the exact
  Euclidean distance. The boolean is exact for the axes tested.
- Time parameterization validates emitted samples; it is not a continuous-time
  proof of acceleration bounds between samples.
- Playwright requires a locally cached browser and package. The runner never
  downloads at test time.

## Fuzz campaign

`kinetic-fuzz` deterministically generates truncations, trailing bytes, duplicate
keys, malformed numbers/escapes, schema violations, oversized structures and
unknown robots/planners. It catches panics and counts accidental accepts. The
1,000-case acceptance gate requires zero panics and zero accepted cases. The CLI
defaults to 10,000 scene cases plus 10,000 random text cases.

## Coverage

`make coverage` runs the workspace tests with LLVM source-based coverage using
the toolchain's `llvm-profdata`/`llvm-cov`, merges profiles and writes a report.
Coverage is a development diagnostic, not a correctness gate.

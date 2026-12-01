# Algorithms

This document records what Kinetic actually computes, including the places where
a result is conservative rather than exact.

## Forward kinematics

Link transforms are composed from the root. A planar base contributes
`Trans(x, y, 0) * RotZ(yaw)`; each revolute joint applies `Rot(axis, q)` in the
joint frame; prismatic joints apply a translation. The implementation is a
depth-first traversal of a validated tree, with no recursion over user input.

## Jacobians

The geometric Jacobian stores six world-frame rows per configuration variable:

- base `x`, `y`: linear unit axes;
- base yaw: rotation about the base origin;
- revolute joints: `axis x (p_ee - p_joint)` and the axis;
- prismatic joints: the axis and zero angular component.

`numerical_jacobian` is an independent central-difference reference, including
rotation-vector differences. Unit tests compare the two to `1e-5`.

## Inverse kinematics

Kinetic uses damped least squares (DLS):

1. Position error is `target - current`.
2. Orientation error is the shortest rotation vector of
   `q_target * q_current^-1`.
3. Solve `(J J^T + lambda^2 I) y = e` with Gaussian elimination and partial
   pivoting.
4. Take `dq = J^T y`, clamp the step, and line-search candidates that respect
   joint limits and periodic wrapping.
5. If an attempt stalls, restart deterministically inside the limits.

The solver reports `success`, both residuals, iterations and attempts. It never
claims a target is reachable above tolerance. Near singular configurations the
damping grows and the solver may report failure; that is intentional.

## Collision

Primitive distance functions are analytic:

- sphere/sphere, sphere/capsule, capsule/capsule, sphere/box and capsule/box;
- segment-to-AABB distance is exact by checking endpoints, box corners and
  edge/edge feature pairs;
- box/box uses a 15-axis separating-axis test. Its boolean is exact for touching
  and overlap; its distance is the largest separating gap, a conservative lower
  bound rather than the Euclidean box distance.

Mesh collisions treat meshes as triangle surfaces. Point/triangle and
segment/triangle distances are exact for the tested feature cases, including a
parallel segment whose projection crosses a triangle. Mesh/mesh queries visit
triangle pairs with AABB pruning and a hard pair budget; exhausting the budget
reports intersection conservatively. Meshes are surfaces, not solids.

Robot checks transform link colliders through FK, skip structurally adjacent
links for self-collision, and query a deterministic cell grid for static
obstacles. Moving obstacles are checked at exact simulation times; a sampling
helper inflates the collision threshold by the distance an obstacle can travel
between samples. Trajectory validation is discrete-time, not a continuous-time
proof.

## Planning

### RRT

Uniform goal-biased sampling, nearest-neighbour search over the bounded tree,
steering with the configuration-space metric, and full edge validation. A direct
start/goal edge is attempted first. The node and iteration budgets are hard.

### RRT*

Same tree with best-parent selection among nearby nodes and rewiring when a
route is shorter. The goal is connected through a validated edge. Rewiring never
creates a cycle (ancestor checks) and every changed edge is re-checked. The
implementation stops after an extra refinement budget once a goal is found; it
is not an asymptotic-optimality proof.

### PRM

Deterministic random roadmap with nearest-neighbour connection limits, full edge
validation and Dijkstra over the resulting graph. The final path is revalidated.

### Grid reference

`GridSpace` is a 2D occupancy grid with an exact breadth-first planner. It is an
independent oracle for completeness experiments, not a production planner.

## Smoothing

Random shortcut attempts replace waypoint spans with validated direct edges.
Corner blending replaces a waypoint by a quadratic curve sampled in
configuration space. Every generated segment is checked; if smoothing cannot
produce a valid path, the original path is returned unchanged and marked
invalid only if it was already invalid.

## Time parameterization

The path is densified to a maximum configuration-space step. For each segment,
the tangent determines scalar speed and acceleration caps from the tightest
joint. A forward/backward pass produces a speed profile with zero endpoint
speeds and reduced speed at sharp turns. Samples follow the resulting
constant-acceleration timing.

Validation measures every sample against the robot limits, including
finite-difference accelerations and position jumps. If a discrete sample
violates a limit, all times are dilated uniformly, which scales velocities by
`1/f` and accelerations by `1/f^2`; the process repeats up to the configured
budget. A trajectory that still fails is reported as an error, never returned as
success.

## Determinism

All randomness comes from `SplitMix64` seeded explicitly. Planner node order,
neighbour sorting and report ordering are deterministic. Elapsed-time fields are
observational only and are excluded from determinism comparisons.

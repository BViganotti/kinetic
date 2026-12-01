# Built-in robots

Both robots are original models built from validated primitives and revolute
joints. Their geometry is intentionally simple enough to inspect and test, while
exercising six configuration variables.

## arm6

A fixed-base six-revolute arm:

| Joint | Axis | Origin (parent frame) | Limits | Role |
|---|---|---:|---:|---|
| `base_yaw` | Z | (0, 0, 0.20) | ±π | periodic base rotation |
| `shoulder` | Y | (0, 0, 0.20) | ±2.7 | shoulder pitch |
| `elbow` | Y | (0, 0, 0.50) | ±2.8 | elbow pitch |
| `wrist_roll` | Z | (0, 0, 0.42) | ±3.0 | forearm roll |
| `wrist_pitch` | Y | (0, 0, 0.09) | ±2.7 | wrist pitch |
| `wrist_yaw` | Z | (0, 0, 0.09) | ±3.1 | flange roll |

The chain starts at `z=0.2` and reaches approximately 1.7 m upright. Colliders
are capsules along each link with spherical joint fillers. The flange frame is
the end effector; the demo pose bends the arm for visibility. Joint velocity
limits are 1.5–3.0 rad/s and acceleration limits 3.2–8.0 rad/s².

Arm home is the all-zero configuration, which is vertical and singular. IK
restarts avoid relying on it near wrist singularities.

## mobile

A planar base with a three-joint mast:

- Base configuration `(x, y, yaw)`; x/y limits ±10 m at 1.2 m/s and 2.4 m/s²;
  yaw is periodic at 1.8 rad/s and 3.6 rad/s².
- `base` link: box footprint 0.6×0.48×0.18 m plus two drive spheres.
- `mast_yaw`: Z at z=0.20, ±π.
- `shoulder`: Y at z=0.40 above mast frame, ±2.4.
- `elbow`: Y at x=0.40 in the arm frame, ±2.6.
- `tip`: fixed joint at x=0.30 from the tool, sphere marker at the end effector.

The mobile use case is base navigation with a fixed or lightly articulated arm.
The default scene uses a wall-like cart and a bench to exercise moving- and
static-obstacle handling.

## Configuration order

For every robot, the configuration vector is:

1. planar base `x, y, yaw` when present;
2. movable joints in depth-first pre-order from the root.

`Robot::joint_order` and `Joint::q_index` expose this mapping. `Robot::home`
returns zeros where valid and limit midpoints otherwise. `Robot::sanitize`
wraps periodic variables and clamps the rest.

## Collision

Adjacent links are skipped in self-collision checks. Both models keep colliders
clear of each other at home and demo configurations; the arm folds into
self-collision under aggressive wrist/elbow poses, which the self-collision
tests exercise.

## Extending

`RobotBuilder` validates link/joint names, tree connectivity, origins, axes,
limits, collider dimensions and DOF caps. A new built-in model only needs a
builder function in `kinetic-model/src/robots.rs`, a descriptor in the Studio
metadata, and scene defaults. There is no external URDF/MJCF importer; the scene
format is the supported interchange format.

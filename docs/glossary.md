# Glossary

**AABB** — axis-aligned bounding box. Used for broadphase and cheap distance
pruning.

**Broadphase** — a cheap candidate filter before exact collision checks. Kinetic
uses a deterministic spatial hash grid.

**Capsule** — a cylinder of radius `r` with hemispherical caps; local Z axis and
`half_height` describe the cylindrical section.

**Configuration space** — the vector space of robot joint values, including
planar base coordinates.

**Clearance** — distance to the nearest reported obstacle/link pair. Zero means
contact or penetration. Infinite means no pair was close enough to be checked.

**DOF** — degrees of freedom. `arm6` has six revolute joints; `mobile` has
`(x, y, yaw)` plus three arm joints.

**DLS** — damped least squares, the numerical IK method used here.

**Edge validation** — sampling a straight segment in configuration space and
checking each sample for collisions.

**FK** — forward kinematics: joint values to link/end-effector poses.

**GJK** — not used. Kinetic implements analytic primitive distances and SAT box
tests instead.

**IK** — inverse kinematics: a Cartesian pose to joint values, reported with
residuals and failure status.

**Jacobian** — the 6×n map from joint velocities to end-effector linear/angular
velocity.

**Job** — an asynchronous planning or task request tracked in the Studio server.

**MotionSpace** — a trait for bounded configuration spaces with validity,
distance, interpolation and sampling.

**PRM** — probabilistic roadmap.

**RRT / RRT*** — rapidly-exploring random tree / its rewiring variant.

**PRM** — probabilistic roadmap: sample nodes, connect nearby valid nodes, query
with Dijkstra.

**SE(3)** — rigid transforms (rotation plus translation). Kinetic stores them as
a 3×3 matrix and a translation vector.

**Shortcut** — a smoothing move that replaces a waypoint span by a validated
direct edge.

**SSE** — server-sent events; the Studio diagnostics stream.

**Time parameterization** — assigning times/velocities to a geometric path while
respecting velocity and acceleration limits.

**Trajectory validation** — an independent measurement of emitted timed samples
against limits; it is not the same code that built the profile.

**Tree validation** — checking that links/joints form one rooted acyclic tree
with unique names and assigned configuration indices.

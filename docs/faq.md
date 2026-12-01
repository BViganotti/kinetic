# FAQ

### Why does the launcher print a token URL?

The token prevents unrelated local web pages or extensions from calling the
Studio API. Open the printed URL; it is also opened automatically. API clients
must send `X-Kinetic-Token` or `?token=`.

### Why did my plan fail?

The result message distinguishes invalid endpoints, exhausted RRT budgets,
collision at the goal, unreachable pose goals and trajectory validation failure.
A plan is never reported as successful when the final path or trajectory fails
validation. Add samples/iterations, move the obstacle or goal, or choose a
different seed.

### Why is box/box clearance only a lower bound?

The boolean is an exact separating-axis test. The scalar distance is the largest
separating gap, which never overestimates clearance. This is conservative for
safety margins but is not the exact Euclidean distance. Use the boolean for
collision and treat the distance as a lower bound.

### Are meshes solid?

No. Meshes are triangle surfaces. A shape fully inside a closed mesh without
touching a triangle is not considered colliding. The Studio and docs state this
explicitly; use primitives for solid obstacle volumes.

### Can I import URDF or MJCF?

No. There is no external model importer in v1. Create a `Robot` with
`RobotBuilder` or use the built-in `arm6`/`mobile` models. Scenes use Kinetic's
JSON format.

### How is planning completeness measured?

On 2D occupancy grid worlds with an exact BFS oracle. The RRT* test requires at
least 99% success on solvable worlds with a fixed seed set. This is an empirical
measurement, not a proof for higher-dimensional spaces.

### Why does IK occasionally fail on a reachable pose?

Numerical DLS can stall at joint limits, singularities or poor restarts. The
solver reports residuals and attempts rather than pretending. Increase
`restarts`, change the seed, or start closer to a solution.

### Why does playback show positions outside the joint range?

Periodic variables are unwrapped into a continuous branch for trajectory
generation to avoid artificial 2π jumps. Wrap displayed positions back into the
joint range if needed; planner samples themselves stay within limits.

### Is there a CLI?

Not as the product. The `kinetic` launcher takes `--port`, `--no-open`,
`--help` and `--version` for automation. Benchmarks and fuzzing are separate
development binaries; the Studio is the user interface.

### Why no WebGL or external UI framework?

The UI and renderer are original and embedded, so the binary is self-contained
and the scene can be rendered by the Rust rasterizer. Canvas 2D is sufficient
for an interactive single-user workbench. Limits are documented.

### Why no CI?

The project requirements explicitly prohibit CI/CD workflows. Every commit is
tested locally; the make targets and acceptance files are the reproducible gate.

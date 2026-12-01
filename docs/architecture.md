# Architecture

Kinetic is a local-first Rust workspace with a browser front end. The core is
usable headlessly; the Studio is a loopback web application that wraps the same
library calls the acceptance tests use.

## Crates

```
kinetic-json      bounded JSON value, parser and writer
kinetic-model     math, transforms, geometry, robots and collision primitives
kinetic-kinematics FK, Jacobians, damped-least-squares IK
kinetic-collision broadphase, exact primitive distance, mesh and world checks
kinetic-plan      spaces, RRT, RRT*, PRM, grid reference, smoothing, trajectories
kinetic-studio    scene format, API payloads, HTTP/SSE server, PNG renderer
kinetic           launcher (start server, open browser)
kinetic-bench     deterministic benchmark runner
kinetic-fuzz      malformed scene campaign runner
```

Dependencies point downward: `model` depends on `json`; `kinematics` and
`collision` depend on `model`; `plan` depends on all three; `studio` depends on
`plan` and its prerequisites. There are no third-party crates and no vendored
code.

## Data flow

1. A `SceneSpec` is parsed from JSON with hard limits and validated against a
   built-in robot model.
2. `Scenario` builds a `Robot` and `CollisionWorld`. Building validates names,
   tree structure, joint limits, primitive dimensions, mesh indices and planner
   ranges.
3. `CollisionSpace` combines the robot, world and a safety margin into a
   `MotionSpace`.
4. A planner returns a polyline in configuration space. Every edge is sampled
   and checked by the same collision routine.
5. Smoothing only replaces edges after validating them. If smoothing fails
   validation, the original planner path is returned.
6. `time_parameterize` densifies the path, computes a feasible speed profile,
   emits timed samples and independently validates velocities and accelerations.
   Uniform time dilation is the final safety valve.
7. The Studio serializes the result into JSON, sends it through a bounded HTTP
   response, and streams job state over SSE.

## Invariants

- A `Robot` exists only through `RobotBuilder::build`; it is a connected tree
  with unique names, assigned configuration indices and validated limits.
- Configuration indices are deterministic: planar base `(x, y, yaw)` first, then
  movable joints in depth-first pre-order.
- Collision queries treat touching as intersecting. Planning margins are applied
  in addition to contact tolerance.
- A plan is successful only when the goal edge was validated; the pipeline
  re-validates the final path before time parameterization.
- A trajectory is successful only when independent validation reports every
  velocity and acceleration within the joint limits.
- All JSON parsing, HTTP bodies, headers, mesh sizes, obstacles, tree sizes and
  planner budgets are bounded.

## Studio process

The launcher binds `127.0.0.1` on a chosen or requested port, generates a random
token, starts an accept thread and optionally opens the browser. Static assets
are compiled into the binary. API calls require the token in
`X-Kinetic-Token` or `?token=`. The server closes each HTTP connection, caps
connections and planning workers, and sends SSE with a bounded history.

Planning runs in a worker thread. The HTTP request returns a job id immediately;
the UI polls the job or reacts to the `job` event on `/api/events`. Job results
are bounded by downsampling path and trajectory payloads; the full data remains
in the worker for validation.

## Why no framework

The workspace intentionally uses only the standard library. The JSON parser,
HTTP parser, SSE broadcaster, PNG encoder, rasterizer and UI are original. This
keeps the binary self-contained and makes the bounds and failure modes explicit.
The trade-off is that the project does not implement HTTP keep-alive, TLS,
compression or a general browser framework; those are not needed for a loopback
workbench and are documented in `LIMITATIONS.md`.

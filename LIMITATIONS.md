# Limitations

Kinetic ships sound fallbacks rather than pretending unsupported things work.
This file is the authoritative list of gaps and conservative behaviors.

## Collision semantics

- Box/box boolean collision is exact for the 15 separating axes. Box/box
  *distance* is the largest separating gap, a conservative lower bound on the
  Euclidean distance, not an exact distance.
- Mesh colliders are triangle surfaces, not watertight solids. A shape inside a
  closed mesh without touching a triangle is not considered colliding.
- Mesh/mesh queries have a hard pair budget (2,000,000 triangle pairs). If the
  budget is exhausted, the query reports intersection conservatively.
- Box/mesh collision treats the box as its surface triangles. This is documented
  surface semantics, not a solid-box mesh intersection.
- Robot self-collision skips structurally adjacent links only. Links connected by
  long fixed offsets may require explicit collision geometry design.
- Collision between configurations is discrete-time. Edges are sampled at a
  fixed resolution (default 0.02 config units, capped at 4,096 samples). Thin
  geometry smaller than that step could be missed.
- Moving obstacles use constant linear velocity. There is no angular velocity,
  acceleration or continuous-time swept-volume proof. `sample_at_times` inflates
  the threshold by speed × sample gap and is explicitly a sampling helper.
- No ground plane is added to the collision world; the floor is visual only.

## Planning

- RRT, RRT* and PRM are probabilistically complete with finite budgets. They can
  fail on a solvable instance when the budget is exhausted. Completeness is
  measured against a BFS oracle on 2D grids, not proven for 6-DOF spaces.
- RRT* is not asymptotically optimal in this implementation: it stops after a
  bounded refinement budget and rewiring uses approximated costs.
- PRM rebuilds the roadmap per query; there is no persistent roadmap cache.
- The goal is connected by a validated straight edge; narrow goal approaches
  can require more samples.
- Edge validation resolution is a parameter. The Studio uses 0.02, but callers of
  the library can choose coarser values and weaken the guarantee.
- No kinodynamic constraints, dynamics, contacts or grasping physics are
  modeled.

## Time parameterization

- The speed profile is scalar along the path and uses the tightest joint. It is
  conservative, not time-optimal.
- Validation is discrete; between emitted samples the trajectory is defined by
  linear position interpolation, and acceleration is measured from stored
  velocities. Uniform time dilation guarantees the sampled checks pass, not a
  continuous-time proof.
- Periodic variables are unwrapped into one continuous branch for trajectory
  generation. Display consumers may need to wrap positions back into the joint
  range; the planner and trajectory APIs document this behavior.

## IK

- Numerical DLS can fail near singularities, at joint limits or from poor
  restarts. Failures report residuals and are surfaced to the user.
- The default solver budgets are finite. The acceptance test uses 48 restarts;
  callers can raise or lower this at the cost of time.
- There is no analytic IK branch selection for a closed-form arm.
- Orientation is represented by unit quaternions; targets beyond tolerance are
  never rounded silently.

## Studio and rendering

- The server is single-user loopback HTTP/1.1: no TLS, compression, keep-alive,
  chunked bodies or HTTP/2.
- The software rasterizer is a preview-quality flat-shaded z-buffer; it does not
  do shadows, transparency sorting, anti-aliasing or high-polygon meshes
  (20,000 triangles per mesh cap).
- The interactive viewport is Canvas 2D with client-side FK, not WebGL. It is
  intentionally a 3D software scene with depth-sorted primitives.
- Obstacles cannot be transformed numerically through the UI; precise editing is
  done by loading scene JSON. The API and library support full transforms.
- Playwright tests need a locally cached `playwright` package and Chromium. The
  repository does not download them at test time.
- No mobile-browser layout polish beyond a responsive fallback.

## Platform and packaging

- Only std is used, but the launcher auto-open path is implemented for macOS,
  Windows and Linux desktops (`open`, `cmd /c start`, `xdg-open`).
- No installer, code signing, tray app or native shell is provided.
- The binary serves assets from memory; there is no hot reload.
- CI is intentionally absent per project requirements. Tests are run locally.

## Data and persistence

- Scenes are exported/imported as JSON; there is no database, autosave or
  multi-user state.
- Job results live in memory and are evicted after 64 jobs.
- SSE clients that lag more than 256 events skip dropped events by id.

# Changelog

All notable changes to Kinetic are documented here. The project is built in
vertical slices; dates use the development calendar.

## [0.1.0] — 2026-12-01

### Added

- Cargo workspace with `kinetic-json`, `kinetic-model`, `kinetic-kinematics`,
  `kinetic-collision`, `kinetic-plan`, `kinetic-studio`, a launcher, benchmark
  runner and fuzz runner.
- Bounded JSON parser/writer with duplicate-key rejection, surrogate-pair
  decoding and byte/depth/string/collection limits.
- Vector, matrix, quaternion, pose and rigid-transform math with deterministic
  rotation helpers.
- Validated robot trees with planar bases, joint limits, deterministic
  configuration indexing and built-in `arm6` and `mobile` models.
- Forward kinematics, analytic and numeric Jacobians, and damped-least-squares
  IK with deterministic restarts and residual reporting.
- Exact primitive distance queries, segment/AABB features, box SAT, triangle
  surface queries and bounded mesh/mesh checks.
- Deterministic spatial-grid broadphase, robot self-collision, world checks,
  moving obstacles and sampled-time clearance.
- RRT, RRT*, PRM, a 2D BFS reference planner, completeness experiments,
  validated shortcut and corner-blend smoothing.
- Speed-profile time parameterization with independent velocity/acceleration
  validation, uniform time dilation and stationary-path support.
- Plan → smooth → validate → trajectory pipeline and reach/pick-place/follow
  task scripts.
- Validated Studio scene format with arm/mobile demos, primitives and meshes,
  static/moving obstacles, joint and pose goals, and planner settings.
- Loopback HTTP/1.1 server with token authentication, bounded connections and
  bodies, asynchronous jobs, bounded SSE history, export and health endpoints.
- API payloads for metadata, scene, FK, IK, collision, planning, tasks and
  software rendering.
- Embedded original Studio UI: orbit viewport, client FK, joint sliders, goal
  editing, obstacle add/remove, clearance HUD, planning jobs, SSE log,
  diagnostics, trajectory playback, joint plot, PNG snapshot and scene
  import/export.
- Dependency-free RGB PNG encoder and software z-buffer rasterizer.
- Deterministic SplitMix64 seeds, 1,000-target IK acceptance, 500-query
  planning acceptance, 1,000 malformed-scene fuzz gate, determinism and
  trajectory-continuity gates.
- Playwright end-to-end arm and mobile Studio flows.
- Benchmark suite with recorded results, LLVM coverage script and policy checks.
- Architecture, algorithms, scene format, API, Studio, security, performance,
  testing, robot and commit-log documentation.
- MIT license, examples, scene corpus, contribution and security policies.

### Changed

- Box/box distance is reported as a conservative separating-axis lower bound;
  booleans remain exact for the tested axes.
- Mesh collisions use surface semantics and a bounded pair budget.
- Trajectory validation is discrete-time; time dilation is used rather than
  claiming unvalidated bounds.

### Fixed

- Zero-length plans now produce a validated stationary trajectory instead of a
  time-parameterization error.
- Render API accepts configuration arrays for path overlays and CSP allows
  `blob:` preview images.
- Mobile scene framing and default obstacle placement avoid obscuring the base.
- Stationary and sharp-corner trajectories satisfy limits after dilation.

## [Unreleased]

Future work is tracked in `LIMITATIONS.md`; there are no unreleased behavior
changes in this report.

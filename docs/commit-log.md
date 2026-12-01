# Development slices

Kinetic was built as vertical slices rather than horizontal scaffolding. Every
commit builds and passes the workspace tests. This is a map of the slice groups.

## Foundation

1. Cargo workspace, six library crates, launcher, bench and fuzz members.
2. README, MIT license, changelog, Makefile, ignore rules.
3. Bounded JSON value/writer, then parser with surrogate pairs and duplicate-key
   rejection.
4. Math: `Vec2`/`Vec3`, `Mat3`, quaternions, transforms, poses and angle wrapping.
5. Geometry: AABBs, meshes, spheres, capsules, boxes, colliders.
6. Robot builder with tree validation, joint limits, configuration indexing and
   deterministic ordering.
7. Built-in arm and mobile models plus demo configurations.
8. Deterministic SplitMix64 generator.

## Kinematics

1. Forward kinematics for fixed and planar-base trees.
2. Analytic and numerical Jacobians with cross-checks.
3. Damped-least-squares IK with deterministic restarts, residual reporting and
   limit compliance.

## Collision

1. Exact primitive distances, including segment/AABB features and box SAT.
2. Bounded mesh and triangle queries.
3. Deterministic spatial-grid broadphase.
4. Robot/self/world checks, moving obstacles, sampled-time helper and reports.
5. Symmetry, broadphase superset and direct-check invariants.

## Planning

1. Collision-backed configuration space, edge sampling and path validation.
2. RRT with goal bias and direct-edge fast path.
3. RRT* with best-parent selection, rewiring and cycle prevention.
4. PRM with deterministic sampling and Dijkstra.
5. 2D occupancy grid and BFS reference planner.
6. 99%+ completeness experiment against the BFS oracle.
7. Shortcut and corner-blend smoothing with validation.
8. Speed-profile time parameterization and independent trajectory validation.
9. Plan → smooth → validate → trajectory pipeline.
10. Reach, pick/place and follow-path task scripts.

## Studio

1. Scene format, validation, demo scenes and round-trip.
2. JSON payload helpers and bounded HTTP parser/writer.
3. Job store and bounded SSE broadcaster.
4. API payloads for metadata, FK, IK, collision and plans.
5. Loopback server with token auth, job workers, SSE, export and checks.
6. Embedded HTML/CSS/JS with client FK, orbit viewport, joint controls, obstacle
   editing, goal editing, IK, planning, playback, diagnostics and event log.
7. PNG encoder and software rasterizer; snapshot preview.
8. Import/export, task jobs, mobile framing and render path overlays.
9. Playwright end-to-end arm and mobile flows.

## Hardening and delivery

1. 1,000 IK targets, 500 planning queries, 1,000 malformed scenes, determinism,
   trajectory continuity, task, collision-property, JSON and render gates.
2. Fuzz campaign runner and corpus.
3. Benchmark suite with recorded results.
4. Architecture, algorithm, format, API, Studio, security, performance and
   testing documentation.
5. LLVM coverage script, policy checks, final report.

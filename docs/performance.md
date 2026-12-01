# Performance

Kinetic prioritizes bounded, deterministic work over raw speed. The benchmark
runner uses `std::time::Instant` and `black_box`; results are wall-clock
measurements, not projections. See `bench/RESULTS.md` for the recorded run.

## Recorded run

Apple silicon macOS, Rust 1.99.1, release profile:

| Workload | Median-ish cost from suite |
|---|---:|
| Arm FK | 0.50 µs/op |
| Arm Jacobian | 0.47 µs/op |
| IK | 19.4 ms per 200-target batch |
| Empty-world collision check | 1.06 µs/op |
| Three-obstacle collision check | 1.74 µs/op |
| Scene JSON round-trip | 4.68 µs/op |
| Time parameterization | 0.27 µs for a 2-point path |
| PNG render 320×240 | 2.08 ms |
| RRT* 2D world plan | 0.735 ms/plan, 30/30 success |

These numbers are intentionally modest and hardware-dependent. The suite is
small enough to run on every development pass.

## Complexity

- FK: `O(links + joints)`, no recursion over input.
- Jacobian: `O(dof * links)`.
- IK: at most `attempts * iterations` FK/Jacobian evaluations; every attempt is
  bounded. A 6×6 solve is constant work.
- Primitive collision: constant per pair. Self-collision is `O(links² *
  colliders²)` with AABB pruning; the robot link limit is 128.
- Broadphase: cell insertion is bounded per object; oversized objects fall back
  to a linear candidate list. Query results are sorted and deduplicated.
- Mesh queries: bounded triangle pair budget; exhaustion is conservative.
- RRT/RRT*: `O(nodes²)` nearest-neighbour scan with a node cap (default 4,000);
  RRT* rewiring scans a radius and caps checked neighbours.
- PRM: `O(samples²)` roadmap construction with neighbour caps; Dijkstra uses a
  binary heap.
- Smoothing: each shortcut or blend tries a bounded number of edges; each edge is
  sampled at a fixed resolution with a cap.
- Trajectory: densification, profile passes and sample emission are linear in
  path knots and emitted samples, with hard caps.

## Memory

- JSON body 1 MiB; scene JSON input 4 MiB.
- Robot, obstacle, mesh, path and sample counts have explicit constants.
- HTTP connections: 32; planning workers: 4; jobs retained: 64.
- Broadphase populated cells: 262,144; oversized fallback prevents unbounded
  cell multiplication.
- Render framebuffer at 1024×1024: 3 MiB RGB + 4 MiB depth, plus PNG output.

## Why not SIMD / parallel planners

The std-only constraint and the focus on reproducibility favor simple loops and
deterministic ordering. The benchmark demonstrates that the common operations
are fast enough for an interactive single-user Studio. Parallel or SIMD
implementations would complicate deterministic result ordering and are outside
the v1 scope.

## Interpreting planner timing

Planner timing includes full edge validation and collision checks. A direct-edge
result is not a fabricated shortcut: it is a validated straight segment. The
completeness test separately exercises tree growth around grid obstacles, and
`bench/RESULTS.md` reports the success count so failures are visible.

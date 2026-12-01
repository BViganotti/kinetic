# Kinetic

Kinetic is a local browser workbench for robot arm and mobile-base motion
planning. It models a 6-DOF articulated arm and a planar mobile base, solves
forward and inverse kinematics, checks collisions against primitives and meshes,
plans with RRT, RRT* and PRM, smooths paths, time-parameterizes trajectories and
renders the scene in an embedded Studio.

Everything is Rust standard library only: no external crates, no CDNs, no runtime
downloads, no external planner or collision oracle. The Studio server binds to
`127.0.0.1`, embeds its original HTML/CSS/JS and opens the browser.

## Quick start

```sh
cargo run --release
```

The launcher chooses a free loopback port, prints `KINETIC_URL=...` and opens the
browser. The URL contains a random per-session token; API calls require it.

For automation, tests and screenshots:

```sh
cargo run --release -- --no-open --port 17890
```

## What is in the box

- **Models**: validated kinematic trees, joint limits, planar bases, capsules,
  spheres, boxes and triangle meshes.
- **Kinematics**: FK, geometric Jacobian with numerical cross-check, DLS IK with
  deterministic restarts and residual reporting.
- **Collision**: exact primitive distances, SAT box intersection, triangle
  surface queries, deterministic spatial-grid broadphase, self-collision,
  static and moving obstacles.
- **Planning**: RRT, RRT*, PRM, exact 2D BFS reference, shortcut and corner-blend
  smoothing, speed-profile time parameterization with independent validation.
- **Tasks**: reach pose, pick/place and follow-path scripts.
- **Studio**: orbit 3D viewport, joint and goal editing, obstacle add/remove,
  collision clearance, planning jobs, SSE diagnostics, trajectory playback,
  joint plots, software-rendered PNG snapshots, scene import/export.
- **Diagnostics**: deterministic seeds, node/edge/iteration statistics,
  velocity/acceleration ratios, path validity and explicit failure reasons.

## Workspace

| Crate | Responsibility |
|---|---|
| `kinetic-json` | Bounded JSON parser/writer with hard limits |
| `kinetic-model` | Math, transforms, geometry, links, joints, robots |
| `kinetic-kinematics` | FK, Jacobians, damped-least-squares IK |
| `kinetic-collision` | Broadphase, primitive/mesh narrowphase, world checks |
| `kinetic-plan` | RRT, RRT*, PRM, grid reference, smoothing, trajectories, tasks |
| `kinetic-studio` | Scene format, HTTP/SSE server, API, PNG renderer |
| `kinetic` | Launcher and browser auto-open |
| `kinetic-bench` | Deterministic benchmark suite |
| `kinetic-fuzz` | Malformed scene campaign |

## Testing and acceptance

```sh
make test              # cargo test --workspace
make acceptance        # release acceptance tests
cargo test --release   # all workspace tests in release
make fuzz              # 10,000 malformed scenes + random text
make bench             # deterministic benchmarks
make e2e               # Playwright Studio flow (local cached browser)
make coverage          # LLVM source coverage
make policy            # std-only / no CI / no unsafe checks
```

Acceptance gates include:

- 1,000 IK targets with residual below `1e-6`;
- 500 collision-free, within-limit mobile-base plans;
- 1,000 malformed scenes and 1,000 random texts rejected without panics;
- deterministic seeds reproduce planner paths and IK solutions;
- 100 trajectories continuous, velocity/acceleration bounded;
- ≥99% completeness against BFS on solvable 2D grid worlds;
- Playwright Studio flow covering edit → plan → validate → replan → snapshot →
  mobile scene.

Recorded numbers are in [`bench/RESULTS.md`](bench/RESULTS.md), measured
coverage is in [`docs/coverage.md`](docs/coverage.md), and final status is in
[`FINAL_REPORT.md`](FINAL_REPORT.md).

## Documentation

- [`docs/architecture.md`](docs/architecture.md) — crates, data flow, invariants
- [`docs/algorithms.md`](docs/algorithms.md) — formulas, planners, timing
- [`docs/formats.md`](docs/formats.md) — scene JSON
- [`docs/api.md`](docs/api.md) — HTTP/SSE/job/task APIs
- [`docs/studio.md`](docs/studio.md) — UI guide
- [`docs/testing.md`](docs/testing.md) — gates, fuzzing, coverage
- [`docs/security.md`](docs/security.md) — token model and hard limits
- [`docs/performance.md`](docs/performance.md) — benchmarks and complexity
- [`LIMITATIONS.md`](LIMITATIONS.md) — conservative behavior and gaps

## Design constraints

Kinetic is not a database, CRDT, crash-analysis tool, observability product or
CLI-only application. It has no CI workflows and no external dependencies. The
launcher is the product; CLI flags exist for tests, automation and the Studio
port. Plans, collision results and benchmarks are measured, never fabricated.
Exceptions and approximations are documented in `LIMITATIONS.md`.

## License

MIT. See [`LICENSE`](LICENSE).

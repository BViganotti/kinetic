# Kinetic

Kinetic is a local browser workbench for robot motion planning. It models a
6-DOF articulated arm and a planar mobile base, solves forward and inverse
kinematics, checks collisions against primitives and meshes, plans with RRT*,
PRM and a grid reference planner, smooths paths, time-parameterizes trajectories
and renders the whole scene in an embedded Studio.

Everything is written in Rust using only the standard library. There are no
external crates, no CDN assets, no runtime downloads and no external planning or
collision oracle. The Studio server binds to loopback only, embeds its own
HTML/CSS/JS and opens the browser automatically.

## Quick start

```sh
cargo run --release
```

The launcher selects a random loopback port, prints the authenticated URL and
opens it in your browser. Use the Studio to move joints, edit obstacles, solve
IK, check collisions, plan, scrub the trajectory and inspect diagnostics.

For automation and screenshots:

```sh
cargo run --release -- --no-open --port 17890
```

## Workspace

| Crate | Responsibility |
|---|---|
| `kinetic-json` | Bounded JSON parser/writer with hard depth/length limits |
| `kinetic-model` | Math, transforms, primitives, links, joints, robot models |
| `kinetic-kinematics` | FK, geometric/numeric Jacobians, damped-least-squares IK |
| `kinetic-collision` | Exact primitive narrowphase, mesh queries, spatial-grid broadphase |
| `kinetic-plan` | RRT, RRT*, PRM, grid reference, smoothing, time parameterization |
| `kinetic-studio` | Loopback HTTP/SSE server, scene format, software rasterizer |

The root `kinetic` binary is the launcher. There is no CLI-only product; the
launcher flags exist for tests and automation.

## Testing

```sh
cargo test                 # unit, property, golden and acceptance tests
cargo test --release
cargo run -p kinetic-fuzz  # malformed-input campaign
cargo run -p kinetic-bench # deterministic benchmarks
make acceptance            # named acceptance suite
```

Acceptance gates include 1,000 IK targets with residual below `1e-6`, 500
collision-free plans within joint limits, 99% completeness on solvable grid
worlds, deterministic seeds and 1,000 malformed scenes that fail cleanly.

## Documentation

See `docs/` for architecture, algorithms, file formats and API details. Known
limits are recorded in `LIMITATIONS.md`; measured results and gaps are in
`FINAL_REPORT.md`.

## License

MIT. See `LICENSE`.

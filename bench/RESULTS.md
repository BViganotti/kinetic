# Benchmark results

Command:

```sh
cargo run --release -p kinetic-bench -- --markdown
```

Host: macOS, arm64 (Apple silicon); Rust 1.99.1; single process, release
profile. These are wall-clock measurements from the development run, not
synthetic estimates. Re-run on your machine; numbers vary with hardware and
thermal state.

| Workload | Iterations | Total ms | µs/op | ops/s | Note |
|---|---:|---:|---:|---:|---|
| forward_kinematics_arm6 | 100000 | 44.185 | 0.442 | 2263199 |  |
| jacobian_arm6 | 50000 | 51.387 | 1.028 | 973005 |  |
| ik_200_reachable_targets | 5 | 101.658 | 20331.683 | 49 | 5 batches of 200 solves |
| collision_empty_world_arm6 | 10000 | 10.302 | 1.030 | 970638 |  |
| collision_obstacle_world_arm6 | 5000 | 8.644 | 1.729 | 578464 |  |
| json_scene_round_trip | 10000 | 50.441 | 5.044 | 198250 |  |
| time_parameterization_arm6 | 200 | 0.053 | 0.265 | 3770668 | 2-point input |
| render_png_320x240 | 10 | 30.514 | 3051.400 | 328 | stored-deflate PNG |
| rrt_star_2d_worlds (30/30) | 30 | 35.763 | 1192.112 | 839 | 30 successful 2D plans |

Notes:

- IK measurements are batch timings; each batch runs 200 reachable targets from
  a fixed seed. The solver succeeded in the pre-bench warm-up and the suite only
  records residual-free results as successes.
- Collision timings include robots with self-collision checks and static
  obstacle broadphase.
- Render timing includes rasterization and PNG encoding at 320x240.
- The planning workload measures full RRT* construction plus validation on 2D
  grid worlds, not just a direct-edge shortcut.

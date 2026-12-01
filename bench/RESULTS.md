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
| forward_kinematics_arm6 | 100000 | 50.250 | 0.503 | 1990035 |  |
| jacobian_arm6 | 50000 | 23.362 | 0.467 | 2140205 |  |
| ik_200_reachable_targets | 5 | 97.120 | 19423.950 | 51 | 5 batches of 200 solves |
| collision_empty_world_arm6 | 10000 | 10.553 | 1.055 | 947557 |  |
| collision_obstacle_world_arm6 | 5000 | 8.691 | 1.738 | 575341 |  |
| json_scene_round_trip | 10000 | 46.752 | 4.675 | 213897 |  |
| time_parameterization_arm6 | 200 | 0.054 | 0.269 | 3715193 | 2-point input |
| render_png_320x240 | 10 | 20.805 | 2080.517 | 481 | stored-deflate PNG |
| rrt_star_2d_worlds (30/30) | 30 | 22.057 | 735.249 | 1360 | 30 successful 2D plans |

Notes:

- IK measurements are batch timings; each batch runs 200 reachable targets from
  a fixed seed. The solver succeeded in the pre-bench warm-up and the suite only
  records residual-free results as successes.
- Collision timings include robots with self-collision checks and static
  obstacle broadphase.
- Render timing includes rasterization and PNG encoding at 320x240.
- The planning workload measures full RRT* construction plus validation on 2D
  grid worlds, not just a direct-edge shortcut.

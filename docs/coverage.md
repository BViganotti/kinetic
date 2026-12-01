# Coverage

Command:

```sh
./scripts/coverage.sh
```

Measured with stable Rust 1.99.1 and LLVM source-based coverage on macOS arm64.
The profile is merged from the workspace tests and reported through the
comprehensive Studio unit-test binary, which links every core crate and Studio
module. Coverage is a development diagnostic, not a correctness proof.

## Summary

| Metric | Covered | Total | Coverage |
|---|---:|---:|---:|
| Regions | 12901 | 16802 | 76.78% |
| Functions | 645 | 917 | 70.34% |
| Lines | 7662 | 10136 | 75.59% |

The denominator reflects linked, instrumented code; dead-code elimination and
the representative-object choice mean this is not a whole-repository line count.
The numbers are the unmodified LLVM report from the final recorded run.

## Per-file report

| File | Lines | Missed | Line coverage |
|---|---:|---:|---:|
| `kinetic-collision/src/broadphase.rs` | 128 | 25 | 80.47% |
| `kinetic-collision/src/distance.rs` | 714 | 169 | 76.33% |
| `kinetic-collision/src/world.rs` | 384 | 131 | 65.89% |
| `kinetic-json/src/parse.rs` | 322 | 81 | 74.84% |
| `kinetic-json/src/value.rs` | 114 | 55 | 51.75% |
| `kinetic-json/src/write.rs` | 80 | 20 | 75.00% |
| `kinetic-kinematics/src/error.rs` | 8 | 3 | 62.50% |
| `kinetic-kinematics/src/fk.rs` | 94 | 10 | 89.36% |
| `kinetic-kinematics/src/ik.rs` | 241 | 21 | 91.29% |
| `kinetic-kinematics/src/jacobian.rs` | 111 | 85 | 23.42% |
| `kinetic-model/src/error.rs` | 8 | 3 | 62.50% |
| `kinetic-model/src/geometry.rs` | 355 | 132 | 62.82% |
| `kinetic-model/src/math.rs` | 572 | 211 | 63.11% |
| `kinetic-model/src/rng.rs` | 50 | 10 | 80.00% |
| `kinetic-model/src/robot.rs` | 561 | 214 | 61.85% |
| `kinetic-model/src/robots.rs` | 170 | 2 | 98.82% |
| `kinetic-plan/src/error.rs` | 8 | 8 | 0.00% |
| `kinetic-plan/src/grid.rs` | 216 | 59 | 72.69% |
| `kinetic-plan/src/pipeline.rs` | 130 | 79 | 39.23% |
| `kinetic-plan/src/planner.rs` | 85 | 15 | 82.35% |
| `kinetic-plan/src/prm.rs` | 174 | 31 | 82.18% |
| `kinetic-plan/src/rrt.rs` | 148 | 20 | 86.49% |
| `kinetic-plan/src/rrt_star.rs` | 184 | 17 | 90.76% |
| `kinetic-plan/src/smooth.rs` | 195 | 97 | 50.26% |
| `kinetic-plan/src/space.rs` | 203 | 107 | 47.29% |
| `kinetic-plan/src/task.rs` | 264 | 116 | 56.06% |
| `kinetic-plan/src/trajectory.rs` | 543 | 109 | 79.93% |
| `kinetic-studio/src/api.rs` | 721 | 116 | 83.91% |
| `kinetic-studio/src/assets.rs` | 7 | 0 | 100.00% |
| `kinetic-studio/src/http.rs` | 356 | 47 | 86.80% |
| `kinetic-studio/src/jobs.rs` | 152 | 11 | 92.76% |
| `kinetic-studio/src/json_util.rs` | 73 | 18 | 75.34% |
| `kinetic-studio/src/png.rs` | 148 | 4 | 97.30% |
| `kinetic-studio/src/render.rs` | 686 | 32 | 95.34% |
| `kinetic-studio/src/scene.rs` | 834 | 160 | 80.82% |
| `kinetic-studio/src/server.rs` | 954 | 245 | 74.32% |
| `kinetic-studio/src/sse.rs` | 143 | 11 | 92.31% |

## Uncovered areas

The report highlights paths that unit tests do not concentrate on: some rare
mesh feature pairs, error formatting, server handler branches, and UI-independent
planner branches. Acceptance tests execute additional code but are reported
separately by the representative-object limitation above. Coverage is not used
as a gate; the explicit acceptance gates are in `docs/testing.md`.

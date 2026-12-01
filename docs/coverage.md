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
| Regions | 11505 | 15859 | 72.55% |
| Functions | 598 | 880 | 67.95% |
| Lines | 6717 | 9430 | 71.23% |

The denominator reflects linked, instrumented code; dead-code elimination and
the representative-object choice mean this is not a whole-repository line count.
The numbers are the unmodified LLVM report from the recorded run.

## Per-file report

| File | Lines | Missed | Line coverage |
|---|---:|---:|---:|
| `kinetic-collision/src/broadphase.rs` | 120 | 25 | 79.17% |
| `kinetic-collision/src/distance.rs` | 717 | 492 | 31.38% |
| `kinetic-collision/src/world.rs` | 387 | 127 | 67.18% |
| `kinetic-json/src/parse.rs` | 323 | 99 | 69.35% |
| `kinetic-json/src/value.rs` | 114 | 55 | 51.75% |
| `kinetic-json/src/write.rs` | 80 | 20 | 75.00% |
| `kinetic-kinematics/src/error.rs` | 8 | 3 | 62.50% |
| `kinetic-kinematics/src/fk.rs` | 94 | 10 | 89.36% |
| `kinetic-kinematics/src/ik.rs` | 245 | 21 | 91.43% |
| `kinetic-kinematics/src/jacobian.rs` | 113 | 85 | 24.78% |
| `kinetic-model/src/error.rs` | 8 | 3 | 62.50% |
| `kinetic-model/src/geometry.rs` | 352 | 135 | 61.65% |
| `kinetic-model/src/math.rs` | 558 | 211 | 62.19% |
| `kinetic-model/src/rng.rs` | 48 | 9 | 81.25% |
| `kinetic-model/src/robot.rs` | 569 | 218 | 61.69% |
| `kinetic-model/src/robots.rs` | 170 | 2 | 98.82% |
| `kinetic-plan/src/error.rs` | 8 | 8 | 0.00% |
| `kinetic-plan/src/grid.rs` | 208 | 56 | 73.08% |
| `kinetic-plan/src/pipeline.rs` | 132 | 88 | 33.33% |
| `kinetic-plan/src/planner.rs` | 88 | 15 | 82.95% |
| `kinetic-plan/src/prm.rs` | 175 | 31 | 82.29% |
| `kinetic-plan/src/rrt.rs` | 151 | 31 | 79.47% |
| `kinetic-plan/src/rrt_star.rs` | 179 | 24 | 86.59% |
| `kinetic-plan/src/smooth.rs` | 204 | 147 | 27.94% |
| `kinetic-plan/src/space.rs` | 198 | 143 | 27.78% |
| `kinetic-plan/src/task.rs` | 10 | 10 | 0.00% |
| `kinetic-plan/src/trajectory.rs` | 541 | 111 | 79.48% |
| `kinetic-studio/src/api.rs` | 568 | 66 | 88.38% |
| `kinetic-studio/src/assets.rs` | 7 | 0 | 100.00% |
| `kinetic-studio/src/http.rs` | 347 | 47 | 86.46% |
| `kinetic-studio/src/jobs.rs` | 152 | 11 | 92.76% |
| `kinetic-studio/src/json_util.rs` | 76 | 21 | 72.37% |
| `kinetic-studio/src/png.rs` | 148 | 4 | 97.30% |
| `kinetic-studio/src/render.rs` | 610 | 26 | 95.74% |
| `kinetic-studio/src/scene.rs` | 814 | 150 | 81.57% |
| `kinetic-studio/src/server.rs` | 765 | 198 | 74.12% |
| `kinetic-studio/src/sse.rs` | 143 | 11 | 92.31% |

## Uncovered areas

The report highlights paths that unit tests do not concentrate on: some rare
mesh feature pairs, error formatting, server handler branches, and UI-independent
planner branches. Acceptance tests execute additional code but are reported
separately by the representative-object limitation above. Coverage is not used
as a gate; the explicit acceptance gates are in `docs/testing.md`.

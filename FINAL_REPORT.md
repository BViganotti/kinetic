# Final report — Kinetic 0.1.0

Status: **complete for the v1 Definition of Done.** Kinetic is a local browser
robot motion-planning workbench built with Rust standard library only. The core
is headless and the embedded Studio exercises the same code paths.

## Repository

- Public repository: <https://github.com/BViganotti/kinetic>
- Branch: `master`
- Final commit count: **104** (this report is the final commit)
- License: MIT
- No CI workflows, no external crates, no vendored code, no runtime downloads.

## Line counts

Measured with `wc -l` on the final tree.

| Category | Lines |
|---|---:|
| Production Rust (`crates/*/src` minus inline tests, launcher) | 12,967 |
| Embedded UI (`index.html`, `studio.css`, `studio.js`) | 2,019 |
| External harness (root acceptance tests, examples, bench, fuzz) | 1,465 |
| **Product + harness total** | **16,451** |
| Inline Rust unit tests | 4,024 |
| Rust total | 18,456 |
| Documentation (Markdown) | 2,118 |

The 16,451-line product-plus-harness total is inside the 15–17k plan target.
Inline unit tests are reported separately rather than hidden in the product
count. There are no filler modules; every crate and module is exercised by the
Studio, examples, acceptance tests or benchmark/fuzz runners.

## Tests

`cargo test --workspace` and `cargo test --workspace --release` both pass:

- **272 tests** across 30 test binaries (unit, property, golden, integration and
  acceptance tests).
- Final release/Debug runs: 0 failures, 0 ignored.
- Playwright Studio flow passes separately (arm, mobile, task, snapshot).

### Acceptance results

| Gate | Result |
|---|---|
| 1,000 reachable IK targets | 1,000/1,000, worst residual 9.815e-8 |
| 500 planning queries | 500/500 collision-free, 500 nontrivial trees, within limits |
| 1,000 malformed scenes | 1,000/1,000 rejected, 0 panics, 0 accepted |
| 1,000 random texts | 1,000/1,000 rejected, 0 panics |
| RRT* completeness on solvable grids | 99/99 = 100% (gate ≥99%) |
| Plain RRT completeness | 40/40 = 100% |
| Deterministic seed plans | identical paths/stats across repeats |
| 100 time-parameterized paths | 100/100 continuous, velocity ratio ≤1.02, acceleration ratio ≤1.05 |
| Task scripts | 20 reach, follow-path and failure gates pass |
| Collision property | 1,000 random shape pairs symmetric and finite |
| JSON properties | 500 round-trips and 1,000 malformed texts pass |
| Render acceptance | 20 deterministic PNGs, dimensions and limits checked |
| HTTP malformed inputs | 1,000 random requests do not panic |
| Playwright Studio | passed: edit → plan → validate → replay → snapshot → replan → task → mobile |

Fuzz CLI final run:

```
scene malformation: cases=10000 rejected=10000 accepted=0 panics=0
random text: cases=10000 rejected=10000 accepted=0 panics=0
fuzz campaign clean
```

## Coverage

LLVM source-based coverage (stable Rust 1.99.1) via `./scripts/coverage.sh`:

| Metric | Covered | Total | Coverage |
|---|---:|---:|---:|
| Regions | 12,901 | 16,802 | 76.78% |
| Functions | 645 | 917 | 70.34% |
| Lines | 7,662 | 10,136 | 75.59% |

The report is generated from the merged workspace test profile through the
comprehensive Studio test binary. It is instrumented linked code, not a
whole-repository literal line count; methodology and per-file data are in
`docs/coverage.md`.

## Benchmarks

Recorded release run (`cargo run --release -p kinetic-bench -- --markdown`);
hardware is Apple silicon macOS. Full table in `bench/RESULTS.md`.

| Workload | Measurement |
|---|---:|
| Arm forward kinematics | 0.442 µs/op |
| Arm Jacobian | 1.028 µs/op |
| IK (200-target batch) | 20.33 ms |
| Collision, empty world | 1.030 µs/check |
| Collision, three obstacles | 1.729 µs/check |
| Scene JSON round-trip | 5.044 µs/op |
| Time parameterization (2-point path) | 0.265 µs |
| Software PNG 320×240 | 3.05 ms |
| RRT* 2D planning | 1.19 ms/plan, 30/30 success |

These are measured wall-clock values, not synthetic estimates. Re-running on a
different host will produce different numbers.

## Definition of Done

1. **`cargo build --release` succeeds with zero warnings** — verified for the
   workspace, launcher, benches, fuzz and examples.
2. **`cargo test` and `cargo test --release` pass** — 272/272 both profiles.
3. **Project acceptance tests pass** — IK, planning, malformed scenes,
   determinism, trajectory, task, collision, JSON and render gates pass.
4. **1,000 malformed inputs fail cleanly** — 0 panics, 0 accepted; an additional
   10,000-case CLI campaign is clean.
5. **Browser Studio demo via Playwright** — arm and mobile scenes, planning,
   validation, playback, snapshot, obstacle edit/replan, pose IK and reach task.
6. **Required documents** — README, docs/, CHANGELOG, MIT LICENSE,
   LIMITATIONS.md and this report exist.
7. **Report contents** — LOC, commits, tests, coverage, benchmarks and gaps are
   recorded here.
8. **Committed and pushed** — `master` is pushed to the public repository; no
   PUSH.md fallback is needed.
9. **No external crate, no CI, no CLI-only product** — `scripts/check_policy.sh`
   passes; the Studio is the product, while launcher flags are for automation.

## What was built

- Bounded JSON parser/writer; no third-party serialization.
- Validated robot trees and two built-in robots: 6R arm and planar mobile base.
- FK, analytic/numeric Jacobians, DLS IK with deterministic restarts.
- Exact primitive collision distances, SAT box boolean, mesh surface queries,
  deterministic broadphase, self/world/moving-obstacle checks.
- RRT, RRT*, PRM, exact BFS reference, smoothing and time parameterization.
- Reach, pick/place and follow-path task scripts.
- Loopback HTTP/1.1 + SSE server with token auth, jobs, bounds and security
  headers.
- Embedded original Studio: viewport, joint/goal/obstacle editing, jobs,
  diagnostics, playback, plots, import/export and software PNG snapshots.
- PNG encoder and z-buffer rasterizer.
- Fuzz, benchmark, coverage and policy tooling.

## Gaps and conservative behavior

The authoritative list is `LIMITATIONS.md`. Key points:

- RRT/RRT*/PRM are probabilistically complete within finite budgets; completeness
  is measured empirically on 2D grids, not proven in 6-DOF.
- Collision is discrete-time edge sampling; thin geometry below the validation
  resolution can be missed.
- Box/box *distance* is a conservative separating-axis lower bound; booleans are
  exact for tested axes.
- Meshes are triangle surfaces, not solids; mesh/mesh has a hard pair budget and
  reports intersection conservatively if exhausted.
- Moving obstacles use constant linear velocity; sampled-time inflation is not a
  continuous-time proof.
- Time parameterization validates discrete samples; uniform time dilation is the
  fallback. It is not time-optimal.
- No URDF/MJCF importer, dynamics, contacts, grasping physics or hardware
  drivers.
- The Studio is single-user loopback HTTP without TLS; the rasterizer is
  preview-quality; Playwright requires a locally cached browser package.
- Coverage is representative-object LLVM coverage, not a whole-repo literal
  line count.

No planning, collision, benchmark or coverage result in this report is
fabricated; failures are reported as failures and conservative values are
documented.

## Final verification commands

```sh
cargo build --workspace --release
cargo test --workspace
cargo test --workspace --release
make acceptance
cargo run --release -p kinetic-fuzz -- --cases 10000
cargo run --release -p kinetic-bench
./scripts/e2e.sh
./scripts/coverage.sh
./scripts/check_policy.sh
```

# Kinetic — Implementation Plan

Status: ready for one-shot implementation.

## Mission

Kinetic is a local browser robot motion-planning workbench: model a 6-DOF arm and
a mobile base, solve forward/inverse kinematics, detect collisions, plan
collision-free paths, time-parameterize trajectories and visualize the result.

No database, no CRDT, no crash analysis, no observability, no CLI product.

## Product shape

- `kinetic-model`: links, joints, geometry, robot models.
- `kinetic-kinematics`: FK, IK, Jacobians, limits.
- `kinetic-collision`: broadphase/narrowphase, distance queries.
- `kinetic-plan`: RRT*, PRM, smoothing, time-parameterization.
- `kinetic-studio`: local loopback HTTP/SSE Studio with embedded assets.
- `examples/`: arm and mobile-base scenes.
- `tests/`, `fuzz/`, `bench/`.

The user-facing product is the Studio and the library. A CLI may exist only for
tests, benchmarks and batch planning.

## Scope

### In v1
- 6-DOF articulated arm and 2D mobile base models.
- Forward kinematics, analytic/numeric IK, Jacobian, joint limits.
- Collision meshes, spheres/boxes/capsules, broadphase grid, narrowphase.
- RRT*, PRM, shortcut smoothing, time-parameterization.
- Static and moving obstacles.
- Task scripts: reach, pick/place, follow path.
- 2.5D/3D software scene, joint plots, planner diagnostics.
- Deterministic seeds and reproducible plans.

### Out of v1
- Full rigid-body dynamics, contacts, grasping physics, hardware drivers.
- External planners, physics engines or collision libraries.
- Databases, CRDTs, crash analysis, observability.

## Architecture

```
kinetic/
  Cargo.toml
  crates/
    kinetic-model/
      src/robot.rs       # links, joints, models
      src/geometry.rs    # meshes, primitives, transforms
    kinetic-kinematics/
      src/fk.rs
      src/ik.rs
      src/jacobian.rs
    kinetic-collision/
      src/broadphase.rs
      src/narrowphase.rs
      src/distance.rs
    kinetic-plan/
      src/rrt.rs
      src/prm.rs
      src/smooth.rs
      src/trajectory.rs
    kinetic-studio/
      src/server.rs
      src/json.rs
      src/assets.rs
  assets/
  examples/
  tests/ fuzz/ bench/
```

Rust std only. Own JSON, HTTP/SSE, rasterizer and UI assets.

## LOC budget (target 15–17k)

| Module | LOC |
|---|---:|
| Robot/geometry model | 1,800 |
| FK/IK/Jacobian | 2,000 |
| Collision | 2,200 |
| Planning/smoothing | 2,500 |
| Trajectory/time | 1,200 |
| Studio server/API | 1,200 |
| UI/3D viewer | 2,000 |
| Tests/fuzz/bench | 1,800 |

## Milestones and commit ranges

### P0 Scaffold (commits 1–8)
Cargo workspace, test harness, README, LICENSE, Makefile, no CI, no crates.

### P1 Model and kinematics (commits 9–22)
Links/joints → transforms → FK → Jacobian → IK → joint limits → residual tests.

### P2 Collision (commits 23–36)
Primitives → transforms → broadphase → narrowphase → distance → moving obstacles
→ collision invariants.

### P3 Planning (commits 37–54)
RRT → RRT* → PRM → shortcut smoothing → time-parameterization → grid completeness
→ deterministic seeds.

### P4 Studio (commits 55–68)
HTTP/JSON/SSE → embedded assets → scene → joint plots → planner diagnostics →
task scripts.

### P5 Hardening (commits 69–84)
1,000 IK targets → 500 planning queries → malformed scene fuzz → benchmarks →
docs → FINAL_REPORT.

## Testing

- 1,000 IK targets residual < 1e-6.
- 500 planning queries collision-free and within limits.
- Paths continuous; time-parameterized; no jumps.
- 99% completeness on solvable grid worlds.
- Deterministic seeds reproduce plans.
- 1,000 malformed scenes fail cleanly.
- Studio Playwright: edit obstacle, replan, validate.

## Acceptance criteria

- Build zero warnings; tests pass.
- IK residual and collision invariants pass.
- Planning completeness on grid worlds.
- Deterministic plans.
- Studio runs the full flow.
- No external crates; no external planner; no CI; no CLI-only product.

## Risks and fallbacks

- IK near singularities: report residuals and failure instead of pretending.
- Planning completeness: validate on grid worlds; document probabilistic limits.
- Collision meshes: support a documented primitive/mesh subset.

# Scene format

Scenes are JSON objects. Parsing is strict: duplicate keys, unknown robots,
wrong array lengths, non-finite numbers, excessive nesting and missing required
fields are rejected. The Studio uses exactly this format for save/load and
planning requests.

## Example

```json
{
  "name": "arm6-demo",
  "robot": "arm6",
  "q": [0.35, 0.55, -1.15, 0.0, 0.65, 0.0],
  "goal_q": [-0.25, 0.85, -0.95, 0.35, 0.55, 0.2],
  "obstacles": [
    {
      "name": "crate",
      "shape": { "kind": "box", "half_extents": [0.16, 0.16, 0.18] },
      "pose": {
        "position": [0.85, 0.55, 0.55],
        "orientation": [1, 0, 0, 0]
      },
      "velocity": [0, 0, 0]
    }
  ],
  "planner": {
    "kind": "rrt_star",
    "seed": 7,
    "max_iterations": 12000,
    "max_nodes": 8000,
    "step_size": 0.35,
    "goal_bias": 0.15,
    "goal_connect_radius": 0.8,
    "samples": 900,
    "neighbors": 10,
    "rewire_radius": 0.7,
    "extra_iterations": 120,
    "smooth_iterations": 300,
    "velocity_fraction": 0.7,
    "acceleration_fraction": 0.5
  }
}
```

## Top-level fields

| Field | Required | Meaning |
|---|---|---|
| `name` | no | Scene label, 1–128 bytes; defaults to robot name |
| `robot` | yes | `arm6` or `mobile` |
| `q` | no | Initial configuration; defaults to the robot demo pose |
| `goal_q` | one goal | Joint-space goal, exactly `robot.dof()` values |
| `goal_pose` | one goal | Cartesian goal `{position, orientation}` or `{position, rpy}` |
| `obstacles` | no | Up to 128 obstacle objects |
| `planner` | no | Planner settings; missing fields use defaults |

Units are meters and radians. The mobile base configuration is
`[x, y, yaw, mast_yaw, shoulder, elbow]`; the arm is six revolute joints.

## Obstacle objects

An obstacle has a unique `name`, a `shape`, and either a `pose` object or
top-level `position`/`orientation`/`rpy`. `velocity` is a constant linear world
velocity in m/s and defaults to zero. Moving obstacles are highlighted in the
Studio and sampled by time-aware validation.

### Shapes

```json
{ "kind": "sphere", "radius": 0.14 }
{ "kind": "capsule", "radius": 0.1, "half_height": 0.3 }
{ "kind": "box", "half_extents": [0.2, 0.3, 0.1] }
{ "kind": "mesh", "vertices": [[0,0,0], [1,0,0], [0,1,0]], "triangles": [[0,1,2]] }
```

Capsules use the local Z axis; `half_height` is half the cylindrical section.
Meshes are triangle surfaces, not solids. Mesh limits are 65,536 vertices and
131,072 triangles; the preview renderer visits at most 20,000 triangles per mesh.

## Goals

Exactly one of `goal_q` and `goal_pose` is allowed.

```json
"goal_q": [0, 0.5, -0.8, 0, 0.4, 0]
```

```json
"goal_pose": {
  "position": [0.4, 0.1, 1.1],
  "orientation": [0.9239, 0.3827, 0, 0]
}
```

`orientation` is `[w, x, y, z]` and is normalized defensively. `rpy` uses
intrinsic roll/pitch/yaw. A pose goal is solved with IK when a planning request
starts; an unreachable goal is reported as an HTTP error, not as a fake plan.

## Planner settings

| Field | Range | Used by |
|---|---:|---|
| `kind` | `rrt`, `rrt_star`, `prm` | all |
| `seed` | non-negative safe integer | all |
| `max_iterations` | 1–1,000,000 | RRT/RRT* |
| `max_nodes` | 1–200,000 | RRT/RRT* |
| `step_size` | (0, 4] | RRT/RRT* |
| `goal_bias` | [0, 1] | RRT/RRT* |
| `goal_connect_radius` | (0, 10] | RRT/RRT* |
| `samples` | 1–20,000 | PRM |
| `neighbors` | 1–128 | PRM |
| `rewire_radius` | positive | RRT* |
| `extra_iterations` | any non-negative | RRT* |
| `smooth_iterations` | any non-negative | smoothing |
| `velocity_fraction` | [0.01, 1] | trajectory |
| `acceleration_fraction` | [0.01, 1] | trajectory |

Edge validation uses 0.02 configuration-space resolution; final pipeline
validation uses the same resolution.

## Export

`GET /api/export` returns the current scene with a
`Content-Disposition: attachment` header. The JSON is compact, deterministic and
round-trips exactly through `SceneSpec::from_json`.

# Studio API

The Studio serves HTTP/1.1 on a random loopback port. API requests require the
launcher token in either header or query:

```
X-Kinetic-Token: <token>
?token=<token>
```

The page URL printed by the launcher contains the token. Static assets are
public on loopback; every `/api/*` route except `/api/health` is authenticated.
Responses close the connection after one response. Bodies are capped at 1 MiB;
headers at 64 KiB; no chunked transfer encoding is supported.

Errors are JSON:

```json
{ "error": "human readable reason" }
```

## Endpoints

### `GET /api/meta`

Robot list, demo scenes, home configurations and UI limits.

### `GET /api/scene`

Returns:

```json
{
  "scene": { ...scene format... },
  "robot": { "name": "arm6", "dof": 6, "links": [...], "joints": [...] },
  "summary": { "q": [...], "collision": {...}, "goal": {...} }
}
```

`robot.links` includes colors and local collider shapes/poses; `robot.joints`
includes origins, axes, parent/child indices and limits. The UI uses this to run
its own FK for rendering.

### `POST /api/scene`

Accepts a scene object, or `{ "scene": ... }`, validates it and makes it current.
Returns the same payload as `GET /api/scene`.

### `POST /api/fk`

```json
{ "q": [0, 0.5, -0.8, 0, 0.4, 0] }
```

Returns link world poses, joint frames/axes and the end-effector transform.
Non-finite or wrong-length configurations return 400.

### `POST /api/ik`

```json
{
  "target": {
    "position": [0.4, 0.1, 1.1],
    "orientation": [0.9239, 0.3827, 0, 0]
  },
  "seed": 7
}
```

Returns `success`, `q`, `position_error`, `orientation_error`, `residual`,
`iterations`, `attempts`, and a collision report when the solution is valid.
Failure is reported honestly with residuals; it is not an HTTP error.

### `POST /api/check`

```json
{ "q": [...], "scene": { ...optional scene... } }
```

Returns `{ "q": ..., "report": { "colliding": bool, "min_clearance": number|null,
"pairs": [...], "checked_pairs": n, "broadphase_candidates": n } }`. Passing a
scene validates and stores it before checking, so obstacle edits are reflected
immediately.

### `POST /api/plan`

```json
{ "scene": { ...scene... } }
```

The scene is optional; an empty body uses the current scene. Pose goals are
solved with IK first; an unreachable pose returns 400 with residual details.
Otherwise the server starts a background job and returns:

```json
{ "job_id": 1, "state": "queued" }
```

At most four planning workers run concurrently. The job table retains 64 jobs and
evicts the oldest completed job when full. Additional jobs receive 429.

### `GET /api/jobs/<id>`

```json
{
  "id": 1,
  "kind": "plan",
  "state": "done",
  "result": { ...planner result... },
  "error": null
}
```

Plan results include:

- `success`, `message`, `path_valid`, `goal_q`;
- `path` (smoothed or planner path), `path_downsampled`;
- planner `stats`: iterations, nodes, edges, valid/invalid states, elapsed ms;
- smoothing: shortcuts, blends, waypoints;
- `trajectory`: duration, sample count, downsampled `[time, q..., v...]` rows;
- `validation`: max velocity/acceleration ratios, position jump and violations.

If a planner cannot find a path, the job still completes with `success: false`;
the UI displays the reported reason. Internal errors set state `failed`.

### `GET /api/events`

Server-sent events. Requires the token as a query parameter because `EventSource`
cannot set headers. Events:

- `hello` with uptime;
- `job` with `{id, state}` for queued/running/done/failed transitions;
- `log` with `{message, level}` for scene and job announcements.

The broadcaster keeps the last 256 events. A lagging client resumes at the
oldest retained event. Heartbeats are sent every ten seconds.

### `POST /api/render`

```json
{
  "q": [...],
  "width": 480,
  "height": 360,
  "path": [[...], [...]],
  "scene": { ...optional... }
}
```

Returns `image/png` from the in-process software rasterizer. Width and height
must be 64–1024. The path overlay is drawn at the end-effector positions. The UI
uses `blob:` object URLs to display the preview; CSP allows `blob:` images.

### `GET /api/export`

Downloads the current scene as JSON.

### `GET /api/health`

Unauthenticated liveness endpoint returning uptime, running job count and active
worker count. It exposes no scene or credential data.

## UI flow

1. `GET /api/meta` and `GET /api/scene` build the initial page.
2. Joint and knob edits run client FK immediately for rendering, then call
   `/api/check` with the full scene for authoritative collision status.
3. Plan posts the scene and polls the job; SSE triggers an immediate poll on
   state changes.
4. A successful result populates the path, playback samples, diagnostics and
   software snapshot.

## Task endpoints

Tasks compose IK, planning, smoothing and time parameterization in one job.
They use the same job table, SSE events and concurrency limits as `/api/plan`.
The request body may include `"scene"` to validate and store a scene first, and
may include `"q"` to override the start configuration.

### `POST /api/task/reach`

```json
{
  "target": { "position": [0.4, 0.1, 1.1], "orientation": [1, 0, 0, 0] },
  "q": [0, 0.4, -0.7, 0, 0.5, 0]
}
```

Returns `{ "job_id": n, "kind": "reach", "state": "queued" }`. The result
contains `stages`, `path`, `trajectory`, `validation`, `success` and `message`.
An IK failure or collision at a stage is reported as `success: false` with the
stage residuals; it is not silently retargeted.

### `POST /api/task/pick_place`

```json
{
  "object": [0.45, 0.15, 1.0],
  "place": [0.55, -0.2, 1.0]
}
```

Builds approach/grasp/lift/transfer/place/retreat stages with a downward tool
orientation, solves IK at each, plans between configurations and validates the
stitched trajectory.

### `POST /api/task/follow`

```json
{
  "waypoints": [
    { "position": [0.3, 0.1, 1.1], "orientation": [1, 0, 0, 0] },
    { "position": [0.4, -0.1, 1.0], "orientation": [1, 0, 0, 0] }
  ]
}
```

Solves IK along the waypoints and plans each inter-waypoint segment. At most 32
waypoints are accepted.

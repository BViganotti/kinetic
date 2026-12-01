# Studio guide

The Studio is a single-page workbench served from the binary. It has no build
step, bundler, external fonts or assets. The launcher opens it automatically:

```sh
cargo run --release
```

The URL contains a per-session token. Keep it; API calls without it are
rejected.

## Layout

- **Robot panel**: choose `arm6` or `mobile`, load the demo, reset to home, and
  move every joint with a slider. The 3D view updates immediately using client
  FK; the `clearance` HUD is updated by an authoritative server collision query.
- **Viewport**: drag to orbit, wheel to zoom. The robot, obstacles, goal axes and
  planned end-effector path are drawn with depth-sorted primitives.
- **Goal panel**: edit joint goals or switch to a Cartesian pose goal (position
  and RPY). **Solve IK** fills the goal from a converged solution. **Set goal to
  current** copies the current configuration.
- **Obstacles**: add a box or sphere, remove any obstacle, or clear all. Moving
  obstacles are drawn in amber. Every edit is included in the next collision
  check and plan request.
- **Planner**: choose RRT, RRT* or PRM; edit seed, iteration budget and step
  size. Other planner fields keep their scene defaults.
- **Diagnostics**: plan success, planner name, nodes, iterations, waypoints,
  path length, edges, smoothing counts, duration, sample count and
  velocity/acceleration ratios. Failed plans show the reason.
- **Joint plot**: normalized joint positions over trajectory time; the amber
  line tracks playback.
- **Render preview**: **Render snapshot** calls the software rasterizer and
  displays the PNG. Planning also requests a snapshot automatically.
- **Playback**: play/pause, scrub the timeline and watch the time readout. Space
  toggles playback when the page body has focus.
- **Event log**: SSE connection state, scene loads, job transitions and
  validation messages.

## Full workflow

1. Load the arm demo.
2. Move a joint; confirm the robot moves and the clearance readout updates.
3. Optionally add an obstacle and confirm it appears in the viewport.
4. Press **Plan**. The button enters a busy state; a job is queued and SSE
   announces its state.
5. Inspect diagnostics. Success requires final path validation and trajectory
   validation; a failed plan reports the reason instead of showing a path.
6. Press play or scrub. The robot follows the timed joint trajectory.
7. Render a snapshot and compare it with the viewport.
8. Remove/add an obstacle, replan, and observe the new path and diagnostics.
9. Switch to a pose goal, edit XYZ/RPY, and solve IK. The residual is shown in
   the toast and the goal becomes the solved joint configuration.

## Visual diagnostics

- Planned end-effector path: green polyline.
- Goal frame: RGB axes at the end-effector goal.
- Current end effector: green ring.
- Colliding status: clearance HUD turns red and reports the pair, while the
  report JSON contains link/object indices and distances.
- Moving obstacles: amber geometry and a velocity vector in the scene JSON.

## Known UI limits

- Obstacle transforms are not editable numerically in v1; add/remove primitives
  and use scene JSON to set precise poses.
- The trajectory plot normalizes each joint to its own range.
- The preview camera is fitted automatically each render; the interactive camera
  is independent.
- The browser UI requires a modern browser with Canvas 2D, `fetch`, `EventSource`
  and `URL.createObjectURL`.

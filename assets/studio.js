/* Kinetic Studio — original, dependency-free UI. */
(() => {
  "use strict";

  const TOKEN = new URLSearchParams(window.location.search).get("token") || "";
  const $ = (id) => document.getElementById(id);
  const state = {
    meta: null,
    scene: null,
    robot: null,
    summary: null,
    fk: null,
    linkPoses: null,
    viewQ: [],
    previewQ: null,
    goalQ: null,
    goalMode: "joints",
    pathPoints: [],
    pathConfigs: [],
    trajectory: null,
    result: null,
    jobId: null,
    busy: false,
    lastCheck: null,
    camera: { yaw: -0.92, pitch: 0.3, dist: 3.8, target: [0.0, 0.0, 0.8] },
    playing: false,
    playStarted: 0,
    playFrom: 0,
    playTime: 0,
    dirty: true,
    dragging: null,
    lastFrame: 0,
    frames: 0,
    fpsAt: 0,
    toastTimer: null,
    checkTimer: null,
  };

  const COLORS = ["#6cb6ff", "#55d6b0", "#f2b35e", "#c58cff", "#f07178", "#7ee787", "#79c0ff", "#ffa657"];

  /* ------------------------------------------------------------------ API */
  async function api(method, path, body) {
    const headers = { "X-Kinetic-Token": TOKEN };
    const init = { method, headers, cache: "no-store" };
    if (body !== undefined) {
      headers["Content-Type"] = "application/json";
      init.body = JSON.stringify(body);
    }
    const response = await fetch(path, init);
    const text = await response.text();
    let data = null;
    if (text) {
      try { data = JSON.parse(text); } catch (_) { data = { error: text }; }
    }
    if (!response.ok) {
      const message = data && data.error ? data.error : `HTTP ${response.status}`;
      throw new Error(message);
    }
    return data;
  }

  function log(message, level = "") {
    const entry = document.createElement("div");
    entry.className = "entry" + (level ? " " + level : "");
    const stamp = new Date().toLocaleTimeString([], { hour12: false });
    entry.textContent = `${stamp}  ${message}`;
    const box = $("log");
    box.prepend(entry);
    while (box.children.length > 160) box.lastChild.remove();
  }

  function toast(message, kind = "") {
    const box = $("toast");
    box.textContent = message;
    box.className = "toast" + (kind ? " " + kind : "");
    clearTimeout(state.toastTimer);
    state.toastTimer = setTimeout(() => box.classList.add("hidden"), 4200);
  }

  function setStatus(text, cls) {
    const badge = $("connection-status");
    badge.textContent = text;
    badge.className = "badge " + cls;
  }

  function setBusy(busy) {
    state.busy = busy;
    $("plan-button").disabled = busy;
    $("plan-button").textContent = busy ? "Planning…" : "Plan";
    $("cancel-button").classList.toggle("hidden", !busy);
  }

  /* --------------------------------------------------------------- matrix */
  const I3 = [1, 0, 0, 0, 1, 0, 0, 0, 1];
  const T_ID = { R: I3, t: [0, 0, 0] };

  function mm(a, b) {
    const out = new Array(9);
    for (let r = 0; r < 3; r++) {
      for (let c = 0; c < 3; c++) {
        out[r * 3 + c] = a[r * 3] * b[c] + a[r * 3 + 1] * b[3 + c] + a[r * 3 + 2] * b[6 + c];
      }
    }
    return out;
  }
  function mv(m, v) {
    return [
      m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
      m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
      m[6] * v[0] + m[7] * v[1] + m[8] * v[2],
    ];
  }
  function compose(a, b) {
    const rotated = mv(a.R, b.t);
    return {
      R: mm(a.R, b.R),
      t: [a.t[0] + rotated[0], a.t[1] + rotated[1], a.t[2] + rotated[2]],
    };
  }
  function translate(x, y, z) { return { R: I3, t: [x, y, z] }; }
  function quatMat(q) {
    const w = q[0] || 0, x = q[1] || 0, y = q[2] || 0, z = q[3] || 0;
    return [
      1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y),
      2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x),
      2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y),
    ];
  }
  function axisMat(axis, angle) {
    const n = Math.hypot(axis[0], axis[1], axis[2]) || 1;
    const x = axis[0] / n, y = axis[1] / n, z = axis[2] / n;
    const c = Math.cos(angle), s = Math.sin(angle), t = 1 - c;
    return [
      c + x * x * t, x * y * t - z * s, x * z * t + y * s,
      y * x * t + z * s, c + y * y * t, y * z * t - x * s,
      z * x * t - y * s, z * y * t + x * s, c + z * z * t,
    ];
  }
  function poseToT(pose) {
    if (!pose) return T_ID;
    const p = pose.position || [0, 0, 0];
    return { R: quatMat(pose.orientation || [1, 0, 0, 0]), t: [p[0], p[1], p[2]] };
  }
  function point(T, v) {
    const r = mv(T.R, v);
    return [r[0] + T.t[0], r[1] + T.t[1], r[2] + T.t[2]];
  }
  function dir(T, v) { return mv(T.R, v); }
  function cross(a, b) {
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  }
  function norm(a) {
    const n = Math.hypot(a[0], a[1], a[2]);
    return n > 1e-12 ? [a[0] / n, a[1] / n, a[2] / n] : [0, 0, 1];
  }
  function wrapAngle(a) {
    if (!Number.isFinite(a)) return 0;
    const t = Math.PI * 2;
    let v = a - t * Math.floor((a + Math.PI) / t);
    if (v >= Math.PI) v -= t;
    return v;
  }

  function robotFk(q) {
    const robot = state.robot;
    if (!robot) return null;
    const poses = new Array(robot.links.length).fill(null).map(() => ({ R: I3, t: [0, 0, 0] }));
    let base = T_ID;
    if (robot.base === "planar") {
      base = compose(translate(q[0] || 0, q[1] || 0, 0), { R: axisMat([0, 0, 1], q[2] || 0), t: [0, 0, 0] });
    }
    poses[robot.root] = base;
    const children = robot.links.map(() => []);
    robot.joints.forEach((joint, index) => {
      if (children[joint.parent]) children[joint.parent].push(index);
    });
    const queue = [robot.root];
    while (queue.length) {
      const link = queue.pop();
      for (const jointIndex of children[link] || []) {
        const joint = robot.joints[jointIndex];
        const parent = poses[link] || T_ID;
        const origin = compose(parent, poseToT(joint.origin));
        const value = joint.q_index == null ? 0 : (q[joint.q_index] || 0);
        let motion = T_ID;
        if (joint.motion && joint.motion.kind === "revolute") {
          motion = { R: axisMat(joint.motion.axis, value), t: [0, 0, 0] };
        } else if (joint.motion && joint.motion.kind === "prismatic") {
          motion = translate(
            joint.motion.axis[0] * value,
            joint.motion.axis[1] * value,
            joint.motion.axis[2] * value
          );
        }
        poses[joint.child] = compose(origin, motion);
        queue.push(joint.child);
      }
    }
    return poses;
  }

  /* ------------------------------------------------------------- drawing */
  const canvas = $("viewport");
  const ctx = canvas.getContext("2d");

  function resizeCanvas() {
    const ratio = window.devicePixelRatio || 1;
    const rect = canvas.getBoundingClientRect();
    canvas.width = Math.max(2, Math.floor(rect.width * ratio));
    canvas.height = Math.max(2, Math.floor(rect.height * ratio));
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    state.dirty = true;
    resizePlot();
  }

  function cameraFrame() {
    const c = state.camera;
    const cp = Math.cos(c.pitch), sp = Math.sin(c.pitch);
    const eye = [
      c.target[0] + c.dist * cp * Math.cos(c.yaw),
      c.target[1] + c.dist * cp * Math.sin(c.yaw),
      c.target[2] + c.dist * sp,
    ];
    const forward = norm([c.target[0] - eye[0], c.target[1] - eye[1], c.target[2] - eye[2]]);
    let right = cross(forward, [0, 0, 1]);
    if (Math.hypot(right[0], right[1], right[2]) < 1e-6) right = [1, 0, 0];
    right = norm(right);
    const up = norm(cross(right, forward));
    return { eye, forward, right, up };
  }

  function makeProjector() {
    const frame = cameraFrame();
    const rect = canvas.getBoundingClientRect();
    const w = rect.width, h = rect.height;
    const focal = h * 0.95;
    return (p) => {
      const d = [p[0] - frame.eye[0], p[1] - frame.eye[1], p[2] - frame.eye[2]];
      const depth = d[0] * frame.forward[0] + d[1] * frame.forward[1] + d[2] * frame.forward[2];
      if (depth <= 0.02) return null;
      const x = d[0] * frame.right[0] + d[1] * frame.right[1] + d[2] * frame.right[2];
      const y = d[0] * frame.up[0] + d[1] * frame.up[1] + d[2] * frame.up[2];
      return { x: w / 2 + (x * focal) / depth, y: h / 2 - (y * focal) / depth, depth, focal };
    };
  }

  function rgba(color, alpha) {
    return `rgba(${color[0]},${color[1]},${color[2]},${alpha})`;
  }
  function shade(color, factor) {
    return [
      Math.min(255, Math.round(color[0] * factor)),
      Math.min(255, Math.round(color[1] * factor)),
      Math.min(255, Math.round(color[2] * factor)),
    ];
  }

  function drawScene() {
    const rect = canvas.getBoundingClientRect();
    const width = rect.width, height = rect.height;
    ctx.clearRect(0, 0, width, height);
    const gradient = ctx.createRadialGradient(width * 0.5, height * 0.4, 20, width * 0.5, height * 0.45, height * 0.9);
    gradient.addColorStop(0, "#12202c");
    gradient.addColorStop(1, "#080d13");
    ctx.fillStyle = gradient;
    ctx.fillRect(0, 0, width, height);
    const project = makeProjector();
    drawGrid(project, width, height);
    const primitives = [];
    if (state.scene && Array.isArray(state.scene.obstacles)) {
      for (const obstacle of state.scene.obstacles) {
        collectObstacle(obstacle, project, primitives);
      }
    }
    const q = state.previewQ || state.viewQ;
    const poses = robotFk(q);
    if (poses && state.robot) {
      state.robot.links.forEach((link, index) => {
        const linkPose = poses[index];
        (link.colliders || []).forEach((collider) => {
          const world = compose(linkPose, poseToT(collider.pose));
          collectShape(collider.shape, world, link.color || [140, 170, 200], project, primitives, 0.95);
        });
      });
      drawEndEffector(poses[state.robot.end_effector], project);
    }
    if (state.goalQ && state.robot) {
      const goalPoses = robotFk(state.goalQ);
      if (goalPoses) drawGoalMarker(goalPoses[state.robot.end_effector], project);
    } else if (state.scene && state.scene.goal_pose) {
      drawGoalMarker(poseToT(state.scene.goal_pose), project);
    }
    primitives.sort((a, b) => b.depth - a.depth);
    for (const primitive of primitives) primitive.draw();
    drawPath(project);
    drawStatusOverlay(project);
    state.dirty = false;
  }

  function drawGrid(project, width, height) {
    ctx.lineWidth = 1;
    for (let i = -8; i <= 8; i++) {
      const half = i * 0.5;
      const a = project([-4, half, 0]);
      const b = project([4, half, 0]);
      const c = project([half, -4, 0]);
      const d = project([half, 4, 0]);
      ctx.strokeStyle = i === 0 ? "rgba(96,130,160,0.32)" : "rgba(56,78,102,0.20)";
      if (a && b) { ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke(); }
      if (c && d) { ctx.beginPath(); ctx.moveTo(c.x, c.y); ctx.lineTo(d.x, d.y); ctx.stroke(); }
    }
    const origin = project([0, 0, 0]);
    if (origin) {
      ctx.fillStyle = "rgba(120,150,180,0.6)";
      ctx.beginPath();
      ctx.arc(origin.x, origin.y, 2.2, 0, Math.PI * 2);
      ctx.fill();
    }
    const fade = ctx.createLinearGradient(0, height * 0.45, 0, height);
    fade.addColorStop(0, "rgba(8,13,19,0)");
    fade.addColorStop(1, "rgba(8,13,19,0.55)");
    ctx.fillStyle = fade;
    ctx.fillRect(0, height * 0.45, width, height * 0.55);
  }

  function collectShape(shape, T, color, project, primitives, alpha) {
    if (!shape) return;
    if (shape.kind === "sphere") {
      const c = project(T.t);
      if (!c) return;
      const radius = Math.max(1.4, (c.focal * shape.radius) / c.depth);
      primitives.push({
        depth: c.depth,
        draw: () => {
          const g = ctx.createRadialGradient(c.x - radius * 0.35, c.y - radius * 0.35, radius * 0.1, c.x, c.y, radius);
          g.addColorStop(0, rgba(shade(color, 1.35), alpha));
          g.addColorStop(0.7, rgba(color, alpha));
          g.addColorStop(1, rgba(shade(color, 0.42), alpha));
          ctx.fillStyle = g;
          ctx.beginPath();
          ctx.arc(c.x, c.y, radius, 0, Math.PI * 2);
          ctx.fill();
          ctx.strokeStyle = "rgba(8,14,20,0.5)";
          ctx.lineWidth = 1;
          ctx.stroke();
        },
      });
    } else if (shape.kind === "capsule") {
      const a = project(point(T, [0, 0, -shape.half_height]));
      const b = project(point(T, [0, 0, shape.half_height]));
      if (!a || !b) return;
      const width = Math.max(1.5, (a.focal * 2 * shape.radius) / Math.max(0.1, (a.depth + b.depth) / 2));
      primitives.push({
        depth: (a.depth + b.depth) / 2,
        draw: () => {
          ctx.lineCap = "round";
          ctx.strokeStyle = "rgba(5,10,15,0.5)";
          ctx.lineWidth = width + 3;
          ctx.beginPath();
          ctx.moveTo(a.x, a.y);
          ctx.lineTo(b.x, b.y);
          ctx.stroke();
          ctx.strokeStyle = rgba(color, alpha);
          ctx.lineWidth = width;
          ctx.beginPath();
          ctx.moveTo(a.x, a.y);
          ctx.lineTo(b.x, b.y);
          ctx.stroke();
          ctx.strokeStyle = rgba(shade(color, 1.4), 0.5);
          ctx.lineWidth = Math.max(1, width * 0.3);
          ctx.beginPath();
          ctx.moveTo(a.x - width * 0.16, a.y - width * 0.2);
          ctx.lineTo(b.x - width * 0.16, b.y - width * 0.2);
          ctx.stroke();
        },
      });
    } else if (shape.kind === "box") {
      const h = shape.half_extents;
      const signs = [
        [-1, -1, -1], [-1, -1, 1], [-1, 1, -1], [-1, 1, 1],
        [1, -1, -1], [1, -1, 1], [1, 1, -1], [1, 1, 1],
      ];
      const corners = signs.map(([sx, sy, sz]) => {
        const local = [sx * h[0], sy * h[1], sz * h[2]];
        return { p: local, s: project(point(T, local)) };
      });
      if (corners.some((corner) => !corner.s)) return;
      const center = project(T.t);
      if (!center) return;
      const faces = [
        [0, 2, 6, 4], [1, 5, 7, 3], [0, 4, 5, 1],
        [2, 3, 7, 6], [0, 1, 3, 2], [4, 6, 7, 5],
      ];
      primitives.push({
        depth: center.depth,
        draw: () => {
          const sorted = faces
            .map((face) => ({
              face,
              depth: face.reduce((acc, i) => acc + corners[i].s.depth, 0) / 4,
            }))
            .sort((a, b) => b.depth - a.depth);
          for (const { face, depth } of sorted) {
            const pts = face.map((i) => corners[i].s);
            ctx.fillStyle = rgba(shade(color, 0.65 + Math.min(0.6, depth * 0.06)), alpha * 0.42);
            ctx.strokeStyle = rgba(shade(color, 1.15), alpha * 0.85);
            ctx.lineWidth = 1.1;
            ctx.beginPath();
            ctx.moveTo(pts[0].x, pts[0].y);
            for (let i = 1; i < pts.length; i++) ctx.lineTo(pts[i].x, pts[i].y);
            ctx.closePath();
            ctx.fill();
            ctx.stroke();
          }
        },
      });
    } else if (shape.kind === "mesh" && Array.isArray(shape.vertices) && Array.isArray(shape.triangles)) {
      const projected = shape.vertices.map((v) => project(point(T, v)));
      let depthSum = 0, depthCount = 0;
      for (const p of projected) if (p) { depthSum += p.depth; depthCount++; }
      if (!depthCount) return;
      primitives.push({
        depth: depthSum / depthCount,
        draw: () => {
          ctx.strokeStyle = rgba(color, alpha * 0.55);
          ctx.lineWidth = 0.8;
          for (const triangle of shape.triangles.slice(0, 1500)) {
            const a = projected[triangle[0]], b = projected[triangle[1]], c = projected[triangle[2]];
            if (!a || !b || !c) continue;
            ctx.beginPath();
            ctx.moveTo(a.x, a.y);
            ctx.lineTo(b.x, b.y);
            ctx.lineTo(c.x, c.y);
            ctx.closePath();
            ctx.stroke();
          }
        },
      });
    }
  }

  function collectObstacle(obstacle, project, primitives) {
    const T = poseToT(obstacle.pose || { position: [0, 0, 0], orientation: [1, 0, 0, 0] });
    const moving = Array.isArray(obstacle.velocity) && Math.hypot(...obstacle.velocity) > 1e-9;
    collectShape(obstacle.shape, T, moving ? [242, 179, 94] : [126, 158, 196], project, primitives, 0.92);
  }

  function drawEndEffector(T, project) {
    if (!T) return;
    const p = project(T.t);
    if (!p) return;
    ctx.strokeStyle = "rgba(85,214,176,0.9)";
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.arc(p.x, p.y, Math.max(4, 8 - p.depth * 0.6), 0, Math.PI * 2);
    ctx.stroke();
  }

  function drawGoalMarker(T, project) {
    if (!T) return;
    const p = project(T.t);
    if (!p) return;
    const length = 0.16;
    const axes = [
      [1, 0, 0, "#f07178"],
      [0, 1, 0, "#55d6b0"],
      [0, 0, 1, "#6cb6ff"],
    ];
    for (const [x, y, z, color] of axes) {
      const d = dir(T, [x, y, z]);
      const e = project([T.t[0] + d[0] * length, T.t[1] + d[1] * length, T.t[2] + d[2] * length]);
      if (!e) continue;
      ctx.strokeStyle = color;
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.moveTo(p.x, p.y);
      ctx.lineTo(e.x, e.y);
      ctx.stroke();
    }
    ctx.strokeStyle = "rgba(242,179,94,0.8)";
    ctx.setLineDash([3, 4]);
    ctx.beginPath();
    ctx.arc(p.x, p.y, 11, 0, Math.PI * 2);
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function drawPath(project) {
    if (!state.pathPoints || state.pathPoints.length < 2) return;
    ctx.strokeStyle = "rgba(85,214,176,0.85)";
    ctx.lineWidth = 2.2;
    ctx.beginPath();
    let started = false;
    for (const p of state.pathPoints) {
      const s = project(p);
      if (!s) { started = false; continue; }
      if (!started) { ctx.moveTo(s.x, s.y); started = true; } else { ctx.lineTo(s.x, s.y); }
    }
    ctx.stroke();
    ctx.fillStyle = "rgba(85,214,176,0.8)";
    for (const p of state.pathPoints) {
      const s = project(p);
      if (!s) continue;
      ctx.beginPath();
      ctx.arc(s.x, s.y, 1.6, 0, Math.PI * 2);
      ctx.fill();
    }
  }

  function drawStatusOverlay(project) {
    if (!state.lastCheck) return;
    const p = project([state.camera.target[0], state.camera.target[1], 0]);
    if (!p) return;
    ctx.font = "10px ui-monospace, monospace";
    ctx.fillStyle = state.lastCheck.colliding ? "rgba(240,113,120,0.9)" : "rgba(85,214,176,0.75)";
    ctx.fillText(state.lastCheck.colliding ? "collision" : "clear", 12, 20);
  }

  function drawFrame() {
    if (state.dirty || state.playing) drawScene();
    state.frames++;
    const now = performance.now();
    if (now - state.fpsAt > 1000) {
      $("fps-readout").textContent = state.playing ? `${state.frames} fps` : "idle";
      state.frames = 0;
      state.fpsAt = now;
    }
    requestAnimationFrame(drawFrame);
  }

  /* ---------------------------------------------------------------- plot */
  let plotCanvas = null;

  function resizePlot() {
    const host = $("plot");
    if (!host) return;
    if (!plotCanvas) {
      plotCanvas = document.createElement("canvas");
      plotCanvas.className = "plot-canvas";
      host.appendChild(plotCanvas);
      plotCanvas.width = host.clientWidth;
      plotCanvas.height = host.clientHeight;
    }
    plotCanvas.width = Math.max(40, host.clientWidth);
    plotCanvas.height = Math.max(40, host.clientHeight);
    drawPlot();
  }

  function drawPlot() {
    if (!plotCanvas) return;
    const w = plotCanvas.width, h = plotCanvas.height;
    const c = plotCanvas.getContext("2d");
    c.clearRect(0, 0, w, h);
    const trajectory = state.trajectory;
    if (!trajectory || !trajectory.samples || trajectory.samples.length < 2) {
      c.fillStyle = "rgba(127,147,170,0.6)";
      c.font = "10px ui-monospace, monospace";
      c.fillText("no trajectory", 10, 18);
      return;
    }
    const dof = trajectory.dof || Math.min(6, trajectory.samples[0].length - 1);
    const duration = Math.max(0.001, trajectory.duration);
    for (let joint = 0; joint < dof; joint++) {
      const limits = state.robot && state.robot.limits ? state.robot.limits[joint] : null;
      const low = limits ? limits.lower : -1;
      const span = limits ? Math.max(0.001, limits.upper - limits.lower) : 2;
      c.strokeStyle = COLORS[joint % COLORS.length];
      c.globalAlpha = 0.82;
      c.lineWidth = 1.2;
      c.beginPath();
      trajectory.samples.forEach((sample, index) => {
        const t = sample[0];
        const v = (sample[1 + joint] - low) / span;
        const x = (t / duration) * (w - 12) + 6;
        const y = h - 8 - Math.max(0, Math.min(1, v)) * (h - 20);
        if (index === 0) c.moveTo(x, y); else c.lineTo(x, y);
      });
      c.stroke();
    }
    c.globalAlpha = 1;
    if (trajectory.duration > 0 && state.playTime > 0) {
      const x = (Math.min(state.playTime, duration) / duration) * (w - 12) + 6;
      c.strokeStyle = "rgba(242,179,94,0.8)";
      c.lineWidth = 1;
      c.beginPath();
      c.moveTo(x, 4);
      c.lineTo(x, h - 4);
      c.stroke();
    }
  }

  /* --------------------------------------------------------------- scene */
  function jointLabel(name) {
    return String(name || "").replace(/_/g, " ");
  }

  function jointNameForQ(index) {
    if (!state.robot) return `q${index}`;
    const joint = state.robot.joints.find((item) => item.q_index === index);
    return joint ? joint.name : `q${index}`;
  }

  function buildJointSliders(container, values, onChange, compact) {
    container.textContent = "";
    if (!state.robot) return;
    const limits = state.robot.limits || [];
    for (let index = 0; index < state.robot.dof; index++) {
      const limit = limits[index] || { lower: -3.14, upper: 3.14 };
      const wrap = document.createElement("div");
      wrap.className = "joint";
      const head = document.createElement("div");
      head.className = "joint-head";
      const name = document.createElement("span");
      name.className = "name";
      name.textContent = `${jointNameForQ(index)} · q${index}`;
      const value = document.createElement("span");
      value.className = "value";
      value.textContent = Number(values[index] || 0).toFixed(3);
      head.append(name, value);
      const slider = document.createElement("input");
      slider.type = "range";
      slider.min = String(limit.lower);
      slider.max = String(limit.upper);
      slider.step = String(Math.max(0.001, (limit.upper - limit.lower) / 240));
      slider.value = String(values[index] || 0);
      slider.setAttribute("aria-label", `joint ${index}`);
      slider.addEventListener("input", () => {
        values[index] = Number(slider.value);
        value.textContent = Number(values[index]).toFixed(3);
        onChange(index, values[index]);
      });
      wrap.append(head, slider);
      if (!compact) {
        const bounds = document.createElement("div");
        bounds.className = "limits";
        const low = document.createElement("span");
        low.textContent = limit.lower.toFixed(2);
        const high = document.createElement("span");
        high.textContent = limit.upper.toFixed(2);
        bounds.append(low, high);
        wrap.append(bounds);
      }
      container.appendChild(wrap);
    }
  }

  function populateJoints() {
    if (!state.scene) return;
    $("joint-list").textContent = "";
    buildJointSliders($("joint-list"), state.scene.q, (index, value) => {
      state.viewQ[index] = value;
      state.previewQ = null;
      state.lastCheck = null;
      state.dirty = true;
      state.pathPoints = [];
      scheduleCheck();
    }, false);
    $("goal-joint-list").textContent = "";
    if (state.goalQ) {
      buildJointSliders($("goal-joint-list"), state.goalQ, () => {
        state.dirty = true;
        refreshGoalPoints();
      }, true);
    }
  }

  function refreshGoalPoints() {
    if (!state.robot) return;
    if (state.goalMode === "joints" && state.goalQ) {
      state.dirty = true;
    }
  }

  function renderObstacles() {
    const list = $("obstacle-list");
    list.textContent = "";
    if (!state.scene || !Array.isArray(state.scene.obstacles)) return;
    state.scene.obstacles.forEach((obstacle, index) => {
      const row = document.createElement("div");
      row.className = "obstacle";
      const label = document.createElement("span");
      label.textContent = obstacle.name || `obstacle_${index}`;
      const kind = document.createElement("span");
      kind.className = "kind";
      kind.textContent = obstacle.shape ? obstacle.shape.kind : "?";
      const remove = document.createElement("button");
      remove.className = "remove";
      remove.textContent = "×";
      remove.title = "remove obstacle";
      remove.addEventListener("click", () => {
        state.scene.obstacles.splice(index, 1);
        renderObstacles();
        state.dirty = true;
        scheduleCheck();
      });
      row.append(label, kind, remove);
      list.appendChild(row);
    });
  }

  function addObstacle(kind) {
    if (!state.scene) return;
    const count = state.scene.obstacles.length;
    const x = 0.7 + (count % 3) * 0.28;
    const y = -0.65 + Math.floor(count / 3) * 0.4;
    const z = 0.55;
    const shape = kind === "sphere"
      ? { kind: "sphere", radius: 0.11 }
      : { kind: "box", half_extents: [0.13, 0.13, 0.13] };
    state.scene.obstacles.push({
      name: `${kind}_${count + 1}`,
      shape,
      pose: { position: [x, y, z], orientation: [1, 0, 0, 0] },
      velocity: [0, 0, 0],
    });
    renderObstacles();
    state.dirty = true;
    scheduleCheck();
  }

  function applyScenePayload(payload) {
    if (!payload || !payload.scene || !payload.robot) return;
    state.scene = payload.scene;
    state.robot = payload.robot;
    state.summary = payload.summary || null;
    state.viewQ = (payload.scene.q || []).slice();
    state.previewQ = null;
    state.goalMode = payload.scene.goal_pose ? "pose" : "joints";
    state.goalQ = payload.scene.goal_q ? payload.scene.goal_q.slice() : null;
    state.result = null;
    state.trajectory = null;
    state.pathPoints = [];
    state.pathConfigs = [];
    state.playTime = 0;
    $("dof-badge").textContent = `${state.robot.dof} DOF`;
    $("goal-joints-tab").classList.toggle("active", state.goalMode === "joints");
    $("goal-pose-tab").classList.toggle("active", state.goalMode === "pose");
    $("goal-joints-view").classList.toggle("hidden", state.goalMode !== "joints");
    $("goal-pose-view").classList.toggle("hidden", state.goalMode !== "pose");
    if (payload.scene.planner) {
      $("planner-kind").value = payload.scene.planner.kind || "rrt_star";
      $("planner-seed").value = payload.scene.planner.seed ?? 7;
      $("planner-iterations").value = payload.scene.planner.max_iterations ?? 12000;
      $("planner-step").value = payload.scene.planner.step_size ?? 0.35;
      $("planner-badge").textContent = (payload.scene.planner.kind || "rrt_star").replace("_", " ");
    }
    if (payload.scene.goal_pose) {
      const p = payload.scene.goal_pose.position || [0, 0, 1];
      $("goal-x").value = p[0].toFixed(3);
      $("goal-y").value = p[1].toFixed(3);
      $("goal-z").value = p[2].toFixed(3);
    }
    if (state.robot.name === "mobile") {
      state.camera.target = [0.5, 0.25, 0.7];
      state.camera.dist = 4.6;
    } else {
      state.camera.target = [0.0, 0.0, 0.8];
      state.camera.dist = 3.8;
    }
    populateJoints();
    renderObstacles();
    state.dirty = true;
    scheduleCheck();
    drawPlot();
    log(`scene loaded · ${payload.scene.name || payload.scene.robot} · ${state.robot.links.length} links`, "ok");
  }

  function currentPlanner() {
    const base = (state.scene && state.scene.planner) || {};
    return {
      ...base,
      kind: $("planner-kind").value,
      seed: Math.max(0, Math.floor(Number($("planner-seed").value) || 0)),
      max_iterations: Math.max(1, Math.floor(Number($("planner-iterations").value) || 12000)),
      step_size: Math.max(0.01, Number($("planner-step").value) || 0.35),
    };
  }

  function goalPoseFromInputs() {
    const r = Number($("goal-roll").value) || 0;
    const p = Number($("goal-pitch").value) || 0;
    const y = Number($("goal-yaw").value) || 0;
    const cy = Math.cos(y * 0.5), sy = Math.sin(y * 0.5);
    const cp = Math.cos(p * 0.5), sp = Math.sin(p * 0.5);
    const cr = Math.cos(r * 0.5), sr = Math.sin(r * 0.5);
    const q = [
      cr * cp * cy + sr * sp * sy,
      sr * cp * cy - cr * sp * sy,
      cr * sp * cy + sr * cp * sy,
      cr * cp * sy - sr * sp * cy,
    ];
    return {
      position: [
        Number($("goal-x").value) || 0,
        Number($("goal-y").value) || 0,
        Number($("goal-z").value) || 0,
      ],
      orientation: q,
    };
  }

  function buildScene() {
    const scene = JSON.parse(JSON.stringify(state.scene));
    scene.q = state.scene.q.slice();
    scene.obstacles = JSON.parse(JSON.stringify(state.scene.obstacles));
    scene.planner = currentPlanner();
    if (state.goalMode === "pose") {
      scene.goal_pose = goalPoseFromInputs();
      delete scene.goal_q;
    } else {
      if (!state.goalQ) state.goalQ = scene.q.slice();
      scene.goal_q = state.goalQ.slice();
      delete scene.goal_pose;
    }
    return scene;
  }

  function scheduleCheck() {
    clearTimeout(state.checkTimer);
    state.checkTimer = setTimeout(async () => {
      if (!state.scene) return;
      try {
        const payload = await api("POST", "/api/check", { q: state.viewQ, scene: buildScene() });
        state.lastCheck = payload.report;
        $("clearance-readout").textContent = payload.report.min_clearance == null
          ? (payload.report.colliding ? "clearance 0.000m" : "clearance clear")
          : `clearance ${Number(payload.report.min_clearance).toFixed(3)}m`;
        state.dirty = true;
      } catch (error) {
        $("clearance-readout").textContent = "clearance ?";
      }
    }, 160);
  }

  async function loadDemo(robotName) {
    try {
      const meta = state.meta || await api("GET", "/api/meta");
      state.meta = meta;
      const scene = meta.default_scenes[robotName];
      if (!scene) return;
      const payload = await api("POST", "/api/scene", scene);
      applyScenePayload(payload);
      toast(`${robotName} demo loaded`, "ok");
    } catch (error) {
      toast(error.message, "error");
      log(error.message, "error");
    }
  }

  /* ----------------------------------------------------------------- IK */
  async function solveGoalPose() {
    try {
      const target = goalPoseFromInputs();
      const payload = await api("POST", "/api/ik", { target, seed: Number($("planner-seed").value) || 7 });
      if (!payload.success) {
        toast("IK did not converge", "error");
        log(`IK residual ${Number(payload.residual).toExponential(2)}`, "warn");
        return;
      }
      state.goalQ = payload.q.slice();
      state.goalMode = "joints";
      $("goal-joints-tab").classList.add("active");
      $("goal-pose-tab").classList.remove("active");
      $("goal-joints-view").classList.remove("hidden");
      $("goal-pose-view").classList.add("hidden");
      populateJoints();
      state.dirty = true;
      toast(`IK solved · residual ${Number(payload.residual).toExponential(1)}`, "ok");
      log(`IK solved in ${payload.iterations} iterations`, "ok");
    } catch (error) {
      toast(error.message, "error");
      log(error.message, "error");
    }
  }

  /* --------------------------------------------------------------- plan */
  async function startPlan() {
    if (state.busy) return;
    setStatus("planning", "badge-busy");
    setBusy(true);
    state.jobId = null;
    state.result = null;
    state.trajectory = null;
    state.pathPoints = [];
    state.playTime = 0;
    drawPlot();
    log("planning requested");
    try {
      const payload = await api("POST", "/api/plan", { scene: buildScene() });
      state.jobId = payload.job_id;
      log(`job ${payload.job_id} queued`);
      pollJob();
    } catch (error) {
      setBusy(false);
      setStatus("error", "badge-error");
      toast(error.message, "error");
      log(error.message, "error");
    }
  }

  async function pollJob() {
    if (!state.jobId) return;
    try {
      const snapshot = await api("GET", `/api/jobs/${state.jobId}`);
      if (snapshot.state === "done") {
        setBusy(false);
        setStatus("online", "badge-live");
        const result = snapshot.result;
        if (result) {
          if (result.kind) handleTaskResult(result);
          else handlePlanResult(result);
        }
        state.jobId = null;
      } else if (snapshot.state === "failed") {
        setBusy(false);
        setStatus("error", "badge-error");
        toast(snapshot.error || "planning failed", "error");
        log(snapshot.error || "planning failed", "error");
        state.jobId = null;
      } else {
        setTimeout(pollJob, 320);
      }
    } catch (error) {
      setBusy(false);
      setStatus("error", "badge-error");
      toast(error.message, "error");
      state.jobId = null;
    }
  }

  function handlePlanResult(result) {
    state.result = result;
    state.lastCheck = null;
    if (result.success) {
      log(`plan ok · ${result.stats.nodes} nodes · ${Number(result.total_elapsed_ms).toFixed(0)}ms`, "ok");
      toast("path planned", "ok");
      setStatus("planned", "badge-live");
    } else {
      log(result.message || "planner failed", "error");
      toast(result.message || "planner failed", "error");
      setStatus("failed", "badge-error");
    }
    state.pathConfigs = result.path || [];
    state.pathPoints = computePathPoints(state.pathConfigs);
    state.trajectory = result.trajectory || null;
    if (state.trajectory && state.trajectory.samples && state.trajectory.samples.length) {
      const first = state.trajectory.samples[0];
      const dof = state.trajectory.dof || state.robot.dof;
      state.previewQ = first.slice(1, 1 + dof);
      state.playTime = 0;
      $("timeline").value = "0";
      $("time-readout").textContent = "0.00s";
    }
    renderDiagnostics();
    drawPlot();
    state.dirty = true;
    if (result.success) renderSnapshot();
  }

  function computePathPoints(path) {
    if (!state.robot || !Array.isArray(path)) return [];
    const eef = state.robot.end_effector;
    const points = [];
    for (const q of path) {
      const poses = robotFk(q);
      if (poses && poses[eef]) points.push(poses[eef].t);
    }
    return points;
  }

  async function startReachTask() {
    if (state.busy) return;
    if (state.goalMode !== "pose") {
      toast("switch the goal to pose mode first", "error");
      return;
    }
    setBusy(true);
    setStatus("task running", "badge-busy");
    state.result = null;
    state.trajectory = null;
    state.pathPoints = [];
    try {
      const payload = await api("POST", "/api/task/reach", {
        scene: buildScene(),
        target: goalPoseFromInputs(),
      });
      state.jobId = payload.job_id;
      log(`task job ${payload.job_id} queued`);
      pollJob();
    } catch (error) {
      setBusy(false);
      setStatus("error", "badge-error");
      toast(error.message, "error");
      log(error.message, "error");
    }
  }

  function handleTaskResult(result) {
    state.result = result;
    state.lastCheck = null;
    if (result.success) {
      setStatus("planned", "badge-live");
      toast(`${result.kind} task complete`, "ok");
      log(`${result.kind} task ok · ${result.stages ? result.stages.length : 0} stages`, "ok");
    } else {
      setStatus("failed", "badge-error");
      toast(result.message || "task failed", "error");
      log(result.message || "task failed", "error");
    }
    state.pathConfigs = result.path || [];
    state.pathPoints = computePathPoints(state.pathConfigs);
    state.trajectory = result.trajectory || null;
    if (state.trajectory && state.trajectory.samples && state.trajectory.samples.length) {
      const first = state.trajectory.samples[0];
      const dof = state.trajectory.dof || state.robot.dof;
      state.previewQ = first.slice(1, 1 + dof);
      state.playTime = 0;
      $("timeline").value = "0";
      $("time-readout").textContent = "0.00s";
    }
    renderDiagnostics();
    drawPlot();
    state.dirty = true;
    if (result.success) renderSnapshot();
  }

  function renderDiagnostics() {
    const box = $("diagnostics");
    box.textContent = "";
    const result = state.result;
    if (!result) {
      const p = document.createElement("p");
      p.className = "muted";
      p.textContent = "Load a scene and press Plan.";
      box.appendChild(p);
      return;
    }
    if (result.kind) {
      const taskRows = [
        ["task", result.kind, result.success ? "good" : "bad"],
        ["success", result.success ? "yes" : "no", result.success ? "good" : "bad"],
        ["stages", result.stages ? result.stages.length : 0],
      ];
      if (result.stages) {
        const reached = result.stages.filter((stage) => stage.reached).length;
        taskRows.push(["reached", `${reached}/${result.stages.length}`, reached === result.stages.length ? "good" : "bad"]);
      }
      if (result.trajectory) {
        taskRows.push(["duration", `${Number(result.trajectory.duration).toFixed(3)} s`]);
        taskRows.push(["samples", result.trajectory.sample_count]);
      }
      if (result.validation) {
        taskRows.push(["v ratio", Number(result.validation.max_velocity_ratio).toFixed(3), result.validation.valid ? "good" : "bad"]);
        taskRows.push(["a ratio", Number(result.validation.max_acceleration_ratio).toFixed(3), result.validation.valid ? "good" : "bad"]);
      }
      for (const [key, value, cls] of taskRows) {
        const line = document.createElement("div");
        line.className = "kv" + (cls ? " " + cls : "");
        const k = document.createElement("span");
        k.textContent = key;
        const v = document.createElement("span");
        v.textContent = String(value);
        line.append(k, v);
        box.appendChild(line);
      }
      if (!result.success && result.message) {
        const error = document.createElement("div");
        error.className = "bad";
        error.textContent = result.message;
        box.appendChild(error);
      }
      return;
    }
    const rows = [
      ["success", result.success ? "yes" : "no", result.success ? "good" : "bad"],
      ["planner", result.planner || "—"],
      ["nodes", result.stats ? result.stats.nodes : "—"],
      ["iterations", result.stats ? result.stats.iterations : "—"],
      ["waypoints", result.smoothing ? result.smoothing.waypoints : (result.path ? result.path.length : 0)],
      ["path", result.stats ? `${Number(result.stats.path_length).toFixed(2)} units` : "—"],
      ["time", result.total_elapsed_ms ? `${Number(result.total_elapsed_ms).toFixed(0)} ms` : "—"],
    ];
    if (result.stats && result.stats.edges_checked) rows.push(["edges", result.stats.edges_checked]);
    if (result.smoothing) rows.push(["shortcuts", `${result.smoothing.shortcuts} · ${result.smoothing.blends} blends`]);
    if (result.trajectory) {
      rows.push(["duration", `${Number(result.trajectory.duration).toFixed(3)} s`]);
      rows.push(["samples", `${result.trajectory.sample_count}${result.trajectory.downsampled ? " (view)" : ""}`]);
    }
    if (result.validation) {
      rows.push(["v ratio", Number(result.validation.max_velocity_ratio).toFixed(3), result.validation.valid ? "good" : "bad"]);
      rows.push(["a ratio", Number(result.validation.max_acceleration_ratio).toFixed(3), result.validation.valid ? "good" : "bad"]);
    }
    for (const [key, value, cls] of rows) {
      const line = document.createElement("div");
      line.className = "kv" + (cls ? " " + cls : "");
      const k = document.createElement("span");
      k.textContent = key;
      const v = document.createElement("span");
      v.textContent = String(value);
      line.append(k, v);
      box.appendChild(line);
    }
    if (result.validation && result.validation.violations && result.validation.violations.length) {
      const warn = document.createElement("div");
      warn.className = "bad";
      warn.textContent = result.validation.violations[0];
      box.appendChild(warn);
    }
    if (!result.success && result.message) {
      const error = document.createElement("div");
      error.className = "bad";
      error.textContent = result.message;
      box.appendChild(error);
    }
  }

  /* ----------------------------------------------------------- playback */
  function trajectoryTimeCount() {
    return state.trajectory && state.trajectory.samples ? state.trajectory.samples.length : 0;
  }

  function positionAt(time) {
    const trajectory = state.trajectory;
    if (!trajectory || !trajectory.samples || trajectory.samples.length === 0) return null;
    const samples = trajectory.samples;
    const dof = trajectory.dof || state.robot.dof;
    if (time <= samples[0][0]) return samples[0].slice(1, 1 + dof);
    if (time >= samples[samples.length - 1][0]) return samples[samples.length - 1].slice(1, 1 + dof);
    let low = 0, high = samples.length - 1;
    while (low + 1 < high) {
      const mid = (low + high) >> 1;
      if (samples[mid][0] <= time) low = mid; else high = mid;
    }
    const a = samples[low], b = samples[high];
    const span = b[0] - a[0];
    const f = span > 1e-9 ? (time - a[0]) / span : 0;
    const q = [];
    for (let i = 0; i < dof; i++) q.push(a[1 + i] + (b[1 + i] - a[1 + i]) * f);
    return q;
  }

  function setPlayhead(time) {
    if (!state.trajectory) return;
    const duration = state.trajectory.duration || 0;
    const clamped = Math.max(0, Math.min(duration, time));
    state.playTime = clamped;
    state.previewQ = positionAt(clamped);
    $("timeline").value = String(Math.round((clamped / Math.max(0.001, duration)) * 1000));
    $("time-readout").textContent = `${clamped.toFixed(2)}s`;
    state.dirty = true;
    drawPlot();
  }

  function togglePlay() {
    if (!state.trajectory) return;
    if (state.playing) {
      state.playing = false;
      $("play-button").textContent = "▶";
      return;
    }
    if (state.playTime >= (state.trajectory.duration - 1e-6)) state.playTime = 0;
    state.playing = true;
    state.playStarted = performance.now();
    state.playFrom = state.playTime;
    $("play-button").textContent = "❚❚";
    playFrame(performance.now());
  }

  function playFrame(now) {
    if (!state.playing || !state.trajectory) return;
    const time = state.playFrom + (now - state.playStarted) / 1000;
    if (time >= state.trajectory.duration) {
      setPlayhead(state.trajectory.duration);
      state.playing = false;
      $("play-button").textContent = "▶";
      return;
    }
    setPlayhead(time);
    requestAnimationFrame(playFrame);
  }

  async function renderSnapshot() {
    const image = $("render-preview");
    try {
      const body = {
        scene: buildScene(),
        q: state.previewQ || state.viewQ,
        width: 480,
        height: 360,
      };
      if (state.pathConfigs.length > 1) body.path = state.pathConfigs.slice(0, 2000);
      const response = await fetch("/api/render", {
        method: "POST",
        headers: { "X-Kinetic-Token": TOKEN, "Content-Type": "application/json" },
        body: JSON.stringify(body),
      });
      if (!response.ok) {
        let message = `HTTP ${response.status}`;
        try { const data = await response.json(); if (data.error) message = data.error; } catch (_) { /* keep status */ }
        throw new Error(message);
      }
      const blob = await response.blob();
      if (image.dataset.url) URL.revokeObjectURL(image.dataset.url);
      const url = URL.createObjectURL(blob);
      image.dataset.url = url;
      image.src = url;
      log("software snapshot rendered", "ok");
    } catch (error) {
      toast(error.message, "error");
      log(error.message, "error");
    }
  }

  /* ---------------------------------------------------------------- init */
  async function loadScene() {
    try {
      const payload = await api("GET", "/api/scene");
      applyScenePayload(payload);
      setStatus("online", "badge-live");
    } catch (error) {
      setStatus("error", "badge-error");
      toast(error.message, "error");
      log(error.message, "error");
    }
  }

  async function importScene(file) {
    try {
      const text = await file.text();
      const scene = JSON.parse(text);
      const payload = await api("POST", "/api/scene", scene);
      applyScenePayload(payload);
      toast("scene imported", "ok");
    } catch (error) {
      toast(error.message, "error");
      log(error.message, "error");
    }
  }

  async function exportScene() {
    try {
      const response = await fetch("/api/export", {
        headers: { "X-Kinetic-Token": TOKEN },
      });
      if (!response.ok) throw new Error(`HTTP ${response.status}`);
      const blob = await response.blob();
      const url = URL.createObjectURL(blob);
      const anchor = document.createElement("a");
      anchor.href = url;
      anchor.download = `${(state.scene && state.scene.name) || "kinetic-scene"}.json`;
      document.body.appendChild(anchor);
      anchor.click();
      anchor.remove();
      setTimeout(() => URL.revokeObjectURL(url), 2000);
      log("scene exported", "ok");
    } catch (error) {
      toast(error.message, "error");
      log(error.message, "error");
    }
  }

  function bindControls() {
    $("load-demo").addEventListener("click", () => loadDemo($("robot-select").value));
    $("robot-select").addEventListener("change", () => loadDemo($("robot-select").value));
    $("import-scene").addEventListener("click", () => $("scene-file").click());
    $("scene-file").addEventListener("change", (event) => {
      const file = event.target.files && event.target.files[0];
      if (file) importScene(file);
      event.target.value = "";
    });
    $("export-scene").addEventListener("click", exportScene);
    $("reset-home").addEventListener("click", () => {
      if (!state.robot) return;
      state.scene.q = state.robot.home.slice();
      state.viewQ = state.scene.q.slice();
      state.previewQ = null;
      populateJoints();
      state.dirty = true;
      scheduleCheck();
    });
    $("add-box").addEventListener("click", () => addObstacle("box"));
    $("add-sphere").addEventListener("click", () => addObstacle("sphere"));
    $("clear-obstacles").addEventListener("click", () => {
      if (!state.scene) return;
      state.scene.obstacles = [];
      renderObstacles();
      state.dirty = true;
      scheduleCheck();
    });
    $("plan-button").addEventListener("click", startPlan);
    $("snapshot").addEventListener("click", renderSnapshot);
    $("task-reach").addEventListener("click", startReachTask);
    $("cancel-button").addEventListener("click", () => {
      state.jobId = null;
      state.busy = false;
      setBusy(false);
      setStatus("online", "badge-live");
      log("planning result ignored", "warn");
    });
    $("play-button").addEventListener("click", togglePlay);
    $("timeline").addEventListener("input", (event) => {
      if (!state.trajectory) return;
      state.playing = false;
      $("play-button").textContent = "▶";
      setPlayhead((Number(event.target.value) / 1000) * state.trajectory.duration);
    });
    $("goal-joints-tab").addEventListener("click", () => {
      state.goalMode = "joints";
      $("goal-joints-tab").classList.add("active");
      $("goal-pose-tab").classList.remove("active");
      $("goal-joints-view").classList.remove("hidden");
      $("goal-pose-view").classList.add("hidden");
      state.dirty = true;
    });
    $("goal-pose-tab").addEventListener("click", () => {
      state.goalMode = "pose";
      $("goal-pose-tab").classList.add("active");
      $("goal-joints-tab").classList.remove("active");
      $("goal-pose-view").classList.remove("hidden");
      $("goal-joints-view").classList.add("hidden");
      state.dirty = true;
    });
    $("solve-goal").addEventListener("click", solveGoalPose);
    $("set-goal").addEventListener("click", () => {
      state.goalQ = state.scene.q.slice();
      state.goalMode = "joints";
      $("goal-joints-tab").classList.add("active");
      $("goal-pose-tab").classList.remove("active");
      $("goal-joints-view").classList.remove("hidden");
      $("goal-pose-view").classList.add("hidden");
      populateJoints();
      state.dirty = true;
      log("goal set to current configuration");
    });
    $("planner-kind").addEventListener("change", () => {
      $("planner-badge").textContent = $("planner-kind").value.replace("_", " ");
    });
    for (const id of ["goal-x", "goal-y", "goal-z", "goal-roll", "goal-pitch", "goal-yaw"]) {
      $(id).addEventListener("input", () => { state.dirty = true; });
    }
    canvas.addEventListener("pointerdown", (event) => {
      state.dragging = { x: event.clientX, y: event.clientY, yaw: state.camera.yaw, pitch: state.camera.pitch };
      canvas.setPointerCapture(event.pointerId);
    });
    canvas.addEventListener("pointermove", (event) => {
      if (!state.dragging) return;
      state.camera.yaw = state.dragging.yaw - (event.clientX - state.dragging.x) * 0.008;
      state.camera.pitch = Math.max(0.04, Math.min(1.35, state.dragging.pitch + (event.clientY - state.dragging.y) * 0.006));
      state.dirty = true;
    });
    canvas.addEventListener("pointerup", () => { state.dragging = null; });
    canvas.addEventListener("wheel", (event) => {
      event.preventDefault();
      state.camera.dist = Math.max(1.2, Math.min(12, state.camera.dist * Math.exp(event.deltaY * 0.0011)));
      state.dirty = true;
    }, { passive: false });
    window.addEventListener("resize", resizeCanvas);
    document.addEventListener("keydown", (event) => {
      if (event.code === "Space" && event.target === document.body) {
        event.preventDefault();
        togglePlay();
      }
    });
  }

  function connectEvents() {
    if (!window.EventSource) return;
    const source = new EventSource(`/api/events?token=${encodeURIComponent(TOKEN)}`);
    source.addEventListener("open", () => setStatus("online", "badge-live"));
    source.addEventListener("error", () => setStatus("reconnecting", "badge-idle"));
    source.addEventListener("job", (event) => {
      try {
        const data = JSON.parse(event.data);
        log(`job ${data.id} · ${data.state}`, data.state === "failed" ? "error" : "");
        if (data.id === state.jobId && (data.state === "done" || data.state === "failed")) pollJob();
      } catch (_) { /* ignore malformed event */ }
    });
    source.addEventListener("log", (event) => {
      try {
        const data = JSON.parse(event.data);
        log(data.message || String(event.data), data.level || "");
      } catch (_) { /* ignore */ }
    });
    window.addEventListener("beforeunload", () => source.close());
  }

  async function init() {
    bindControls();
    resizeCanvas();
    requestAnimationFrame(drawFrame);
    try {
      const meta = await api("GET", "/api/meta");
      state.meta = meta;
      $("robot-select").innerHTML = "";
      for (const robot of meta.robots) {
        const option = document.createElement("option");
        option.value = robot.name;
        option.textContent = `${robot.name} · ${robot.dof} DOF`;
        $("robot-select").appendChild(option);
      }
    } catch (error) {
      toast(error.message, "error");
    }
    await loadScene();
    connectEvents();
    log("studio ready", "ok");
  }

  window.__kinetic = state;
  init();
})();

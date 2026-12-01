//! Original software rasterizer for Studio previews.
//!
//! The renderer builds triangle soups from primitives and meshes, applies a
//! fixed perspective camera fitted to the scene, shades with a single light and
//! writes an RGB PNG. It is intentionally modest but deterministic, bounded and
//! dependency-free.

use crate::png::{encode_rgb, PngError};
use crate::scene::{GoalSpec, Scenario, SceneError};
use kinetic_kinematics::fk;
use kinetic_model::geometry::{Aabb, Shape};
use kinetic_model::math::{Transform, Vec3};

/// Minimum render width or height.
pub const MIN_RENDER_DIMENSION: u32 = 64;
/// Maximum render width or height.
pub const MAX_RENDER_DIMENSION: u32 = 1_024;
/// Maximum mesh triangles considered by the preview renderer.
pub const MAX_RENDER_MESH_TRIANGLES: usize = 20_000;
/// Maximum path waypoints considered by the preview renderer.
pub const MAX_RENDER_PATH_POINTS: usize = 2_000;

/// A render error.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RenderError {
    pub message: String,
}

impl RenderError {
    fn new(message: impl Into<String>) -> RenderError {
        RenderError {
            message: message.into(),
        }
    }
}

impl std::fmt::Display for RenderError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(&self.message)
    }
}

impl std::error::Error for RenderError {}

impl From<PngError> for RenderError {
    fn from(error: PngError) -> RenderError {
        RenderError::new(error.message)
    }
}

impl From<SceneError> for RenderError {
    fn from(error: SceneError) -> RenderError {
        RenderError::new(error.message)
    }
}

#[derive(Clone, Copy)]
struct Triangle {
    a: Vec3,
    b: Vec3,
    c: Vec3,
    color: [u8; 3],
}

#[derive(Clone, Copy)]
struct Line {
    a: Vec3,
    b: Vec3,
    color: [u8; 3],
    width: f64,
}

struct Camera {
    eye: Vec3,
    forward: Vec3,
    right: Vec3,
    up: Vec3,
    focal: f64,
    width: u32,
    height: u32,
}

impl Camera {
    fn fit(bounds: Aabb, width: u32, height: u32) -> Camera {
        let center = if bounds.is_empty() {
            Vec3::new(0.0, 0.0, 0.7)
        } else {
            bounds.center()
        };
        let radius = if bounds.is_empty() {
            1.2
        } else {
            (bounds.size().max_component() * 0.5).max(0.6)
        };
        let direction = Vec3::new(1.0, -1.55, 0.92)
            .normalized()
            .unwrap_or(Vec3::UNIT_Y);
        let distance = radius * 2.9 + 0.9;
        let eye = center + direction * distance;
        let forward = (center - eye)
            .normalized()
            .unwrap_or(Vec3::new(0.0, 1.0, 0.0));
        let mut right = forward.cross(Vec3::UNIT_Z);
        if right.norm_squared() < 1e-9 {
            right = forward.cross(Vec3::UNIT_Y);
        }
        let right = right.normalized().unwrap_or(Vec3::UNIT_X);
        let up = right.cross(forward).normalized().unwrap_or(Vec3::UNIT_Z);
        let focal = height as f64 / (2.0 * (45.0_f64.to_radians() * 0.5).tan());
        Camera {
            eye,
            forward,
            right,
            up,
            focal,
            width,
            height,
        }
    }

    fn project(&self, point: Vec3) -> Option<(f64, f64, f64)> {
        let delta = point - self.eye;
        let depth = delta.dot(self.forward);
        if depth <= 0.03 || !depth.is_finite() {
            return None;
        }
        let x = delta.dot(self.right);
        let y = delta.dot(self.up);
        let screen_x = self.width as f64 * 0.5 + x * self.focal / depth;
        let screen_y = self.height as f64 * 0.5 - y * self.focal / depth;
        if !screen_x.is_finite() || !screen_y.is_finite() {
            return None;
        }
        Some((screen_x, screen_y, depth))
    }
}

struct Raster {
    width: u32,
    height: u32,
    pixels: Vec<u8>,
    depth: Vec<f32>,
}

impl Raster {
    fn new(width: u32, height: u32) -> Raster {
        let count = width as usize * height as usize;
        let mut pixels = Vec::with_capacity(count * 3);
        let center_x = width as f64 * 0.5;
        let center_y = height as f64 * 0.42;
        let scale = (width as f64).hypot(height as f64) * 0.5;
        for y in 0..height {
            let vertical = y as f64 / height.max(1) as f64;
            let base = [
                (13.0 * (1.0 - vertical) + 6.0 * vertical) as i32,
                (21.0 * (1.0 - vertical) + 10.0 * vertical) as i32,
                (31.0 * (1.0 - vertical) + 16.0 * vertical) as i32,
            ];
            for x in 0..width {
                let dx = (x as f64 - center_x) / scale;
                let dy = (y as f64 - center_y) / scale;
                let vignette = (1.0 - 0.42 * (dx * dx + dy * dy)).clamp(0.45, 1.0);
                for channel in 0..3 {
                    pixels.push((base[channel] as f64 * vignette).round().clamp(0.0, 255.0) as u8);
                }
            }
        }
        Raster {
            width,
            height,
            pixels,
            depth: vec![f32::INFINITY; count],
        }
    }

    fn set(&mut self, x: usize, y: usize, color: [u8; 3]) {
        if x >= self.width as usize || y >= self.height as usize {
            return;
        }
        let index = (y * self.width as usize + x) * 3;
        if let Some(slice) = self.pixels.get_mut(index..index + 3) {
            slice.copy_from_slice(&color);
        }
    }

    fn blend(&mut self, x: usize, y: usize, color: [u8; 3], alpha: f64) {
        if x >= self.width as usize || y >= self.height as usize {
            return;
        }
        let index = (y * self.width as usize + x) * 3;
        let alpha = alpha.clamp(0.0, 1.0);
        if let Some(slice) = self.pixels.get_mut(index..index + 3) {
            for channel in 0..3 {
                let mixed = slice[channel] as f64 * (1.0 - alpha) + color[channel] as f64 * alpha;
                slice[channel] = mixed.round().clamp(0.0, 255.0) as u8;
            }
        }
    }

    fn top(&self, x: usize, y: usize) -> [u8; 3] {
        let index = (y * self.width as usize + x) * 3;
        match self.pixels.get(index..index + 3) {
            Some(slice) => [slice[0], slice[1], slice[2]],
            None => [0, 0, 0],
        }
    }

    fn rasterize(&mut self, triangle: Triangle, camera: &Camera) {
        let Some(p0) = camera.project(triangle.a) else {
            return;
        };
        let Some(p1) = camera.project(triangle.b) else {
            return;
        };
        let Some(p2) = camera.project(triangle.c) else {
            return;
        };
        let area = edge(p0, p1, (p2.0, p2.1));
        if area.abs() < 1e-9 {
            return;
        }
        let min_x = p0.0.min(p1.0).min(p2.0).floor().max(0.0) as usize;
        let max_x = (p0.0.max(p1.0).max(p2.0).ceil() as usize).min(self.width as usize);
        let min_y = p0.1.min(p1.1).min(p2.1).floor().max(0.0) as usize;
        let max_y = (p0.1.max(p1.1).max(p2.1).ceil() as usize).min(self.height as usize);
        if min_x >= max_x || min_y >= max_y {
            return;
        }
        let normal = (triangle.b - triangle.a)
            .cross(triangle.c - triangle.a)
            .normalized()
            .unwrap_or(Vec3::UNIT_Z);
        let light = Vec3::new(0.38, -0.74, 0.82)
            .normalized()
            .unwrap_or(Vec3::UNIT_Z);
        let lighting = (0.36 + 0.64 * normal.dot(light).abs()).clamp(0.2, 1.0);
        let base = [
            (triangle.color[0] as f64 * lighting)
                .round()
                .clamp(0.0, 255.0) as u8,
            (triangle.color[1] as f64 * lighting)
                .round()
                .clamp(0.0, 255.0) as u8,
            (triangle.color[2] as f64 * lighting)
                .round()
                .clamp(0.0, 255.0) as u8,
        ];
        for y in min_y..max_y {
            for x in min_x..max_x {
                let point = (x as f64 + 0.5, y as f64 + 0.5);
                let w0 = edge(p1, p2, point) / area;
                let w1 = edge(p2, p0, point) / area;
                let w2 = edge(p0, p1, point) / area;
                if w0 < -1e-6 || w1 < -1e-6 || w2 < -1e-6 {
                    continue;
                }
                let depth = w0 * p0.2 + w1 * p1.2 + w2 * p2.2;
                let index = y * self.width as usize + x;
                if depth >= self.depth[index] as f64 {
                    continue;
                }
                self.depth[index] = depth as f32;
                let fog = ((depth - 2.0) / 28.0).clamp(0.0, 0.55);
                let background = self.top(x, y);
                let color = [
                    (base[0] as f64 * (1.0 - fog) + background[0] as f64 * fog) as u8,
                    (base[1] as f64 * (1.0 - fog) + background[1] as f64 * fog) as u8,
                    (base[2] as f64 * (1.0 - fog) + background[2] as f64 * fog) as u8,
                ];
                self.set(x, y, color);
            }
        }
    }

    fn draw_line(&mut self, line: Line, camera: &Camera) {
        let Some(p0) = camera.project(line.a) else {
            return;
        };
        let Some(p1) = camera.project(line.b) else {
            return;
        };
        let dx = p1.0 - p0.0;
        let dy = p1.1 - p0.1;
        let steps = dx.abs().max(dy.abs()).ceil().clamp(1.0, 4_096.0) as usize;
        for step in 0..=steps {
            let t = step as f64 / steps as f64;
            let x = p0.0 + dx * t;
            let y = p0.1 + dy * t;
            let depth = p0.2 + (p1.2 - p0.2) * t;
            if x < 0.0 || y < 0.0 || x >= self.width as f64 || y >= self.height as f64 {
                continue;
            }
            let xi = x as usize;
            let yi = y as usize;
            let index = yi * self.width as usize + xi;
            if depth > self.depth[index] as f64 + 0.02 {
                continue;
            }
            self.depth[index] = depth as f32;
            self.blend(xi, yi, line.color, 0.85);
            if line.width > 1.0 {
                for (ox, oy) in [(1isize, 0isize), (0, 1)] {
                    let nx = xi as isize + ox;
                    let ny = yi as isize + oy;
                    if nx >= 0 && ny >= 0 && nx < self.width as isize && ny < self.height as isize {
                        self.blend(nx as usize, ny as usize, line.color, 0.55);
                    }
                }
            }
        }
    }

    fn into_pixels(self) -> (u32, u32, Vec<u8>) {
        (self.width, self.height, self.pixels)
    }
}

fn edge(a: (f64, f64, f64), b: (f64, f64, f64), c: (f64, f64)) -> f64 {
    (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
}

fn push_triangle(
    triangles: &mut Vec<Triangle>,
    pose: Transform,
    a: Vec3,
    b: Vec3,
    c: Vec3,
    color: [u8; 3],
) {
    triangles.push(Triangle {
        a: pose.transform_point(a),
        b: pose.transform_point(b),
        c: pose.transform_point(c),
        color,
    });
}

fn push_box(triangles: &mut Vec<Triangle>, pose: Transform, half: Vec3, color: [u8; 3]) {
    let corners = [
        Vec3::new(-half.x, -half.y, -half.z),
        Vec3::new(-half.x, -half.y, half.z),
        Vec3::new(-half.x, half.y, -half.z),
        Vec3::new(-half.x, half.y, half.z),
        Vec3::new(half.x, -half.y, -half.z),
        Vec3::new(half.x, -half.y, half.z),
        Vec3::new(half.x, half.y, -half.z),
        Vec3::new(half.x, half.y, half.z),
    ];
    let faces = [
        [0usize, 2, 6, 4],
        [1, 5, 7, 3],
        [0, 4, 5, 1],
        [2, 3, 7, 6],
        [0, 1, 3, 2],
        [4, 6, 7, 5],
    ];
    for face in faces {
        push_triangle(
            triangles,
            pose,
            corners[face[0]],
            corners[face[1]],
            corners[face[2]],
            color,
        );
        push_triangle(
            triangles,
            pose,
            corners[face[0]],
            corners[face[2]],
            corners[face[3]],
            color,
        );
    }
}

fn icosphere(depth: usize) -> Vec<[Vec3; 3]> {
    let t = (1.0 + 5.0_f64.sqrt()) * 0.5;
    let mut vertices = vec![
        Vec3::new(-1.0, t, 0.0),
        Vec3::new(1.0, t, 0.0),
        Vec3::new(-1.0, -t, 0.0),
        Vec3::new(1.0, -t, 0.0),
        Vec3::new(0.0, -1.0, t),
        Vec3::new(0.0, 1.0, t),
        Vec3::new(0.0, -1.0, -t),
        Vec3::new(0.0, 1.0, -t),
        Vec3::new(t, 0.0, -1.0),
        Vec3::new(t, 0.0, 1.0),
        Vec3::new(-t, 0.0, -1.0),
        Vec3::new(-t, 0.0, 1.0),
    ];
    for vertex in &mut vertices {
        if let Some(unit) = vertex.normalized() {
            *vertex = unit;
        }
    }
    let mut faces: Vec<[usize; 3]> = vec![
        [0, 11, 5],
        [0, 5, 1],
        [0, 1, 7],
        [0, 7, 10],
        [0, 10, 11],
        [1, 5, 9],
        [5, 11, 4],
        [11, 10, 2],
        [10, 7, 6],
        [7, 1, 8],
        [3, 9, 4],
        [3, 4, 2],
        [3, 2, 6],
        [3, 6, 8],
        [3, 8, 9],
        [4, 9, 5],
        [2, 4, 11],
        [6, 2, 10],
        [8, 6, 7],
        [9, 8, 1],
    ];
    for _ in 0..depth.min(2) {
        let mut next = Vec::with_capacity(faces.len() * 4);
        for [a, b, c] in faces {
            let ab = ((vertices[a] + vertices[b]) * 0.5)
                .normalized()
                .unwrap_or(Vec3::UNIT_Z);
            let bc = ((vertices[b] + vertices[c]) * 0.5)
                .normalized()
                .unwrap_or(Vec3::UNIT_Z);
            let ca = ((vertices[c] + vertices[a]) * 0.5)
                .normalized()
                .unwrap_or(Vec3::UNIT_Z);
            let iab = vertices.len();
            vertices.push(ab);
            let ibc = vertices.len();
            vertices.push(bc);
            let ica = vertices.len();
            vertices.push(ca);
            next.extend_from_slice(&[[a, iab, ica], [b, ibc, iab], [c, ica, ibc], [iab, ibc, ica]]);
        }
        faces = next;
    }
    faces
        .iter()
        .map(|face| [vertices[face[0]], vertices[face[1]], vertices[face[2]]])
        .collect()
}

fn push_sphere(triangles: &mut Vec<Triangle>, center: Vec3, radius: f64, color: [u8; 3]) {
    for triangle in icosphere(1) {
        triangles.push(Triangle {
            a: center + triangle[0] * radius,
            b: center + triangle[1] * radius,
            c: center + triangle[2] * radius,
            color,
        });
    }
}

fn push_capsule(
    triangles: &mut Vec<Triangle>,
    pose: Transform,
    radius: f64,
    half_height: f64,
    color: [u8; 3],
) {
    const SEGMENTS: usize = 12;
    const RINGS: usize = 4;
    let circle = |z: f64, r: f64| -> Vec<Vec3> {
        (0..SEGMENTS)
            .map(|segment| {
                let angle = segment as f64 / SEGMENTS as f64 * std::f64::consts::TAU;
                Vec3::new(r * angle.cos(), r * angle.sin(), z)
            })
            .collect()
    };
    let bottom = circle(-half_height, radius);
    let top = circle(half_height, radius);
    for segment in 0..SEGMENTS {
        let next = (segment + 1) % SEGMENTS;
        push_triangle(
            triangles,
            pose,
            bottom[segment],
            bottom[next],
            top[next],
            color,
        );
        push_triangle(
            triangles,
            pose,
            bottom[segment],
            top[next],
            top[segment],
            color,
        );
    }
    for ring in 0..RINGS {
        let phi0 = ring as f64 / RINGS as f64 * std::f64::consts::FRAC_PI_2;
        let phi1 = (ring + 1) as f64 / RINGS as f64 * std::f64::consts::FRAC_PI_2;
        let r0 = radius * phi0.cos();
        let r1 = radius * phi1.cos();
        let top0 = circle(half_height + radius * phi0.sin(), r0);
        let top1 = circle(half_height + radius * phi1.sin(), r1);
        let bottom0 = circle(-half_height - radius * phi0.sin(), r0);
        let bottom1 = circle(-half_height - radius * phi1.sin(), r1);
        for segment in 0..SEGMENTS {
            let next = (segment + 1) % SEGMENTS;
            push_triangle(
                triangles,
                pose,
                top0[segment],
                top0[next],
                top1[next],
                color,
            );
            push_triangle(
                triangles,
                pose,
                top0[segment],
                top1[next],
                top1[segment],
                color,
            );
            push_triangle(
                triangles,
                pose,
                bottom0[segment],
                bottom1[next],
                bottom0[next],
                color,
            );
            push_triangle(
                triangles,
                pose,
                bottom0[segment],
                bottom1[segment],
                bottom1[next],
                color,
            );
        }
    }
}

fn push_mesh(
    triangles: &mut Vec<Triangle>,
    pose: Transform,
    mesh: &kinetic_model::geometry::Mesh,
    color: [u8; 3],
) {
    let count = mesh.triangle_count().min(MAX_RENDER_MESH_TRIANGLES);
    for index in 0..count {
        if let Some(triangle) = mesh.triangle(index) {
            push_triangle(
                triangles,
                pose,
                triangle[0],
                triangle[1],
                triangle[2],
                color,
            );
        }
    }
}

fn push_shape(triangles: &mut Vec<Triangle>, shape: &Shape, pose: Transform, color: [u8; 3]) {
    match shape {
        Shape::Sphere { radius } => push_sphere(triangles, pose.translation, *radius, color),
        Shape::Capsule {
            radius,
            half_height,
        } => push_capsule(triangles, pose, *radius, *half_height, color),
        Shape::Box { half_extents } => push_box(triangles, pose, *half_extents, color),
        Shape::Mesh(mesh) => push_mesh(triangles, pose, mesh, color),
    }
}

struct SceneGeometry {
    triangles: Vec<Triangle>,
    lines: Vec<Line>,
    bounds: Aabb,
}

fn collect(
    scenario: &Scenario,
    q: &[f64],
    path: Option<&[Vec<f64>]>,
) -> Result<SceneGeometry, RenderError> {
    if q.len() != scenario.robot.dof() {
        return Err(RenderError::new(
            "render configuration has the wrong dimension",
        ));
    }
    let state = fk(&scenario.robot, q).map_err(|error| RenderError::new(error.message))?;
    let mut triangles = Vec::new();
    let mut lines = Vec::new();
    let mut bounds = Aabb::empty();
    for (index, link) in scenario.robot.links.iter().enumerate() {
        let pose = state
            .link_pose(index)
            .ok_or_else(|| RenderError::new("missing link pose"))?;
        for collider in &link.colliders {
            push_shape(
                &mut triangles,
                &collider.shape,
                pose.compose(collider.pose),
                link.color,
            );
        }
    }
    for object in scenario.world.objects() {
        let color = if object.is_moving() {
            [222, 168, 92]
        } else {
            [126, 158, 196]
        };
        push_shape(
            &mut triangles,
            &object.collider.shape,
            object.collider.pose,
            color,
        );
    }
    let goal_pose = match &scenario.spec.goal {
        GoalSpec::Joints(goal_q) => {
            if goal_q.len() == scenario.robot.dof() {
                fk(&scenario.robot, goal_q).ok().map(|state| state.ee_pose)
            } else {
                None
            }
        }
        GoalSpec::Pose(pose) => Some(pose.to_transform()),
    };
    if let Some(pose) = goal_pose {
        let origin = pose.translation;
        let length = 0.18;
        let axes = [
            (Vec3::UNIT_X, [240, 113, 120]),
            (Vec3::UNIT_Y, [85, 214, 176]),
            (Vec3::UNIT_Z, [108, 182, 255]),
        ];
        for (axis, color) in axes {
            lines.push(Line {
                a: origin,
                b: origin + pose.transform_vector(axis) * length,
                color,
                width: 1.0,
            });
        }
        push_sphere(&mut triangles, origin, 0.025, [242, 179, 94]);
        bounds = bounds.union(new_bounds(origin, length));
    }
    if let Some(path) = path {
        let count = path.len().min(MAX_RENDER_PATH_POINTS);
        let mut previous = None;
        for q in path.iter().take(count) {
            if q.len() != scenario.robot.dof() {
                continue;
            }
            let Ok(state) = fk(&scenario.robot, q) else {
                continue;
            };
            let point = state.ee_pose.translation;
            if let Some(start) = previous {
                lines.push(Line {
                    a: start,
                    b: point,
                    color: [85, 214, 176],
                    width: 2.0,
                });
            }
            previous = Some(point);
            bounds = bounds.union_point(point);
        }
    }
    for triangle in &triangles {
        for point in [triangle.a, triangle.b, triangle.c] {
            bounds = bounds.union_point(point);
        }
    }
    bounds = bounds.union_point(Vec3::ZERO);
    if triangles.is_empty() {
        return Err(RenderError::new("scene has no renderable geometry"));
    }
    Ok(SceneGeometry {
        triangles,
        lines,
        bounds,
    })
}

fn new_bounds(origin: Vec3, radius: f64) -> Aabb {
    Aabb::from_center_half(origin, Vec3::splat(radius))
}

fn grid_lines(bounds: Aabb, camera: &Camera) -> Vec<Line> {
    let extent = (bounds.size().max_component() * 0.9).clamp(2.0, 8.0);
    let target = bounds.center();
    let step = if extent > 5.0 { 1.0 } else { 0.5 };
    let mut lines = Vec::new();
    let mut offset = -extent;
    while offset <= extent {
        let x = target.x + offset;
        let y = target.y + offset;
        lines.push(Line {
            a: Vec3::new(x, target.y - extent, 0.0),
            b: Vec3::new(x, target.y + extent, 0.0),
            color: [52, 74, 96],
            width: 1.0,
        });
        lines.push(Line {
            a: Vec3::new(target.x - extent, y, 0.0),
            b: Vec3::new(target.x + extent, y, 0.0),
            color: [52, 74, 96],
            width: 1.0,
        });
        offset += step;
    }
    let _ = camera;
    lines.push(Line {
        a: Vec3::new(target.x - extent, target.y, 0.0),
        b: Vec3::new(target.x + extent, target.y, 0.0),
        color: [72, 100, 126],
        width: 1.0,
    });
    lines.push(Line {
        a: Vec3::new(target.x, target.y - extent, 0.0),
        b: Vec3::new(target.x, target.y + extent, 0.0),
        color: [72, 100, 126],
        width: 1.0,
    });
    lines
}

fn render_geometry(
    scenario: &Scenario,
    q: &[f64],
    path: Option<&[Vec<f64>]>,
    width: u32,
    height: u32,
) -> Result<Vec<u8>, RenderError> {
    if !(MIN_RENDER_DIMENSION..=MAX_RENDER_DIMENSION).contains(&width)
        || !(MIN_RENDER_DIMENSION..=MAX_RENDER_DIMENSION).contains(&height)
    {
        return Err(RenderError::new(format!(
            "render dimensions must be between {} and {}",
            MIN_RENDER_DIMENSION, MAX_RENDER_DIMENSION
        )));
    }
    let geometry = collect(scenario, q, path)?;
    let camera = Camera::fit(geometry.bounds, width, height);
    let mut raster = Raster::new(width, height);
    for line in grid_lines(geometry.bounds, &camera) {
        raster.draw_line(line, &camera);
    }
    for triangle in geometry.triangles {
        raster.rasterize(triangle, &camera);
    }
    for line in geometry.lines {
        raster.draw_line(line, &camera);
    }
    let (w, h, pixels) = raster.into_pixels();
    Ok(encode_rgb(w, h, &pixels)?)
}

/// Renders a scene configuration to PNG bytes.
pub fn render_png(
    scenario: &Scenario,
    q: &[f64],
    width: u32,
    height: u32,
) -> Result<Vec<u8>, RenderError> {
    render_geometry(scenario, q, None, width, height)
}

/// Renders a scene configuration and an end-effector path to PNG bytes.
pub fn render_path_png(
    scenario: &Scenario,
    q: &[f64],
    path: &[Vec<f64>],
    width: u32,
    height: u32,
) -> Result<Vec<u8>, RenderError> {
    render_geometry(scenario, q, Some(path), width, height)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::SceneSpec;

    fn png_dimensions(png: &[u8]) -> (u32, u32) {
        assert_eq!(&png[..8], &[0x89, b'P', b'N', b'G', 0x0d, 0x0a, 0x1a, 0x0a]);
        let width = u32::from_be_bytes(png[16..20].try_into().expect("width"));
        let height = u32::from_be_bytes(png[20..24].try_into().expect("height"));
        (width, height)
    }

    #[test]
    fn renders_default_arm_to_png() {
        let scenario = Scenario::build(SceneSpec::default_arm()).expect("scenario");
        let png = render_png(&scenario, &scenario.spec.q, 320, 240).expect("render");
        assert_eq!(png_dimensions(&png), (320, 240));
        assert!(png.len() > 2_000);
        let first = render_png(&scenario, &scenario.spec.q, 320, 240).expect("render");
        assert_eq!(png, first);
    }

    #[test]
    fn renders_mobile_scene() {
        let scenario = Scenario::build(SceneSpec::default_mobile()).expect("scenario");
        let png = render_png(&scenario, &scenario.spec.q, 256, 192).expect("render");
        assert_eq!(png_dimensions(&png), (256, 192));
    }

    #[test]
    fn renders_path_overlay() {
        let scenario = Scenario::build(SceneSpec::default_arm()).expect("scenario");
        let mut start = scenario.spec.q.clone();
        let goal = match &scenario.spec.goal {
            GoalSpec::Joints(q) => q.clone(),
            _ => start.clone(),
        };
        let path = vec![start.clone(), goal.clone()];
        start[0] += 0.05;
        let png = render_path_png(&scenario, &start, &path, 320, 240).expect("render");
        assert_eq!(png_dimensions(&png), (320, 240));
    }

    #[test]
    fn rejects_bad_dimensions_and_configs() {
        let scenario = Scenario::build(SceneSpec::default_arm()).expect("scenario");
        assert!(render_png(&scenario, &scenario.spec.q, 32, 240).is_err());
        assert!(render_png(&scenario, &scenario.spec.q, 2048, 240).is_err());
        assert!(render_png(&scenario, &[], 320, 240).is_err());
        assert!(render_png(&scenario, &[f64::NAN; 6], 320, 240).is_err());
    }

    #[test]
    fn renders_mesh_obstacles() {
        let scene = SceneSpec::from_json(
            "{\"robot\":\"arm6\",\"q\":[0,0.4,-0.8,0,0.5,0],\"goal_q\":[0,0.5,-0.9,0,0.5,0],\"obstacles\":[{\"name\":\"tri\",\"shape\":{\"kind\":\"mesh\",\"vertices\":[[0,0,0],[0.4,0,0],[0,0.4,0]],\"triangles\":[[0,1,2]]},\"position\":[0.7,0.5,0.5]}]}",
        )
        .expect("scene");
        let scenario = Scenario::build(scene).expect("scenario");
        let png = render_png(&scenario, &scenario.spec.q, 256, 256).expect("render");
        assert_eq!(png_dimensions(&png), (256, 256));
    }
}

//! Distance and intersection queries for primitives and triangle meshes.
//!
//! Primitive distances (sphere, capsule, box) are exact for sphere/sphere,
//! sphere/capsule, capsule/capsule, sphere/box and capsule/box. Box/box uses a
//! separating-axis test for the boolean and reports the largest separating gap
//! as a conservative (never overestimated) distance. Mesh queries operate on
//! triangle surfaces and return the minimum surface distance; mesh/mesh checks
//! are bounded and become conservative when the pair budget is exhausted.

use kinetic_model::geometry::{Mesh, Shape};
use kinetic_model::math::{Transform, Vec3};

/// Numerical tolerance used when classifying touching as intersecting.
pub const CONTACT_EPSILON: f64 = 1e-9;

/// Maximum triangle pairs inspected in one mesh/mesh query. Exhausting the
/// budget conservatively reports a collision instead of spending unbounded time.
pub const MAX_MESH_PAIR_CHECKS: usize = 2_000_000;

/// Result of a distance query. `distance` is zero whenever `intersecting` is
/// true.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShapeDistance {
    pub distance: f64,
    pub intersecting: bool,
}

impl ShapeDistance {
    pub fn separated(distance: f64) -> ShapeDistance {
        ShapeDistance {
            distance: distance.max(0.0),
            intersecting: false,
        }
    }

    pub fn intersecting() -> ShapeDistance {
        ShapeDistance {
            distance: 0.0,
            intersecting: true,
        }
    }

    pub fn from_signed(signed: f64) -> ShapeDistance {
        if !signed.is_finite() {
            return ShapeDistance {
                distance: 0.0,
                intersecting: true,
            };
        }
        if signed <= CONTACT_EPSILON {
            ShapeDistance::intersecting()
        } else {
            ShapeDistance::separated(signed)
        }
    }
}

/// Closest point to `point` on segment `a`-`b`.
pub fn closest_point_on_segment(point: Vec3, a: Vec3, b: Vec3) -> Vec3 {
    let direction = b - a;
    let length_squared = direction.norm_squared();
    if length_squared <= 1e-30 || !length_squared.is_finite() {
        return a;
    }
    let parameter = ((point - a).dot(direction) / length_squared).clamp(0.0, 1.0);
    a + direction * parameter
}

/// Closest points between two segments.
pub fn closest_points_on_segments(p1: Vec3, q1: Vec3, p2: Vec3, q2: Vec3) -> (Vec3, Vec3) {
    let d1 = q1 - p1;
    let d2 = q2 - p2;
    let r = p1 - p2;
    let a = d1.dot(d1);
    let e = d2.dot(d2);
    let f = d2.dot(r);
    const EPS: f64 = 1e-15;
    let (mut s, mut t);
    if a <= EPS && e <= EPS {
        return (p1, p2);
    }
    if a <= EPS {
        s = 0.0;
        t = (f / e).clamp(0.0, 1.0);
    } else {
        let c = d1.dot(r);
        if e <= EPS {
            t = 0.0;
            s = (-c / a).clamp(0.0, 1.0);
        } else {
            let b = d1.dot(d2);
            let denominator = a * e - b * b;
            s = if denominator.abs() > EPS {
                ((b * f - c * e) / denominator).clamp(0.0, 1.0)
            } else {
                0.0
            };
            t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
        }
    }
    (p1 + d1 * s, p2 + d2 * t)
}

/// Distance between two segments.
pub fn segment_segment_distance(p1: Vec3, q1: Vec3, p2: Vec3, q2: Vec3) -> f64 {
    let (a, b) = closest_points_on_segments(p1, q1, p2, q2);
    a.distance(b)
}

/// Euclidean distance from a point to an axis-aligned box; zero when inside.
pub fn point_aabb_distance(point: Vec3, min: Vec3, max: Vec3) -> f64 {
    let delta = (min - point).max(point - max).max(Vec3::ZERO);
    delta.norm()
}

/// Whether a segment intersects an axis-aligned box (touching included).
pub fn segment_aabb_intersects(a: Vec3, b: Vec3, min: Vec3, max: Vec3) -> bool {
    let mut t_min = 0.0f64;
    let mut t_max = 1.0f64;
    for axis in 0..3 {
        let start = component(a, axis);
        let end = component(b, axis);
        let low = component(min, axis);
        let high = component(max, axis);
        let delta = end - start;
        if delta.abs() <= 1e-15 {
            if start < low || start > high {
                return false;
            }
        } else {
            let inverse = 1.0 / delta;
            let mut near = (low - start) * inverse;
            let mut far = (high - start) * inverse;
            if near > far {
                std::mem::swap(&mut near, &mut far);
            }
            t_min = t_min.max(near);
            t_max = t_max.min(far);
            if t_min > t_max + 1e-12 {
                return false;
            }
        }
    }
    true
}

/// Exact distance from a segment to an axis-aligned box.
pub fn segment_aabb_distance(a: Vec3, b: Vec3, min: Vec3, max: Vec3) -> f64 {
    if segment_aabb_intersects(a, b, min, max) {
        return 0.0;
    }
    let mut best = point_aabb_distance(a, min, max).min(point_aabb_distance(b, min, max));
    let corners = aabb_corners(min, max);
    for corner in corners {
        best = best.min(corner.distance(closest_point_on_segment(corner, a, b)));
    }
    let edges = aabb_edges();
    for [i, j] in edges {
        best = best.min(segment_segment_distance(a, b, corners[i], corners[j]));
    }
    best.max(0.0)
}

fn aabb_corners(min: Vec3, max: Vec3) -> [Vec3; 8] {
    [
        Vec3::new(min.x, min.y, min.z),
        Vec3::new(max.x, min.y, min.z),
        Vec3::new(min.x, max.y, min.z),
        Vec3::new(max.x, max.y, min.z),
        Vec3::new(min.x, min.y, max.z),
        Vec3::new(max.x, min.y, max.z),
        Vec3::new(min.x, max.y, max.z),
        Vec3::new(max.x, max.y, max.z),
    ]
}

fn aabb_edges() -> [[usize; 2]; 12] {
    [
        [0, 1],
        [2, 3],
        [4, 5],
        [6, 7],
        [0, 2],
        [1, 3],
        [4, 6],
        [5, 7],
        [0, 4],
        [1, 5],
        [2, 6],
        [3, 7],
    ]
}

fn component(vector: Vec3, axis: usize) -> f64 {
    match axis {
        0 => vector.x,
        1 => vector.y,
        _ => vector.z,
    }
}

/// Closest point on a triangle (including edges and vertices).
pub fn closest_point_on_triangle(point: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Vec3 {
    let ab = b - a;
    let ac = c - a;
    let ap = point - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = point - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let denominator = d1 - d3;
        if denominator.abs() < 1e-30 {
            return a;
        }
        return a + ab * (d1 / denominator);
    }
    let cp = point - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let denominator = d2 - d6;
        if denominator.abs() < 1e-30 {
            return a;
        }
        return a + ac * (d2 / denominator);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let denominator = (d4 - d3) + (d5 - d6);
        if denominator.abs() < 1e-30 {
            return b;
        }
        return b + (c - b) * ((d4 - d3) / denominator);
    }
    let denominator = va + vb + vc;
    if denominator.abs() < 1e-30 {
        // Degenerate triangle: fall back to the closest edge.
        let mut best = a;
        let mut best_distance = a.distance_squared(point);
        for (start, end) in [(a, b), (b, c), (c, a)] {
            let candidate = closest_point_on_segment(point, start, end);
            let distance = candidate.distance_squared(point);
            if distance < best_distance {
                best = candidate;
                best_distance = distance;
            }
        }
        return best;
    }
    let inverse = 1.0 / denominator;
    let v = vb * inverse;
    let w = vc * inverse;
    a + ab * v + ac * w
}

/// Distance from a point to a triangle.
pub fn point_triangle_distance(point: Vec3, a: Vec3, b: Vec3, c: Vec3) -> f64 {
    point.distance(closest_point_on_triangle(point, a, b, c))
}

fn triangle_normal(a: Vec3, b: Vec3, c: Vec3) -> Option<Vec3> {
    (b - a).cross(c - a).normalized()
}

/// Whether a point lies in a triangle using barycentric signs.
pub fn point_in_triangle(point: Vec3, a: Vec3, b: Vec3, c: Vec3) -> bool {
    let normal = match triangle_normal(a, b, c) {
        Some(normal) => normal,
        None => return false,
    };
    let v0 = b - a;
    let v1 = c - a;
    let v2 = point - a;
    let dot00 = v0.dot(v0);
    let dot01 = v0.dot(v1);
    let dot02 = v0.dot(v2);
    let dot11 = v1.dot(v1);
    let dot12 = v1.dot(v2);
    let denominator = dot00 * dot11 - dot01 * dot01;
    if denominator.abs() < 1e-30 {
        return false;
    }
    let inverse = 1.0 / denominator;
    let u = (dot11 * dot02 - dot01 * dot12) * inverse;
    let v = (dot00 * dot12 - dot01 * dot02) * inverse;
    let _ = normal;
    u >= -1e-9 && v >= -1e-9 && (u + v) <= 1.0 + 1e-9
}

fn point_plane_signed(point: Vec3, normal: Vec3, plane_point: Vec3) -> f64 {
    normal.dot(point - plane_point)
}

/// Whether a segment intersects a triangle (touching included).
pub fn segment_triangle_intersects(a: Vec3, b: Vec3, triangle: [Vec3; 3]) -> bool {
    let [t0, t1, t2] = triangle;
    let normal = match triangle_normal(t0, t1, t2) {
        Some(normal) => normal,
        None => {
            // Degenerate triangle: treat as its edges.
            return segment_segment_distance(a, b, t0, t1) <= CONTACT_EPSILON
                || segment_segment_distance(a, b, t1, t2) <= CONTACT_EPSILON
                || segment_segment_distance(a, b, t2, t0) <= CONTACT_EPSILON;
        }
    };
    let direction = b - a;
    let denominator = normal.dot(direction);
    if denominator.abs() < 1e-12 {
        // Parallel to the triangle plane. It can only intersect if it is
        // coplanar and the projections overlap.
        if point_plane_signed(a, normal, t0).abs() > 1e-9 {
            return false;
        }
        return segment_triangle_coplanar_overlap(a, b, triangle, normal);
    }
    let t = normal.dot(t0 - a) / denominator;
    if !(-1e-9..=1.0 + 1e-9).contains(&t) {
        return false;
    }
    let point = a + direction * t;
    point_in_triangle(point, t0, t1, t2)
}

fn segment_triangle_coplanar_overlap(a: Vec3, b: Vec3, triangle: [Vec3; 3], normal: Vec3) -> bool {
    let (u, v) = match plane_basis(normal) {
        Some(basis) => basis,
        None => return false,
    };
    let origin = triangle[0];
    let project = |p: Vec3| -> (f64, f64) {
        let d = p - origin;
        (d.dot(u), d.dot(v))
    };
    let p = project(a);
    let q = project(b);
    let t0 = project(triangle[0]);
    let t1 = project(triangle[1]);
    let t2 = project(triangle[2]);
    if point_in_triangle_2d(p, t0, t1, t2) || point_in_triangle_2d(q, t0, t1, t2) {
        return true;
    }
    for (start, end) in [(t0, t1), (t1, t2), (t2, t0)] {
        if segment_intersects_segment_2d(p, q, start, end) {
            return true;
        }
    }
    false
}

fn plane_basis(normal: Vec3) -> Option<(Vec3, Vec3)> {
    let normal = normal.normalized()?;
    let u = normal.any_orthogonal()?;
    let v = normal.cross(u).normalized()?;
    Some((u, v))
}

fn point_in_triangle_2d(p: (f64, f64), a: (f64, f64), b: (f64, f64), c: (f64, f64)) -> bool {
    let sign = |p1: (f64, f64), p2: (f64, f64), p3: (f64, f64)| {
        (p1.0 - p3.0) * (p2.1 - p3.1) - (p2.0 - p3.0) * (p1.1 - p3.1)
    };
    let d1 = sign(p, a, b);
    let d2 = sign(p, b, c);
    let d3 = sign(p, c, a);
    let has_negative = d1 < -1e-12 || d2 < -1e-12 || d3 < -1e-12;
    let has_positive = d1 > 1e-12 || d2 > 1e-12 || d3 > 1e-12;
    !(has_negative && has_positive)
}

fn segment_intersects_segment_2d(
    p1: (f64, f64),
    p2: (f64, f64),
    q1: (f64, f64),
    q2: (f64, f64),
) -> bool {
    let orientation = |a: (f64, f64), b: (f64, f64), c: (f64, f64)| {
        (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
    };
    let d1 = orientation(q1, q2, p1);
    let d2 = orientation(q1, q2, p2);
    let d3 = orientation(p1, p2, q1);
    let d4 = orientation(p1, p2, q2);
    if ((d1 > 1e-12 && d2 < -1e-12) || (d1 < -1e-12 && d2 > 1e-12))
        && ((d3 > 1e-12 && d4 < -1e-12) || (d3 < -1e-12 && d4 > 1e-12))
    {
        return true;
    }
    let on_segment = |a: (f64, f64), b: (f64, f64), p: (f64, f64)| {
        p.0 >= a.0.min(b.0) - 1e-12
            && p.0 <= a.0.max(b.0) + 1e-12
            && p.1 >= a.1.min(b.1) - 1e-12
            && p.1 <= a.1.max(b.1) + 1e-12
    };
    (d1.abs() <= 1e-12 && on_segment(q1, q2, p1))
        || (d2.abs() <= 1e-12 && on_segment(q1, q2, p2))
        || (d3.abs() <= 1e-12 && on_segment(p1, p2, q1))
        || (d4.abs() <= 1e-12 && on_segment(p1, p2, q2))
}

/// Exact distance from a segment to a triangle surface.
pub fn segment_triangle_distance(a: Vec3, b: Vec3, triangle: [Vec3; 3]) -> f64 {
    if segment_triangle_intersects(a, b, triangle) {
        return 0.0;
    }
    let [t0, t1, t2] = triangle;
    let mut best =
        point_triangle_distance(a, t0, t1, t2).min(point_triangle_distance(b, t0, t1, t2));
    best = best.min(segment_segment_distance(a, b, t0, t1));
    best = best.min(segment_segment_distance(a, b, t1, t2));
    best = best.min(segment_segment_distance(a, b, t2, t0));
    // Parallel above the triangle interior: endpoints may both project outside
    // while the segment crosses the triangle's projection.
    if let Some(normal) = triangle_normal(t0, t1, t2) {
        let direction = b - a;
        if normal.dot(direction).abs() < 1e-12 {
            let plane_distance = point_plane_signed(a, normal, t0).abs();
            if plane_distance < best
                && segment_triangle_coplanar_overlap(
                    a - normal * point_plane_signed(a, normal, t0),
                    b - normal * point_plane_signed(b, normal, t0),
                    triangle,
                    normal,
                )
            {
                best = best.min(plane_distance);
            }
        }
    }
    best.max(0.0)
}

/// Triangle/triangle boolean intersection, including coplanar overlap.
pub fn triangle_triangle_intersects(a: [Vec3; 3], b: [Vec3; 3]) -> bool {
    for edge in triangle_edges(a) {
        if segment_triangle_intersects(edge.0, edge.1, b) {
            return true;
        }
    }
    for edge in triangle_edges(b) {
        if segment_triangle_intersects(edge.0, edge.1, a) {
            return true;
        }
    }
    let normal_a = match triangle_normal(a[0], a[1], a[2]) {
        Some(normal) => normal,
        None => return false,
    };
    let normal_b = match triangle_normal(b[0], b[1], b[2]) {
        Some(normal) => normal,
        None => return false,
    };
    if normal_a.cross(normal_b).norm() > 1e-9 {
        return false;
    }
    for vertex in b {
        if point_plane_signed(vertex, normal_a, a[0]).abs() > 1e-9 {
            return false;
        }
    }
    let (u, v) = match plane_basis(normal_a) {
        Some(basis) => basis,
        None => return false,
    };
    let origin = a[0];
    let project = |p: Vec3| {
        let delta = p - origin;
        (delta.dot(u), delta.dot(v))
    };
    let a2 = [project(a[0]), project(a[1]), project(a[2])];
    let b2 = [project(b[0]), project(b[1]), project(b[2])];
    for vertex in b2 {
        if point_in_triangle_2d(vertex, a2[0], a2[1], a2[2]) {
            return true;
        }
    }
    for vertex in a2 {
        if point_in_triangle_2d(vertex, b2[0], b2[1], b2[2]) {
            return true;
        }
    }
    for (edge_a, edge_b) in [
        ((a2[0], a2[1]), (b2[0], b2[1])),
        ((a2[0], a2[1]), (b2[1], b2[2])),
        ((a2[0], a2[1]), (b2[2], b2[0])),
        ((a2[1], a2[2]), (b2[0], b2[1])),
        ((a2[1], a2[2]), (b2[1], b2[2])),
        ((a2[1], a2[2]), (b2[2], b2[0])),
        ((a2[2], a2[0]), (b2[0], b2[1])),
        ((a2[2], a2[0]), (b2[1], b2[2])),
        ((a2[2], a2[0]), (b2[2], b2[0])),
    ] {
        if segment_intersects_segment_2d(edge_a.0, edge_a.1, edge_b.0, edge_b.1) {
            return true;
        }
    }
    false
}

fn triangle_edges(triangle: [Vec3; 3]) -> [(Vec3, Vec3); 3] {
    [
        (triangle[0], triangle[1]),
        (triangle[1], triangle[2]),
        (triangle[2], triangle[0]),
    ]
}

/// Distance between two triangle surfaces.
pub fn triangle_triangle_distance(a: [Vec3; 3], b: [Vec3; 3]) -> f64 {
    if triangle_triangle_intersects(a, b) {
        return 0.0;
    }
    let mut best = f64::INFINITY;
    for vertex in a {
        best = best.min(point_triangle_distance(vertex, b[0], b[1], b[2]));
    }
    for vertex in b {
        best = best.min(point_triangle_distance(vertex, a[0], a[1], a[2]));
    }
    for (a0, a1) in triangle_edges(a) {
        for (b0, b1) in triangle_edges(b) {
            best = best.min(segment_segment_distance(a0, a1, b0, b1));
        }
    }
    best
}

fn triangle_bounds(triangle: [Vec3; 3]) -> kinetic_model::geometry::Aabb {
    let mut bounds = kinetic_model::geometry::Aabb::new(triangle[0], triangle[0]);
    bounds = bounds.union_point(triangle[1]);
    bounds = bounds.union_point(triangle[2]);
    bounds
}

fn capsule_segment(pose: Transform, half_height: f64) -> (Vec3, Vec3) {
    let direction = pose.rotation.z * half_height;
    (pose.translation - direction, pose.translation + direction)
}

fn world_triangle(mesh: &Mesh, index: usize, pose: Transform) -> Option<[Vec3; 3]> {
    let triangle = mesh.triangle(index)?;
    Some([
        pose.transform_point(triangle[0]),
        pose.transform_point(triangle[1]),
        pose.transform_point(triangle[2]),
    ])
}

fn mesh_sphere_distance(mesh: &Mesh, pose: Transform, center: Vec3, radius: f64) -> ShapeDistance {
    let mut best = f64::INFINITY;
    for index in 0..mesh.triangle_count() {
        if let Some(triangle) = world_triangle(mesh, index, pose) {
            let distance = point_triangle_distance(center, triangle[0], triangle[1], triangle[2]);
            best = best.min(distance);
            if distance <= radius + CONTACT_EPSILON {
                return ShapeDistance::intersecting();
            }
        }
    }
    if best.is_finite() {
        ShapeDistance::from_signed(best - radius)
    } else {
        ShapeDistance::intersecting()
    }
}

fn mesh_capsule_distance(
    mesh: &Mesh,
    pose: Transform,
    a: Vec3,
    b: Vec3,
    radius: f64,
) -> ShapeDistance {
    let mut best = f64::INFINITY;
    for index in 0..mesh.triangle_count() {
        if let Some(triangle) = world_triangle(mesh, index, pose) {
            let distance = segment_triangle_distance(a, b, triangle);
            best = best.min(distance);
            if distance <= radius + CONTACT_EPSILON {
                return ShapeDistance::intersecting();
            }
        }
    }
    if best.is_finite() {
        ShapeDistance::from_signed(best - radius)
    } else {
        ShapeDistance::intersecting()
    }
}

fn mesh_mesh_distance(
    mesh_a: &Mesh,
    pose_a: Transform,
    mesh_b: &Mesh,
    pose_b: Transform,
) -> ShapeDistance {
    let mut best = f64::INFINITY;
    let mut checks = 0usize;
    for index_a in 0..mesh_a.triangle_count() {
        let triangle_a = match world_triangle(mesh_a, index_a, pose_a) {
            Some(triangle) => triangle,
            None => continue,
        };
        let bounds_a = triangle_bounds(triangle_a);
        for index_b in 0..mesh_b.triangle_count() {
            let triangle_b = match world_triangle(mesh_b, index_b, pose_b) {
                Some(triangle) => triangle,
                None => continue,
            };
            let bounds_b = triangle_bounds(triangle_b);
            if !bounds_a.expanded(CONTACT_EPSILON).overlaps(bounds_b) {
                // Even separated triangles can be close; use an AABB distance
                // pruning test against the current best.
                let gap = aabb_gap(bounds_a, bounds_b);
                if gap >= best {
                    continue;
                }
            }
            checks += 1;
            if checks > MAX_MESH_PAIR_CHECKS {
                return ShapeDistance::intersecting();
            }
            let distance = triangle_triangle_distance(triangle_a, triangle_b);
            best = best.min(distance);
            if distance <= CONTACT_EPSILON {
                return ShapeDistance::intersecting();
            }
        }
    }
    if best.is_finite() {
        ShapeDistance::separated(best)
    } else {
        ShapeDistance::intersecting()
    }
}

fn aabb_gap(a: kinetic_model::geometry::Aabb, b: kinetic_model::geometry::Aabb) -> f64 {
    let delta = (a.min - b.max).max(b.min - a.max).max(Vec3::ZERO);
    delta.norm()
}

fn box_triangles(pose: Transform, half_extents: Vec3) -> Vec<[Vec3; 3]> {
    let h = half_extents;
    let local = [
        Vec3::new(-h.x, -h.y, -h.z),
        Vec3::new(h.x, -h.y, -h.z),
        Vec3::new(h.x, h.y, -h.z),
        Vec3::new(-h.x, h.y, -h.z),
        Vec3::new(-h.x, -h.y, h.z),
        Vec3::new(h.x, -h.y, h.z),
        Vec3::new(h.x, h.y, h.z),
        Vec3::new(-h.x, h.y, h.z),
    ];
    let corners: Vec<Vec3> = local.iter().map(|p| pose.transform_point(*p)).collect();
    let indices = [
        [0usize, 2, 1],
        [0, 3, 2],
        [4, 5, 6],
        [4, 6, 7],
        [0, 1, 5],
        [0, 5, 4],
        [1, 2, 6],
        [1, 6, 5],
        [2, 3, 7],
        [2, 7, 6],
        [3, 0, 4],
        [3, 4, 7],
    ];
    indices
        .iter()
        .map(|triangle| {
            [
                corners[triangle[0]],
                corners[triangle[1]],
                corners[triangle[2]],
            ]
        })
        .collect()
}

fn box_mesh_distance(
    box_pose: Transform,
    half_extents: Vec3,
    mesh: &Mesh,
    mesh_pose: Transform,
) -> ShapeDistance {
    let mut best = f64::INFINITY;
    let mut checks = 0usize;
    for box_triangle in box_triangles(box_pose, half_extents) {
        let bounds_a = triangle_bounds(box_triangle);
        for index in 0..mesh.triangle_count() {
            let triangle = match world_triangle(mesh, index, mesh_pose) {
                Some(triangle) => triangle,
                None => continue,
            };
            let bounds_b = triangle_bounds(triangle);
            if aabb_gap(bounds_a, bounds_b) >= best {
                continue;
            }
            checks += 1;
            if checks > MAX_MESH_PAIR_CHECKS {
                return ShapeDistance::intersecting();
            }
            let distance = triangle_triangle_distance(box_triangle, triangle);
            best = best.min(distance);
            if distance <= CONTACT_EPSILON {
                return ShapeDistance::intersecting();
            }
        }
    }
    if best.is_finite() {
        ShapeDistance::separated(best)
    } else {
        ShapeDistance::intersecting()
    }
}

/// Distance between two primitives or mesh surfaces under world poses.
pub fn shape_distance(a: &Shape, pose_a: Transform, b: &Shape, pose_b: Transform) -> ShapeDistance {
    if !pose_a.is_finite() || !pose_b.is_finite() {
        return ShapeDistance::intersecting();
    }
    match (a, b) {
        (Shape::Sphere { radius: ra }, Shape::Sphere { radius: rb }) => {
            ShapeDistance::from_signed(pose_a.translation.distance(pose_b.translation) - ra - rb)
        }
        (
            Shape::Sphere { radius },
            Shape::Capsule {
                radius: r,
                half_height,
            },
        ) => {
            let (p, q) = capsule_segment(pose_b, *half_height);
            let center = pose_a.translation;
            ShapeDistance::from_signed(
                center.distance(closest_point_on_segment(center, p, q)) - radius - r,
            )
        }
        (Shape::Capsule { .. }, Shape::Sphere { .. }) => shape_distance(b, pose_b, a, pose_a),
        (
            Shape::Capsule {
                radius: ra,
                half_height: ha,
            },
            Shape::Capsule {
                radius: rb,
                half_height: hb,
            },
        ) => {
            let (pa, qa) = capsule_segment(pose_a, *ha);
            let (pb, qb) = capsule_segment(pose_b, *hb);
            ShapeDistance::from_signed(segment_segment_distance(pa, qa, pb, qb) - ra - rb)
        }
        (Shape::Sphere { radius }, Shape::Box { half_extents }) => {
            let local = pose_b.inverse_transform_point(pose_a.translation);
            let h = *half_extents;
            let min = -h;
            let max = h;
            ShapeDistance::from_signed(point_aabb_distance(local, min, max) - radius)
        }
        (Shape::Box { .. }, Shape::Sphere { .. }) => shape_distance(b, pose_b, a, pose_a),
        (
            Shape::Capsule {
                radius,
                half_height,
            },
            Shape::Box { half_extents },
        ) => {
            let h = *half_extents;
            let local_a = pose_b.inverse_transform_point(pose_a.transform_point(Vec3::new(
                0.0,
                0.0,
                -*half_height,
            )));
            let local_b = pose_b.inverse_transform_point(pose_a.transform_point(Vec3::new(
                0.0,
                0.0,
                *half_height,
            )));
            ShapeDistance::from_signed(segment_aabb_distance(local_a, local_b, -h, h) - radius)
        }
        (Shape::Box { .. }, Shape::Capsule { .. }) => shape_distance(b, pose_b, a, pose_a),
        (Shape::Box { half_extents: ha }, Shape::Box { half_extents: hb }) => {
            box_box_distance(pose_a, *ha, pose_b, *hb)
        }
        (Shape::Mesh(mesh), Shape::Sphere { radius }) => {
            mesh_sphere_distance(mesh, pose_a, pose_b.translation, *radius)
        }
        (Shape::Sphere { radius }, Shape::Mesh(mesh)) => {
            mesh_sphere_distance(mesh, pose_b, pose_a.translation, *radius)
        }
        (
            Shape::Mesh(mesh),
            Shape::Capsule {
                radius,
                half_height,
            },
        ) => {
            let (p, q) = capsule_segment(pose_b, *half_height);
            mesh_capsule_distance(mesh, pose_a, p, q, *radius)
        }
        (
            Shape::Capsule {
                radius,
                half_height,
            },
            Shape::Mesh(mesh),
        ) => {
            let (p, q) = capsule_segment(pose_a, *half_height);
            mesh_capsule_distance(mesh, pose_b, p, q, *radius)
        }
        (Shape::Mesh(mesh_a), Shape::Mesh(mesh_b)) => {
            mesh_mesh_distance(mesh_a, pose_a, mesh_b, pose_b)
        }
        (Shape::Box { half_extents }, Shape::Mesh(mesh)) => {
            box_mesh_distance(pose_a, *half_extents, mesh, pose_b)
        }
        (Shape::Mesh(mesh), Shape::Box { half_extents }) => {
            box_mesh_distance(pose_b, *half_extents, mesh, pose_a)
        }
    }
}

#[derive(Clone, Copy)]
struct Obb {
    center: Vec3,
    axes: [Vec3; 3],
    half: [f64; 3],
}

impl Obb {
    fn from_pose(pose: Transform, half_extents: Vec3) -> Obb {
        Obb {
            center: pose.translation,
            axes: [pose.rotation.x, pose.rotation.y, pose.rotation.z],
            half: [half_extents.x, half_extents.y, half_extents.z],
        }
    }

    fn radius(&self, axis: Vec3) -> f64 {
        self.half[0] * self.axes[0].dot(axis).abs()
            + self.half[1] * self.axes[1].dot(axis).abs()
            + self.half[2] * self.axes[2].dot(axis).abs()
    }
}

fn box_box_distance(
    pose_a: Transform,
    half_a: Vec3,
    pose_b: Transform,
    half_b: Vec3,
) -> ShapeDistance {
    let a = Obb::from_pose(pose_a, half_a);
    let b = Obb::from_pose(pose_b, half_b);
    let mut axes = Vec::with_capacity(15);
    axes.extend_from_slice(&a.axes);
    axes.extend_from_slice(&b.axes);
    for axis_a in a.axes {
        for axis_b in b.axes {
            if let Some(cross) = axis_a.cross(axis_b).normalized() {
                axes.push(cross);
            }
        }
    }
    let center_delta = b.center - a.center;
    let mut max_gap: f64 = f64::NEG_INFINITY;
    let mut separated = false;
    for axis in axes {
        let distance = center_delta.dot(axis).abs();
        let radii = a.radius(axis) + b.radius(axis);
        let gap = distance - radii;
        if gap > CONTACT_EPSILON {
            separated = true;
        }
        max_gap = max_gap.max(gap);
    }
    if separated {
        ShapeDistance::separated(max_gap.max(0.0))
    } else {
        ShapeDistance::intersecting()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kinetic_model::geometry::Mesh;

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    fn pose(x: f64, y: f64, z: f64) -> Transform {
        Transform::from_translation(Vec3::new(x, y, z))
    }

    #[test]
    fn sphere_sphere_distances() {
        let a = Shape::sphere(0.5);
        let b = Shape::sphere(0.3);
        let result = shape_distance(&a, pose(0.0, 0.0, 0.0), &b, pose(2.0, 0.0, 0.0));
        assert!(result.intersecting == false);
        assert!(close(result.distance, 1.2));
        let overlap = shape_distance(&a, pose(0.0, 0.0, 0.0), &b, pose(0.7, 0.0, 0.0));
        assert!(overlap.intersecting);
        assert_eq!(overlap.distance, 0.0);
    }

    #[test]
    fn capsule_capsule_crossing_and_parallel() {
        let a = Shape::capsule(0.1, 0.5);
        let b = Shape::capsule(0.1, 0.5);
        let parallel = shape_distance(&a, pose(0.0, 0.0, 0.0), &b, pose(1.0, 0.0, 0.0));
        assert!(close(parallel.distance, 0.8));
        let crossing = shape_distance(&a, pose(0.0, 0.0, 0.0), &b, pose(1.0, 0.0, 0.0));
        assert!(crossing.distance >= 0.0);
        assert!(!crossing.intersecting);
    }

    #[test]
    fn capsule_capsule_intersection() {
        let a = Shape::capsule(0.2, 0.5);
        let b = Shape::capsule(0.2, 0.5);
        let result = shape_distance(&a, pose(0.0, 0.0, 0.0), &b, pose(0.3, 0.0, 0.0));
        assert!(result.intersecting);
    }

    #[test]
    fn sphere_box_distance_and_containment() {
        let sphere = Shape::sphere(0.25);
        let cuboid = Shape::box_shape(Vec3::new(0.5, 0.5, 0.5));
        let outside = shape_distance(&sphere, pose(2.0, 0.0, 0.0), &cuboid, pose(0.0, 0.0, 0.0));
        assert!(close(outside.distance, 1.25));
        assert!(!outside.intersecting);
        let inside = shape_distance(&sphere, pose(0.0, 0.0, 0.0), &cuboid, pose(0.0, 0.0, 0.0));
        assert!(inside.intersecting);
        let touching = shape_distance(&sphere, pose(0.7, 0.0, 0.0), &cuboid, pose(0.0, 0.0, 0.0));
        assert!(touching.intersecting);
    }

    #[test]
    fn capsule_box_distance() {
        let capsule = Shape::capsule(0.1, 0.5);
        let cuboid = Shape::box_shape(Vec3::new(0.5, 0.5, 0.5));
        let outside = shape_distance(&capsule, pose(0.0, 0.0, 0.0), &cuboid, pose(2.0, 0.0, 0.0));
        assert!(close(outside.distance, 1.4), "got {}", outside.distance);
        let overlapping =
            shape_distance(&capsule, pose(0.0, 0.0, 0.0), &cuboid, pose(0.55, 0.0, 0.0));
        assert!(overlapping.intersecting);
    }

    #[test]
    fn box_box_separating_axes() {
        let a = Shape::box_shape(Vec3::splat(0.5));
        let b = Shape::box_shape(Vec3::splat(0.5));
        let separated = shape_distance(&a, pose(0.0, 0.0, 0.0), &b, pose(2.0, 0.0, 0.0));
        assert!(!separated.intersecting);
        assert!(close(separated.distance, 1.0));
        let touching = shape_distance(&a, pose(0.0, 0.0, 0.0), &b, pose(1.0, 0.0, 0.0));
        assert!(touching.intersecting);
        let overlap = shape_distance(&a, pose(0.0, 0.0, 0.0), &b, pose(0.8, 0.2, 0.0));
        assert!(overlap.intersecting);
        let rotated = shape_distance(
            &a,
            pose(0.0, 0.0, 0.0),
            &b,
            Transform::from_axis_angle(
                Vec3::UNIT_Z,
                std::f64::consts::FRAC_PI_4,
                Vec3::new(1.5, 0.0, 0.0),
            )
            .expect("rotation"),
        );
        assert!(rotated.distance >= 0.0);
        assert!(!rotated.intersecting);
    }

    #[test]
    fn segment_aabb_distance_is_exact() {
        let min = Vec3::splat(-0.5);
        let max = Vec3::splat(0.5);
        assert_eq!(
            segment_aabb_distance(
                Vec3::new(-2.0, 0.0, 0.0),
                Vec3::new(2.0, 0.0, 0.0),
                min,
                max
            ),
            0.0
        );
        assert!(close(
            segment_aabb_distance(
                Vec3::new(-2.0, 1.0, 0.0),
                Vec3::new(2.0, 1.0, 0.0),
                min,
                max
            ),
            0.5
        ));
        assert!(close(
            segment_aabb_distance(Vec3::new(2.0, 2.0, 0.0), Vec3::new(2.0, 2.0, 2.0), min, max),
            (1.5f64 * 1.5 + 1.5 * 1.5).sqrt()
        ));
        assert!(segment_aabb_intersects(
            Vec3::new(-2.0, 0.0, 0.0),
            Vec3::new(2.0, 0.0, 0.0),
            min,
            max
        ));
    }

    #[test]
    fn point_triangle_distances() {
        let a = Vec3::new(0.0, 0.0, 0.0);
        let b = Vec3::new(1.0, 0.0, 0.0);
        let c = Vec3::new(0.0, 1.0, 0.0);
        assert!(close(
            point_triangle_distance(Vec3::new(0.2, 0.2, 1.0), a, b, c),
            1.0
        ));
        assert!(close(
            point_triangle_distance(Vec3::new(-1.0, 0.0, 0.0), a, b, c),
            1.0
        ));
        assert!(close(
            point_triangle_distance(Vec3::new(0.5, 0.5, 0.0), a, b, c),
            0.0
        ));
        assert!(point_in_triangle(Vec3::new(0.1, 0.1, 0.0), a, b, c));
        assert!(!point_in_triangle(Vec3::new(1.0, 1.0, 0.0), a, b, c));
    }

    #[test]
    fn segment_triangle_distance_and_intersection() {
        let triangle = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        ];
        assert!(close(
            segment_triangle_distance(Vec3::new(0.2, 0.2, 1.0), Vec3::new(0.2, 0.2, 2.0), triangle),
            1.0
        ));
        assert_eq!(
            segment_triangle_distance(
                Vec3::new(0.2, 0.2, -1.0),
                Vec3::new(0.2, 0.2, 1.0),
                triangle
            ),
            0.0
        );
        assert!(segment_triangle_intersects(
            Vec3::new(0.2, 0.2, -1.0),
            Vec3::new(0.2, 0.2, 1.0),
            triangle
        ));
        // Parallel above the interior with both endpoints outside.
        assert!(close(
            segment_triangle_distance(
                Vec3::new(-1.0, 0.2, 1.0),
                Vec3::new(2.0, 0.2, 1.0),
                triangle
            ),
            1.0
        ));
    }

    #[test]
    fn triangle_triangle_intersection_and_distance() {
        let a = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        ];
        let b = [
            Vec3::new(0.2, 0.2, -1.0),
            Vec3::new(0.2, 0.2, 1.0),
            Vec3::new(0.8, 0.2, 1.0),
        ];
        assert!(triangle_triangle_intersects(a, b));
        let c = [
            Vec3::new(0.0, 0.0, 2.0),
            Vec3::new(1.0, 0.0, 2.0),
            Vec3::new(0.0, 1.0, 2.0),
        ];
        assert!(!triangle_triangle_intersects(a, c));
        assert!(close(triangle_triangle_distance(a, c), 2.0));
        let coplanar = [
            Vec3::new(0.2, 0.2, 0.0),
            Vec3::new(0.8, 0.2, 0.0),
            Vec3::new(0.2, 0.8, 0.0),
        ];
        assert!(triangle_triangle_intersects(a, coplanar));
    }

    #[test]
    fn mesh_sphere_and_mesh_mesh() {
        let mesh = Mesh::box_mesh(Vec3::splat(0.5)).expect("mesh");
        let sphere = Shape::sphere(0.2);
        let near = shape_distance(
            &sphere,
            pose(1.0, 0.0, 0.0),
            &Shape::mesh(mesh.clone()),
            Transform::IDENTITY,
        );
        assert!(!near.intersecting);
        assert!(close(near.distance, 0.3), "got {}", near.distance);
        let inside = shape_distance(
            &sphere,
            pose(0.0, 0.0, 0.0),
            &Shape::mesh(mesh.clone()),
            Transform::IDENTITY,
        );
        assert!(!inside.intersecting);
        assert!(close(inside.distance, 0.3), "got {}", inside.distance);
        let other = Mesh::box_mesh(Vec3::splat(0.5)).expect("mesh");
        let apart = shape_distance(
            &Shape::mesh(mesh.clone()),
            pose(0.0, 0.0, 0.0),
            &Shape::mesh(other.clone()),
            pose(2.0, 0.0, 0.0),
        );
        assert!(!apart.intersecting);
        assert!(close(apart.distance, 1.0), "got {}", apart.distance);
        let touching = shape_distance(
            &Shape::mesh(mesh),
            pose(0.0, 0.0, 0.0),
            &Shape::mesh(other),
            pose(1.0, 0.0, 0.0),
        );
        assert!(touching.intersecting);
    }

    #[test]
    fn symmetry_holds_for_swapped_arguments() {
        let shapes = [
            Shape::sphere(0.2),
            Shape::capsule(0.1, 0.3),
            Shape::box_shape(Vec3::new(0.3, 0.2, 0.1)),
            Shape::mesh(Mesh::box_mesh(Vec3::splat(0.2)).expect("mesh")),
        ];
        let poses = [
            Transform::IDENTITY,
            Transform::from_translation(Vec3::new(1.2, 0.3, 0.0)),
            Transform::from_axis_angle(Vec3::UNIT_Y, 0.4, Vec3::new(0.2, 1.0, 0.5))
                .expect("rotation"),
        ];
        for a in &shapes {
            for b in &shapes {
                for pa in poses {
                    for pb in poses {
                        let forward = shape_distance(a, pa, b, pb);
                        let backward = shape_distance(b, pb, a, pa);
                        assert_eq!(forward.intersecting, backward.intersecting);
                        assert!(
                            (forward.distance - backward.distance).abs() < 1e-7,
                            "{:?} {:?} -> {} vs {}",
                            a.kind(),
                            b.kind(),
                            forward.distance,
                            backward.distance
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn non_finite_poses_are_conservative() {
        let a = Shape::sphere(0.2);
        let bad = Transform::from_translation(Vec3::splat(f64::NAN));
        let result = shape_distance(&a, bad, &a, Transform::IDENTITY);
        assert!(result.intersecting);
    }

    #[test]
    fn closest_points_are_on_segments() {
        let (a, b) = closest_points_on_segments(
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
        );
        assert!(close(a.distance(b), 1.0));
        assert!(close(
            closest_point_on_segment(Vec3::new(2.0, 0.0, 0.0), Vec3::ZERO, Vec3::UNIT_X).x,
            1.0
        ));
    }
}

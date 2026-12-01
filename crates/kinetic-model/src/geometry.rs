//! Axis-aligned bounds, meshes, primitives and colliders.
//!
//! All dimensions are in meters. Capsules use the local Z axis as their
//! segment direction and `half_height` is half of the cylindrical section, so a
//! capsule's total extent along Z is `2 * (half_height + radius)`.

use crate::error::{ModelError, ModelResult};
use crate::math::{Mat3, Transform, Vec3};
use std::sync::Arc;

/// Maximum vertices accepted by [`Mesh::new`].
pub const MAX_MESH_VERTICES: usize = 65_536;
/// Maximum triangles accepted by [`Mesh::new`].
pub const MAX_MESH_TRIANGLES: usize = 131_072;

/// An axis-aligned bounding box.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Aabb {
    pub min: Vec3,
    pub max: Vec3,
}

impl Aabb {
    /// Builds a box from two corners, normalizing the corner order.
    pub fn new(a: Vec3, b: Vec3) -> Aabb {
        Aabb {
            min: a.min(b),
            max: a.max(b),
        }
    }

    /// Builds a validated box, rejecting non-finite bounds.
    pub fn try_new(a: Vec3, b: Vec3) -> ModelResult<Aabb> {
        let bounds = Aabb::new(a, b);
        if !bounds.min.is_finite() || !bounds.max.is_finite() {
            return Err(ModelError::new("AABB bounds must be finite"));
        }
        Ok(bounds)
    }

    pub fn from_center_half(center: Vec3, half_extents: Vec3) -> Aabb {
        Aabb {
            min: center - half_extents.abs(),
            max: center + half_extents.abs(),
        }
    }

    pub fn from_points(points: &[Vec3]) -> Option<Aabb> {
        let mut iterator = points.iter().filter(|point| point.is_finite());
        let first = *iterator.next()?;
        let mut bounds = Aabb::new(first, first);
        for point in iterator {
            bounds = bounds.union_point(*point);
        }
        Some(bounds)
    }

    /// The empty box. Its union with any box is that box.
    pub fn empty() -> Aabb {
        Aabb {
            min: Vec3::splat(f64::INFINITY),
            max: Vec3::splat(f64::NEG_INFINITY),
        }
    }

    pub fn is_empty(self) -> bool {
        self.min.x > self.max.x || self.min.y > self.max.y || self.min.z > self.max.z
    }

    pub fn union(self, other: Aabb) -> Aabb {
        if self.is_empty() {
            return other;
        }
        if other.is_empty() {
            return self;
        }
        Aabb {
            min: self.min.min(other.min),
            max: self.max.max(other.max),
        }
    }

    pub fn union_point(self, point: Vec3) -> Aabb {
        if self.is_empty() {
            return Aabb::new(point, point);
        }
        Aabb {
            min: self.min.min(point),
            max: self.max.max(point),
        }
    }

    pub fn intersection(self, other: Aabb) -> Option<Aabb> {
        if self.is_empty() || other.is_empty() {
            return None;
        }
        let min = self.min.max(other.min);
        let max = self.max.min(other.max);
        if min.x > max.x || min.y > max.y || min.z > max.z {
            None
        } else {
            Some(Aabb { min, max })
        }
    }

    /// Grows the box by a margin on every side. Negative margins shrink it.
    pub fn expanded(self, margin: f64) -> Aabb {
        let offset = Vec3::splat(margin);
        Aabb {
            min: self.min - offset,
            max: self.max + offset,
        }
    }

    pub fn contains_point(self, point: Vec3) -> bool {
        point.x >= self.min.x
            && point.x <= self.max.x
            && point.y >= self.min.y
            && point.y <= self.max.y
            && point.z >= self.min.z
            && point.z <= self.max.z
    }

    pub fn contains_aabb(self, other: Aabb) -> bool {
        other.min.x >= self.min.x
            && other.min.y >= self.min.y
            && other.min.z >= self.min.z
            && other.max.x <= self.max.x
            && other.max.y <= self.max.y
            && other.max.z <= self.max.z
    }

    /// Inclusive overlap test. Touching boxes overlap.
    pub fn overlaps(self, other: Aabb) -> bool {
        if self.is_empty() || other.is_empty() {
            return false;
        }
        self.min.x <= other.max.x
            && self.max.x >= other.min.x
            && self.min.y <= other.max.y
            && self.max.y >= other.min.y
            && self.min.z <= other.max.z
            && self.max.z >= other.min.z
    }

    pub fn center(self) -> Vec3 {
        (self.min + self.max) * 0.5
    }

    pub fn extents(self) -> Vec3 {
        (self.max - self.min) * 0.5
    }

    pub fn size(self) -> Vec3 {
        self.max - self.min
    }

    pub fn volume(self) -> f64 {
        if self.is_empty() {
            return 0.0;
        }
        let size = self.size();
        size.x * size.y * size.z
    }

    pub fn surface_area(self) -> f64 {
        if self.is_empty() {
            return 0.0;
        }
        let size = self.size();
        2.0 * (size.x * size.y + size.y * size.z + size.z * size.x)
    }

    /// Squared distance from a point to the box; zero inside.
    pub fn distance_squared_to_point(self, point: Vec3) -> f64 {
        if self.is_empty() {
            return f64::INFINITY;
        }
        let delta = (self.min - point).max(point - self.max).max(Vec3::ZERO);
        delta.norm_squared()
    }

    /// The eight corners, in deterministic order.
    pub fn corners(self) -> [Vec3; 8] {
        [
            Vec3::new(self.min.x, self.min.y, self.min.z),
            Vec3::new(self.max.x, self.min.y, self.min.z),
            Vec3::new(self.min.x, self.max.y, self.min.z),
            Vec3::new(self.max.x, self.max.y, self.min.z),
            Vec3::new(self.min.x, self.min.y, self.max.z),
            Vec3::new(self.max.x, self.min.y, self.max.z),
            Vec3::new(self.min.x, self.max.y, self.max.z),
            Vec3::new(self.max.x, self.max.y, self.max.z),
        ]
    }

    /// Bounds of the eight transformed corners.
    pub fn transformed(self, transform: Transform) -> Aabb {
        if self.is_empty() {
            return self;
        }
        let mut bounds = Aabb::empty();
        for corner in self.corners() {
            bounds = bounds.union_point(transform.transform_point(corner));
        }
        bounds
    }
}

/// An indexed triangle mesh. Degenerate triangles are allowed; distance code
/// treats them as points or segments.
#[derive(Clone, Debug, PartialEq)]
pub struct Mesh {
    pub vertices: Vec<Vec3>,
    pub triangles: Vec<[u32; 3]>,
    bounds: Aabb,
}

impl Mesh {
    /// Validates and builds a mesh with hard size limits.
    pub fn new(vertices: Vec<Vec3>, triangles: Vec<[u32; 3]>) -> ModelResult<Mesh> {
        if vertices.is_empty() {
            return Err(ModelError::new("mesh needs at least one vertex"));
        }
        if vertices.len() > MAX_MESH_VERTICES {
            return Err(ModelError::new(format!(
                "mesh has {} vertices, limit is {}",
                vertices.len(),
                MAX_MESH_VERTICES
            )));
        }
        if triangles.len() > MAX_MESH_TRIANGLES {
            return Err(ModelError::new(format!(
                "mesh has {} triangles, limit is {}",
                triangles.len(),
                MAX_MESH_TRIANGLES
            )));
        }
        for (index, vertex) in vertices.iter().enumerate() {
            if !vertex.is_finite() {
                return Err(ModelError::new(format!(
                    "mesh vertex {} is not finite",
                    index
                )));
            }
        }
        let vertex_count = vertices.len() as u32;
        for (index, triangle) in triangles.iter().enumerate() {
            for &vertex in triangle {
                if vertex >= vertex_count {
                    return Err(ModelError::new(format!(
                        "mesh triangle {} references vertex {}, only {} exist",
                        index, vertex, vertex_count
                    )));
                }
            }
        }
        let bounds = Aabb::from_points(&vertices)
            .ok_or_else(|| ModelError::new("mesh has no finite vertices"))?;
        Ok(Mesh {
            vertices,
            triangles,
            bounds,
        })
    }

    pub fn bounds(&self) -> Aabb {
        self.bounds
    }

    pub fn triangle(&self, index: usize) -> Option<[Vec3; 3]> {
        let triangle = self.triangles.get(index)?;
        let a = *self.vertices.get(triangle[0] as usize)?;
        let b = *self.vertices.get(triangle[1] as usize)?;
        let c = *self.vertices.get(triangle[2] as usize)?;
        Some([a, b, c])
    }

    pub fn triangle_count(&self) -> usize {
        self.triangles.len()
    }

    pub fn vertex_count(&self) -> usize {
        self.vertices.len()
    }

    /// A tetrahedron-like box mesh used by the rasterizer and examples.
    pub fn box_mesh(half_extents: Vec3) -> ModelResult<Mesh> {
        if !half_extents.is_finite() || half_extents.min_component() <= 0.0 {
            return Err(ModelError::new("box half extents must be positive"));
        }
        let h = half_extents;
        let vertices = vec![
            Vec3::new(-h.x, -h.y, -h.z),
            Vec3::new(h.x, -h.y, -h.z),
            Vec3::new(h.x, h.y, -h.z),
            Vec3::new(-h.x, h.y, -h.z),
            Vec3::new(-h.x, -h.y, h.z),
            Vec3::new(h.x, -h.y, h.z),
            Vec3::new(h.x, h.y, h.z),
            Vec3::new(-h.x, h.y, h.z),
        ];
        let triangles = vec![
            [0, 2, 1],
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
        Mesh::new(vertices, triangles)
    }
}

/// A collision primitive or a triangle mesh.
#[derive(Clone, Debug, PartialEq)]
pub enum Shape {
    Sphere { radius: f64 },
    Capsule { radius: f64, half_height: f64 },
    Box { half_extents: Vec3 },
    Mesh(Arc<Mesh>),
}

impl Shape {
    pub fn sphere(radius: f64) -> Shape {
        Shape::Sphere { radius }
    }

    pub fn capsule(radius: f64, half_height: f64) -> Shape {
        Shape::Capsule {
            radius,
            half_height,
        }
    }

    pub fn box_shape(half_extents: Vec3) -> Shape {
        Shape::Box { half_extents }
    }

    pub fn mesh(mesh: Mesh) -> Shape {
        Shape::Mesh(Arc::new(mesh))
    }

    /// Human readable kind, matching the scene JSON vocabulary.
    pub fn kind(&self) -> &'static str {
        match self {
            Shape::Sphere { .. } => "sphere",
            Shape::Capsule { .. } => "capsule",
            Shape::Box { .. } => "box",
            Shape::Mesh(_) => "mesh",
        }
    }

    /// Validates dimensions and finiteness.
    pub fn validate(&self) -> ModelResult<()> {
        match self {
            Shape::Sphere { radius } => {
                if !radius.is_finite() || *radius <= 0.0 {
                    return Err(ModelError::new("sphere radius must be positive"));
                }
            }
            Shape::Capsule {
                radius,
                half_height,
            } => {
                if !radius.is_finite() || *radius <= 0.0 {
                    return Err(ModelError::new("capsule radius must be positive"));
                }
                if !half_height.is_finite() || *half_height < 0.0 {
                    return Err(ModelError::new("capsule half height must be non-negative"));
                }
            }
            Shape::Box { half_extents } => {
                if !half_extents.is_finite() || half_extents.min_component() <= 0.0 {
                    return Err(ModelError::new("box half extents must be positive"));
                }
            }
            Shape::Mesh(mesh) => {
                if mesh.triangles.is_empty() {
                    return Err(ModelError::new("mesh has no triangles"));
                }
            }
        }
        Ok(())
    }

    /// Local bounds in the shape frame.
    pub fn local_bounds(&self) -> Aabb {
        match self {
            Shape::Sphere { radius } => Aabb::from_center_half(Vec3::ZERO, Vec3::splat(*radius)),
            Shape::Capsule {
                radius,
                half_height,
            } => {
                let extent = *half_height + *radius;
                Aabb::from_center_half(Vec3::ZERO, Vec3::new(*radius, *radius, extent))
            }
            Shape::Box { half_extents } => Aabb::from_center_half(Vec3::ZERO, *half_extents),
            Shape::Mesh(mesh) => mesh.bounds(),
        }
    }

    /// World-space bounds under a transform.
    pub fn world_bounds(&self, pose: Transform) -> Aabb {
        match self {
            Shape::Sphere { radius } => {
                Aabb::from_center_half(pose.translation, Vec3::splat(*radius))
            }
            Shape::Capsule {
                radius,
                half_height,
            } => {
                let a = pose.transform_point(Vec3::new(0.0, 0.0, -*half_height));
                let b = pose.transform_point(Vec3::new(0.0, 0.0, *half_height));
                let radius = Vec3::splat(*radius);
                Aabb::new(a.min(b) - radius, a.max(b) + radius)
            }
            Shape::Box { half_extents } => {
                let h = *half_extents;
                let rotation = pose.rotation;
                let extent = Vec3::new(
                    rotation.x.x.abs() * h.x + rotation.y.x.abs() * h.y + rotation.z.x.abs() * h.z,
                    rotation.x.y.abs() * h.x + rotation.y.y.abs() * h.y + rotation.z.y.abs() * h.z,
                    rotation.x.z.abs() * h.x + rotation.y.z.abs() * h.y + rotation.z.z.abs() * h.z,
                );
                Aabb::from_center_half(pose.translation, extent)
            }
            Shape::Mesh(mesh) => {
                let mut bounds = Aabb::empty();
                for vertex in &mesh.vertices {
                    bounds = bounds.union_point(pose.transform_point(*vertex));
                }
                bounds
            }
        }
    }
}

/// A shape attached to a link or the world with a rigid pose.
#[derive(Clone, Debug, PartialEq)]
pub struct Collider {
    pub shape: Shape,
    pub pose: Transform,
}

impl Collider {
    pub fn new(shape: Shape, pose: Transform) -> Collider {
        Collider { shape, pose }
    }

    pub fn at(shape: Shape) -> Collider {
        Collider {
            shape,
            pose: Transform::IDENTITY,
        }
    }

    pub fn validate(&self) -> ModelResult<()> {
        self.shape.validate()?;
        if !self.pose.is_finite() {
            return Err(ModelError::new("collider pose must be finite"));
        }
        Ok(())
    }

    pub fn world_bounds(&self) -> Aabb {
        self.shape.world_bounds(self.pose)
    }

    /// Places this collider beneath a link transform.
    pub fn transformed(&self, link_pose: Transform) -> Collider {
        Collider {
            shape: self.shape.clone(),
            pose: link_pose.compose(self.pose),
        }
    }
}

/// Rotation matrix with no translation, useful for collider construction.
pub fn rotation(axis: Vec3, angle: f64) -> ModelResult<Transform> {
    let rotation = Mat3::try_from_axis_angle(axis, angle)
        .ok_or_else(|| ModelError::new("rotation axis must be finite and non-zero"))?;
    Ok(Transform::new(rotation, Vec3::ZERO))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Vec3;

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-12
    }

    #[test]
    fn aabb_basics() {
        let a = Aabb::new(Vec3::new(0.0, 0.0, 0.0), Vec3::new(2.0, 1.0, 3.0));
        assert_eq!(a.center(), Vec3::new(1.0, 0.5, 1.5));
        assert_eq!(a.extents(), Vec3::new(1.0, 0.5, 1.5));
        assert!(close(a.volume(), 6.0));
        assert!(close(a.surface_area(), 22.0));
        assert!(a.contains_point(Vec3::new(1.0, 0.5, 1.5)));
        assert!(!a.contains_point(Vec3::new(3.0, 0.5, 1.5)));
        assert!(a.contains_aabb(Aabb::new(Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0))));
    }

    #[test]
    fn aabb_overlap_and_touch() {
        let a = Aabb::new(Vec3::ZERO, Vec3::splat(1.0));
        let b = Aabb::new(Vec3::new(1.0, 0.0, 0.0), Vec3::new(2.0, 1.0, 1.0));
        assert!(a.overlaps(b));
        let c = Aabb::new(Vec3::new(1.001, 0.0, 0.0), Vec3::new(2.0, 1.0, 1.0));
        assert!(!a.overlaps(c));
        assert_eq!(a.intersection(c), None);
        assert!(a.intersection(b).is_some());
        assert!(Aabb::empty().is_empty());
        assert_eq!(Aabb::empty().union(a), a);
    }

    #[test]
    fn aabb_distance_and_expansion() {
        let a = Aabb::new(Vec3::ZERO, Vec3::splat(1.0));
        assert_eq!(a.distance_squared_to_point(Vec3::new(0.5, 0.5, 0.5)), 0.0);
        assert!(close(
            a.distance_squared_to_point(Vec3::new(2.0, 0.5, 0.5)),
            1.0
        ));
        assert!(close(
            a.distance_squared_to_point(Vec3::new(2.0, 2.0, 2.0)),
            3.0
        ));
        assert!(a.expanded(0.5).contains_point(Vec3::new(1.4, 0.5, 0.5)));
    }

    #[test]
    fn aabb_transform_rotates_corners() {
        let box_bounds = Aabb::new(Vec3::new(0.0, 0.0, 0.0), Vec3::new(2.0, 1.0, 1.0));
        let transform =
            Transform::from_axis_angle(Vec3::UNIT_Z, std::f64::consts::FRAC_PI_2, Vec3::ZERO)
                .expect("rotation");
        let transformed = box_bounds.transformed(transform);
        assert!(close(transformed.min.x, -1.0));
        assert!(close(transformed.max.x, 0.0));
        assert!(close(transformed.min.y, 0.0));
        assert!(close(transformed.max.y, 2.0));
    }

    #[test]
    fn shape_bounds() {
        let sphere = Shape::sphere(0.5);
        let bounds = sphere.world_bounds(Transform::from_translation(Vec3::new(1.0, 2.0, 3.0)));
        assert_eq!(bounds.min, Vec3::new(0.5, 1.5, 2.5));
        assert_eq!(bounds.max, Vec3::new(1.5, 2.5, 3.5));

        let capsule = Shape::capsule(0.1, 0.5);
        let bounds = capsule.world_bounds(Transform::IDENTITY);
        assert!(close(bounds.min.z, -0.6) && close(bounds.max.z, 0.6));

        let cuboid = Shape::box_shape(Vec3::new(1.0, 0.5, 0.25));
        let bounds = cuboid.world_bounds(
            Transform::from_axis_angle(Vec3::UNIT_Z, std::f64::consts::FRAC_PI_2, Vec3::ZERO)
                .expect("rotation"),
        );
        assert!(close(bounds.min.x, -0.5) && close(bounds.max.x, 0.5));
        assert!(close(bounds.min.y, -1.0) && close(bounds.max.y, 1.0));
    }

    #[test]
    fn shape_validation_rejects_bad_dimensions() {
        assert!(Shape::sphere(0.0).validate().is_err());
        assert!(Shape::sphere(-1.0).validate().is_err());
        assert!(Shape::capsule(0.1, -0.1).validate().is_err());
        assert!(Shape::box_shape(Vec3::new(0.0, 1.0, 1.0))
            .validate()
            .is_err());
        assert!(Shape::box_shape(Vec3::new(f64::NAN, 1.0, 1.0))
            .validate()
            .is_err());
        assert!(Shape::sphere(0.1).validate().is_ok());
    }

    #[test]
    fn mesh_validation_and_triangles() {
        let mesh = Mesh::box_mesh(Vec3::splat(0.5)).expect("valid box");
        assert_eq!(mesh.triangle_count(), 12);
        assert_eq!(mesh.vertex_count(), 8);
        assert!(mesh.bounds().contains_point(Vec3::ZERO));
        let triangle = mesh.triangle(0).expect("triangle");
        assert!(triangle[0].is_finite());
        assert_eq!(mesh.triangle(99), None);
        let shape = Shape::mesh(mesh);
        assert_eq!(shape.kind(), "mesh");
        assert!(shape.validate().is_ok());
    }

    #[test]
    fn mesh_rejects_bad_indices_and_limits() {
        let vertices = vec![Vec3::ZERO, Vec3::UNIT_X, Vec3::UNIT_Y];
        assert!(Mesh::new(vertices.clone(), vec![[0, 1, 3]]).is_err());
        assert!(Mesh::new(Vec::new(), vec![]).is_err());
        assert!(Mesh::new(vec![Vec3::new(f64::NAN, 0.0, 0.0)], vec![]).is_err());
        assert!(Mesh::new(vertices, vec![]).is_ok());
    }

    #[test]
    fn collider_composition() {
        let collider = Collider::new(
            Shape::sphere(0.2),
            Transform::from_translation(Vec3::new(0.0, 0.0, 0.5)),
        );
        let link = Transform::from_translation(Vec3::new(1.0, 0.0, 0.0));
        let world = collider.transformed(link);
        assert_eq!(world.pose.translation, Vec3::new(1.0, 0.0, 0.5));
        assert!(collider.validate().is_ok());
        let bad = Collider::new(
            Shape::sphere(0.2),
            Transform::new(Mat3::IDENTITY, Vec3::splat(f64::INFINITY)),
        );
        assert!(bad.validate().is_err());
    }
}

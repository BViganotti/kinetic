//! Broadphase, narrowphase and distance queries for Kinetic.
//!
//! No external collision oracle is used. Primitive queries are analytic, meshes
//! are handled as bounded triangle surfaces and the world broadphase is a
//! deterministic spatial hash built from the standard library.

pub mod broadphase;
pub mod distance;
pub mod world;

pub use broadphase::{aabb_gap, SpatialGrid};
pub use world::{
    CollisionError, CollisionOptions, CollisionPair, CollisionReport, CollisionWorld, PairKind,
    WorldObject, MAX_REPORTED_PAIRS, MAX_TIME_SECONDS, MAX_WORLD_OBJECTS,
};
pub use distance::{
    closest_point_on_segment, closest_point_on_triangle, closest_points_on_segments,
    point_aabb_distance, point_triangle_distance, segment_aabb_distance, segment_aabb_intersects,
    segment_segment_distance, segment_triangle_distance, segment_triangle_intersects,
    shape_distance, triangle_triangle_distance, triangle_triangle_intersects, ShapeDistance,
    CONTACT_EPSILON, MAX_MESH_PAIR_CHECKS,
};

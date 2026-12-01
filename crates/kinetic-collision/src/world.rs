//! Robot/world collision checking with static and moving obstacles.

use crate::broadphase::{aabb_gap, SpatialGrid};
use crate::distance::{shape_distance, CONTACT_EPSILON};
use kinetic_kinematics::fk;
use kinetic_model::geometry::{Aabb, Collider, Shape};
use kinetic_model::math::{Transform, Vec3};
use kinetic_model::robot::Robot;
use std::fmt;

/// Maximum obstacles in one collision world.
pub const MAX_WORLD_OBJECTS: usize = 4_096;
/// Maximum collision pairs included in a report.
pub const MAX_REPORTED_PAIRS: usize = 256;
/// Maximum absolute simulation time accepted by moving-obstacle queries.
pub const MAX_TIME_SECONDS: f64 = 1e9;
/// Maximum linear obstacle speed accepted by the world.
pub const MAX_OBSTACLE_SPEED: f64 = 1e6;

/// A collision error.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CollisionError {
    pub message: String,
}

impl CollisionError {
    pub fn new(message: impl Into<String>) -> CollisionError {
        CollisionError {
            message: message.into(),
        }
    }
}

impl fmt::Display for CollisionError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(&self.message)
    }
}

impl std::error::Error for CollisionError {}

/// A named obstacle with a collider and optional constant linear velocity.
#[derive(Clone, Debug, PartialEq)]
pub struct WorldObject {
    pub name: String,
    pub collider: Collider,
    pub velocity: Vec3,
}

impl WorldObject {
    pub fn new(
        name: impl Into<String>,
        collider: Collider,
        velocity: Vec3,
    ) -> Result<WorldObject, CollisionError> {
        let object = WorldObject {
            name: name.into(),
            collider,
            velocity,
        };
        object.validate()?;
        Ok(object)
    }

    pub fn fixed(
        name: impl Into<String>,
        shape: Shape,
        pose: Transform,
    ) -> Result<WorldObject, CollisionError> {
        WorldObject::new(name, Collider::new(shape, pose), Vec3::ZERO)
    }

    pub fn moving(
        name: impl Into<String>,
        shape: Shape,
        pose: Transform,
        velocity: Vec3,
    ) -> Result<WorldObject, CollisionError> {
        WorldObject::new(name, Collider::new(shape, pose), velocity)
    }

    pub fn validate(&self) -> Result<(), CollisionError> {
        if self.name.is_empty() || self.name.len() > 128 {
            return Err(CollisionError::new(
                "world object name must contain between 1 and 128 bytes",
            ));
        }
        if !self.velocity.is_finite() {
            return Err(CollisionError::new(format!(
                "object `{}` velocity must be finite",
                self.name
            )));
        }
        if self.velocity.norm() > MAX_OBSTACLE_SPEED {
            return Err(CollisionError::new(format!(
                "object `{}` velocity exceeds the limit",
                self.name
            )));
        }
        self.collider.validate().map_err(|error| {
            CollisionError::new(format!("object `{}`: {}", self.name, error.message))
        })?;
        Ok(())
    }

    pub fn is_moving(&self) -> bool {
        self.velocity.norm_squared() > 1e-18
    }

    /// Pose at a simulation time. Static objects ignore time.
    pub fn pose_at(&self, time: f64) -> Result<Transform, CollisionError> {
        if !time.is_finite() || time.abs() > MAX_TIME_SECONDS {
            return Err(CollisionError::new("simulation time is outside the limit"));
        }
        let mut pose = self.collider.pose;
        pose.translation = pose.translation + self.velocity * time;
        Ok(pose)
    }

    pub fn collider_at(&self, time: f64) -> Result<Collider, CollisionError> {
        Ok(Collider::new(self.collider.shape.clone(), self.pose_at(time)?))
    }

    pub fn bounds_at(&self, time: f64) -> Result<Aabb, CollisionError> {
        Ok(self.collider_at(time)?.world_bounds())
    }
}

/// The result of a robot/world collision query.
#[derive(Clone, Debug)]
pub struct CollisionReport {
    pub colliding: bool,
    pub pairs: Vec<CollisionPair>,
    pub truncated: bool,
    /// Minimum distance among checked pairs. Infinite when nothing was checked.
    pub min_clearance: f64,
    pub checked_pairs: usize,
    pub broadphase_candidates: usize,
}

impl CollisionReport {
    pub fn clear() -> CollisionReport {
        CollisionReport {
            colliding: false,
            pairs: Vec::new(),
            truncated: false,
            min_clearance: f64::INFINITY,
            checked_pairs: 0,
            broadphase_candidates: 0,
        }
    }

    pub fn clearance_limit(&self) -> Option<f64> {
        if self.min_clearance.is_finite() {
            Some(self.min_clearance)
        } else {
            None
        }
    }


}

/// Which two entities are close or intersecting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PairKind {
    SelfCollision { link_a: usize, link_b: usize },
    World { link: usize, object: usize },
}

/// A close or intersecting pair.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CollisionPair {
    pub kind: PairKind,
    pub distance: f64,
    pub intersecting: bool,
}

/// Collision query options.
#[derive(Clone, Copy, Debug)]
pub struct CollisionOptions {
    pub include_self: bool,
    /// Safety margin in meters. A pair at or below this distance counts as
    /// colliding for `colliding`, while the reported distance stays exact.
    pub margin: f64,
    pub max_reported_pairs: usize,
}

impl Default for CollisionOptions {
    fn default() -> CollisionOptions {
        CollisionOptions {
            include_self: true,
            margin: 0.0,
            max_reported_pairs: 64,
        }
    }
}

impl CollisionOptions {
    fn sanitized(self) -> CollisionOptions {
        CollisionOptions {
            include_self: self.include_self,
            margin: if self.margin.is_finite() {
                self.margin.clamp(0.0, 1.0)
            } else {
                0.0
            },
            max_reported_pairs: self.max_reported_pairs.clamp(1, MAX_REPORTED_PAIRS),
        }
    }
}

/// A validated obstacle collection with a static broadphase.
#[derive(Clone, Debug)]
pub struct CollisionWorld {
    objects: Vec<WorldObject>,
    static_grid: SpatialGrid,
    grid_objects: Vec<usize>,
    dynamic_indices: Vec<usize>,
}

impl CollisionWorld {
    pub fn new(objects: Vec<WorldObject>) -> Result<CollisionWorld, CollisionError> {
        if objects.len() > MAX_WORLD_OBJECTS {
            return Err(CollisionError::new(format!(
                "world has {} objects, limit is {}",
                objects.len(),
                MAX_WORLD_OBJECTS
            )));
        }
        for (index, object) in objects.iter().enumerate() {
            object.validate()?;
            for other in (index + 1)..objects.len() {
                if objects[other].name == object.name {
                    return Err(CollisionError::new(format!(
                        "duplicate world object name `{}`",
                        object.name
                    )));
                }
            }
        }
        let mut grid_objects = Vec::new();
        let mut dynamic_indices = Vec::new();
        let mut bounds = Vec::new();
        for (index, object) in objects.iter().enumerate() {
            if object.is_moving() {
                dynamic_indices.push(index);
            } else {
                grid_objects.push(index);
                bounds.push(object.collider.world_bounds());
            }
        }
        let static_grid = SpatialGrid::build(&bounds);
        Ok(CollisionWorld {
            objects,
            static_grid,
            grid_objects,
            dynamic_indices,
        })
    }

    pub fn empty() -> CollisionWorld {
        CollisionWorld {
            objects: Vec::new(),
            static_grid: SpatialGrid::build(&[]),
            grid_objects: Vec::new(),
            dynamic_indices: Vec::new(),
        }
    }

    pub fn objects(&self) -> &[WorldObject] {
        &self.objects
    }

    pub fn object(&self, index: usize) -> Option<&WorldObject> {
        self.objects.get(index)
    }

    pub fn object_count(&self) -> usize {
        self.objects.len()
    }

    pub fn dynamic_count(&self) -> usize {
        self.dynamic_indices.len()
    }

    pub fn static_count(&self) -> usize {
        self.grid_objects.len()
    }

    /// Checks a robot configuration against the world at time zero.
    pub fn check_robot(
        &self,
        robot: &Robot,
        q: &[f64],
        options: CollisionOptions,
    ) -> Result<CollisionReport, CollisionError> {
        self.check_robot_at_time(robot, q, 0.0, options)
    }

    /// Checks a robot configuration with moving obstacles at time `time`.
    pub fn check_robot_at_time(
        &self,
        robot: &Robot,
        q: &[f64],
        time: f64,
        options: CollisionOptions,
    ) -> Result<CollisionReport, CollisionError> {
        if !time.is_finite() || time.abs() > MAX_TIME_SECONDS {
            return Err(CollisionError::new("simulation time is outside the limit"));
        }
        if q.len() != robot.dof() {
            return Err(CollisionError::new(format!(
                "configuration has {} values, robot needs {}",
                q.len(),
                robot.dof()
            )));
        }
        if q.iter().any(|value| !value.is_finite()) {
            return Err(CollisionError::new(
                "configuration contains non-finite values",
            ));
        }
        let options = options.sanitized();
        let state = fk(robot, q)
            .map_err(|error| CollisionError::new(format!("forward kinematics: {}", error.message)))?;
        let mut link_colliders: Vec<Vec<Collider>> = Vec::with_capacity(robot.links.len());
        let mut link_bounds: Vec<Aabb> = Vec::with_capacity(robot.links.len());
        for (index, link) in robot.links.iter().enumerate() {
            let link_pose = state
                .link_pose(index)
                .ok_or_else(|| CollisionError::new("missing link pose"))?;
            let mut colliders = Vec::with_capacity(link.colliders.len());
            let mut bounds = Aabb::empty();
            for collider in &link.colliders {
                let world = collider.transformed(link_pose);
                bounds = bounds.union(world.world_bounds());
                colliders.push(world);
            }
            link_colliders.push(colliders);
            link_bounds.push(bounds);
        }
        let mut report = CollisionReport::clear();
        if options.include_self {
            self.check_self(robot, &link_colliders, &link_bounds, &mut report, &options);
        }
        self.check_world(
            &link_colliders,
            &link_bounds,
            time,
            &mut report,
            &options,
        )?;
        Ok(report)
    }

    fn check_self(
        &self,
        robot: &Robot,
        link_colliders: &[Vec<Collider>],
        link_bounds: &[Aabb],
        report: &mut CollisionReport,
        options: &CollisionOptions,
    ) {
        let margin = options.margin;
        for a in 0..robot.links.len() {
            for b in (a + 1)..robot.links.len() {
                if robot.links_are_adjacent(a, b) {
                    continue;
                }
                if link_colliders[a].is_empty() || link_colliders[b].is_empty() {
                    continue;
                }
                if aabb_gap(link_bounds[a], link_bounds[b]) > margin + CONTACT_EPSILON {
                    continue;
                }
                for collider_a in &link_colliders[a] {
                    let bounds_a = collider_a.world_bounds();
                    for collider_b in &link_colliders[b] {
                        if aabb_gap(bounds_a, collider_b.world_bounds())
                            > margin + CONTACT_EPSILON
                        {
                            continue;
                        }
                        report.checked_pairs += 1;
                        let result = shape_distance(
                            &collider_a.shape,
                            collider_a.pose,
                            &collider_b.shape,
                            collider_b.pose,
                        );
                        let pair = CollisionPair {
                            kind: PairKind::SelfCollision {
                                link_a: a,
                                link_b: b,
                            },
                            distance: result.distance,
                            intersecting: result.intersecting,
                        };
                        report.min_clearance = report.min_clearance.min(result.distance);
                        if result.intersecting || result.distance <= margin + CONTACT_EPSILON {
                            report.colliding = true;
                            if report.pairs.len() < options.max_reported_pairs {
                                report.pairs.push(pair);
                            } else {
                                report.truncated = true;
                            }
                        }
                    }
                }
            }
        }
    }

    fn check_world(
        &self,
        link_colliders: &[Vec<Collider>],
        link_bounds: &[Aabb],
        time: f64,
        report: &mut CollisionReport,
        options: &CollisionOptions,
    ) -> Result<(), CollisionError> {
        let margin = options.margin;
        let mut candidates: Vec<usize> = Vec::new();
        for link in 0..link_colliders.len() {
            if link_colliders[link].is_empty() {
                continue;
            }
            let query_bounds = link_bounds[link].expanded(margin + CONTACT_EPSILON);
            candidates.clear();
            for leaf in self.static_grid.query(query_bounds) {
                if let Some(&object) = self.grid_objects.get(leaf as usize) {
                    candidates.push(object);
                }
            }
            candidates.extend_from_slice(&self.dynamic_indices);
            candidates.sort_unstable();
            candidates.dedup();
            for &object_index in &candidates {
                let object = match self.objects.get(object_index) {
                    Some(object) => object,
                    None => continue,
                };
                let object_pose = object.pose_at(time)?;
                let object_bounds = object.collider.shape.world_bounds(object_pose);
                if aabb_gap(link_bounds[link], object_bounds) > margin + CONTACT_EPSILON {
                    continue;
                }
                report.broadphase_candidates += 1;
                for collider in &link_colliders[link] {
                    let collider_bounds = collider.world_bounds();
                    if aabb_gap(collider_bounds, object_bounds) > margin + CONTACT_EPSILON {
                        continue;
                    }
                    report.checked_pairs += 1;
                    let result = shape_distance(
                        &collider.shape,
                        collider.pose,
                        &object.collider.shape,
                        object_pose,
                    );
                    if result.intersecting || result.distance <= margin + CONTACT_EPSILON {
                        report.colliding = true;
                        let pair = CollisionPair {
                            kind: PairKind::World {
                                link,
                                object: object_index,
                            },
                            distance: result.distance,
                            intersecting: result.intersecting,
                        };
                        report.min_clearance = report.min_clearance.min(result.distance);
                        if report.pairs.len() < options.max_reported_pairs {
                            report.pairs.push(pair);
                        } else {
                            report.truncated = true;
                        }
                    } else {
                        report.min_clearance = report.min_clearance.min(result.distance);
                    }
                }
            }
        }
        Ok(())
    }

    /// Checks several sampled times for a fixed configuration, inflating the
    /// collision distance by the distance a moving obstacle can travel between
    /// samples. This is a conservative sampling helper, not a proof of
    /// continuous-time safety.
    pub fn sample_at_times(
        &self,
        robot: &Robot,
        q: &[f64],
        times: &[f64],
        options: CollisionOptions,
    ) -> Result<CollisionReport, CollisionError> {
        if times.is_empty() || times.len() > 64 {
            return Err(CollisionError::new(
                "time sample count must be between 1 and 64",
            ));
        }
        let mut report = CollisionReport::clear();
        let max_speed = self
            .objects
            .iter()
            .map(|object| object.velocity.norm())
            .fold(0.0f64, f64::max);
        let max_gap = times
            .windows(2)
            .map(|window| (window[1] - window[0]).abs())
            .fold(0.0f64, f64::max);
        let inflated = CollisionOptions {
            margin: options.margin + 0.5 * max_speed * max_gap,
            ..options
        };
        for &time in times {
            let sample = self.check_robot_at_time(robot, q, time, inflated)?;
            report.colliding |= sample.colliding;
            report.truncated |= sample.truncated;
            report.checked_pairs += sample.checked_pairs;
            report.broadphase_candidates += sample.broadphase_candidates;
            report.min_clearance = report.min_clearance.min(sample.min_clearance);
            report.pairs.extend(sample.pairs);
            if report.pairs.len() >= inflated.max_reported_pairs {
                report.pairs.truncate(inflated.max_reported_pairs);
                report.truncated = true;
            }
        }
        Ok(report)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kinetic_model::robots;

    fn world_with_box(x: f64) -> CollisionWorld {
        CollisionWorld::new(vec![WorldObject::fixed(
            "box",
            Shape::box_shape(Vec3::new(0.2, 0.2, 0.2)),
            Transform::from_translation(Vec3::new(x, 0.0, 0.8)),
        )
        .expect("object")])
        .expect("world")
    }

    #[test]
    fn object_validation_and_counts() {
        let object = WorldObject::fixed(
            "box",
            Shape::box_shape(Vec3::new(0.2, 0.2, 0.2)),
            Transform::from_translation(Vec3::new(1.0, 0.0, 0.0)),
        )
        .expect("valid object");
        assert!(!object.is_moving());
        let moving = WorldObject::moving(
            "mover",
            Shape::sphere(0.1),
            Transform::IDENTITY,
            Vec3::new(1.0, 0.0, 0.0),
        )
        .expect("valid");
        assert!(moving.is_moving());
        assert!(WorldObject::fixed("", Shape::sphere(0.1), Transform::IDENTITY).is_err());
        assert!(WorldObject::moving(
            "bad",
            Shape::sphere(0.1),
            Transform::IDENTITY,
            Vec3::new(f64::NAN, 0.0, 0.0)
        )
        .is_err());

        let objects = vec![
            WorldObject::fixed("a", Shape::sphere(0.1), Transform::IDENTITY).expect("a"),
            WorldObject::moving(
                "b",
                Shape::sphere(0.1),
                Transform::from_translation(Vec3::new(2.0, 0.0, 0.0)),
                Vec3::new(0.1, 0.0, 0.0),
            )
            .expect("b"),
        ];
        let world = CollisionWorld::new(objects).expect("world");
        assert_eq!(world.object_count(), 2);
        assert_eq!(world.static_count(), 1);
        assert_eq!(world.dynamic_count(), 1);
        assert!(world.object(0).is_some());
        assert!(world.object(2).is_none());
        let duplicate = vec![
            WorldObject::fixed("a", Shape::sphere(0.1), Transform::IDENTITY).expect("a"),
            WorldObject::fixed("a", Shape::sphere(0.1), Transform::IDENTITY).expect("a"),
        ];
        assert!(CollisionWorld::new(duplicate).is_err());
    }

    #[test]
    fn clear_world_reports_no_collision() {
        let robot = robots::arm6();
        let world = world_with_box(5.0);
        let report = world
            .check_robot(&robot, &robot.home(), CollisionOptions::default())
            .expect("check");
        assert!(!report.colliding);
        assert_eq!(report.pairs.len(), 0);
        assert!(report.min_clearance.is_finite() || report.checked_pairs == 0);
    }

    #[test]
    fn colliding_world_is_detected() {
        let robot = robots::arm6();
        let q = vec![0.0, 0.55, -1.15, 0.0, 0.65, 0.0];
        let ee = fk(&robot, &q).expect("fk").ee_pose.translation;
        let mut world = CollisionWorld::new(vec![WorldObject::fixed(
            "wall",
            Shape::sphere(0.3),
            Transform::from_translation(ee),
        )
        .expect("object")])
        .expect("world");
        let report = world
            .check_robot(&robot, &q, CollisionOptions::default())
            .expect("check");
        assert!(report.colliding, "{:?}", report);
        assert!(!report.pairs.is_empty());
        let _ = &mut world;
    }

    #[test]
    fn moving_obstacle_changes_over_time() {
        let robot = robots::arm6();
        let ee = fk(&robot, &robot.home()).expect("fk").ee_pose.translation;
        let world = CollisionWorld::new(vec![WorldObject::moving(
            "mover",
            Shape::sphere(0.15),
            Transform::from_translation(ee - Vec3::new(3.0, 0.0, 0.0)),
            Vec3::new(3.0, 0.0, 0.0),
        )
        .expect("object")])
        .expect("world");
        let at_zero = world
            .check_robot_at_time(&robot, &robot.home(), 0.0, CollisionOptions::default())
            .expect("check");
        let at_one = world
            .check_robot_at_time(&robot, &robot.home(), 1.0, CollisionOptions::default())
            .expect("check");
        assert!(!at_zero.colliding);
        assert!(at_one.colliding);
    }

    #[test]
    fn self_collision_is_detected_for_folded_arm() {
        let robot = robots::arm6();
        // Fold the wrist back into the upper arm volume.
        let q = vec![0.0, 0.9, 2.4, 0.0, 1.2, 0.0];
        let world = CollisionWorld::empty();
        let report = world
            .check_robot(&robot, &q, CollisionOptions::default())
            .expect("check");
        assert!(report.colliding);
        assert!(report
            .pairs
            .iter()
            .any(|pair| matches!(pair.kind, PairKind::SelfCollision { .. })));
    }

    #[test]
    fn margin_marks_near_misses_as_collisions() {
        let robot = robots::arm6();
        let ee = fk(&robot, &robot.home()).expect("fk").ee_pose.translation;
        let world = CollisionWorld::new(vec![WorldObject::fixed(
            "near",
            Shape::sphere(0.1),
            Transform::from_translation(ee + Vec3::new(0.5, 0.0, 0.0)),
        )
        .expect("object")])
        .expect("world");
        let exact = world
            .check_robot(&robot, &robot.home(), CollisionOptions::default())
            .expect("check");
        assert!(!exact.colliding);
        let inflated = world
            .check_robot(
                &robot,
                &robot.home(),
                CollisionOptions {
                    margin: 0.5,
                    ..CollisionOptions::default()
                },
            )
            .expect("check");
        assert!(inflated.colliding);
    }

    #[test]
    fn malformed_configurations_are_rejected() {
        let robot = robots::arm6();
        let world = CollisionWorld::empty();
        assert!(world.check_robot(&robot, &[], CollisionOptions::default()).is_err());
        assert!(world
            .check_robot(&robot, &[f64::NAN; 6], CollisionOptions::default())
            .is_err());
        assert!(world
            .check_robot_at_time(&robot, &robot.home(), f64::NAN, CollisionOptions::default())
            .is_err());
    }

    #[test]
    fn sampled_times_are_conservative_for_motion() {
        let robot = robots::arm6();
        let ee = fk(&robot, &robot.home()).expect("fk").ee_pose.translation;
        let world = CollisionWorld::new(vec![WorldObject::moving(
            "sweep",
            Shape::sphere(0.1),
            Transform::from_translation(ee - Vec3::new(2.0, 0.0, 0.0)),
            Vec3::new(2.0, 0.0, 0.0),
        )
        .expect("object")])
        .expect("world");
        let report = world
            .sample_at_times(
                &robot,
                &robot.home(),
                &[0.0, 0.5, 1.0],
                CollisionOptions::default(),
            )
            .expect("sample");
        assert!(report.colliding);
        assert!(report.checked_pairs > 0);
    }
}

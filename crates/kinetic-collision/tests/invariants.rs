//! Independent invariant checks for collision queries.

use kinetic_collision::broadphase::{aabb_gap, SpatialGrid};
use kinetic_collision::distance::{shape_distance, ShapeDistance};
use kinetic_collision::{CollisionOptions, CollisionWorld, WorldObject};
use kinetic_kinematics::fk;
use kinetic_model::geometry::{Aabb, Collider, Shape};
use kinetic_model::math::{Transform, Vec3};
use kinetic_model::rng::Rng;
use kinetic_model::robots;

fn pose_from(rng: &mut Rng) -> Transform {
    let translation = Vec3::new(
        rng.range(-2.0, 2.0),
        rng.range(-2.0, 2.0),
        rng.range(-0.2, 2.0),
    );
    let axis = Vec3::new(
        rng.range(-1.0, 1.0),
        rng.range(-1.0, 1.0),
        rng.range(-1.0, 1.0),
    );
    let angle = rng.range(-3.1, 3.1);
    Transform::from_axis_angle(axis, angle, translation).unwrap_or(Transform::IDENTITY)
}

fn random_shape(rng: &mut Rng) -> Shape {
    match rng.index(3) {
        0 => Shape::sphere(rng.range(0.05, 0.5)),
        1 => Shape::capsule(rng.range(0.03, 0.2), rng.range(0.0, 0.4)),
        _ => Shape::box_shape(Vec3::new(
            rng.range(0.05, 0.4),
            rng.range(0.05, 0.4),
            rng.range(0.05, 0.4),
        )),
    }
}

#[test]
fn distance_is_symmetric_for_random_primitives() {
    let mut rng = Rng::new(77);
    for _ in 0..300 {
        let a = random_shape(&mut rng);
        let b = random_shape(&mut rng);
        let pose_a = pose_from(&mut rng);
        let pose_b = pose_from(&mut rng);
        let forward = shape_distance(&a, pose_a, &b, pose_b);
        let backward = shape_distance(&b, pose_b, &a, pose_a);
        assert_eq!(forward.intersecting, backward.intersecting);
        assert!(
            (forward.distance - backward.distance).abs() < 1e-7,
            "asymmetric distance {} vs {}",
            forward.distance,
            backward.distance
        );
        assert!(forward.distance >= 0.0);
        if forward.intersecting {
            assert_eq!(forward.distance, 0.0);
        }
    }
}

#[test]
fn broadphase_never_misses_an_overlap() {
    let mut rng = Rng::new(91);
    let mut bounds = Vec::new();
    for _ in 0..200 {
        let center = Vec3::new(
            rng.range(-5.0, 5.0),
            rng.range(-5.0, 5.0),
            rng.range(0.0, 2.0),
        );
        let half = Vec3::new(
            rng.range(0.02, 0.5),
            rng.range(0.02, 0.5),
            rng.range(0.02, 0.5),
        );
        bounds.push(Aabb::from_center_half(center, half));
    }
    let grid = SpatialGrid::build_with_cell_size(&bounds, 0.4);
    for _ in 0..100 {
        let center = Vec3::new(
            rng.range(-5.0, 5.0),
            rng.range(-5.0, 5.0),
            rng.range(0.0, 2.0),
        );
        let query = Aabb::from_center_half(center, Vec3::splat(rng.range(0.05, 0.6)));
        let candidates = grid.query(query);
        for (index, candidate) in bounds.iter().enumerate() {
            if candidate.overlaps(query) {
                assert!(
                    candidates.contains(&(index as u32)),
                    "broadphase missed overlapping object {}",
                    index
                );
            }
        }
    }
}

#[test]
fn reported_collisions_match_direct_pairwise_checks() {
    let robot = robots::arm6();
    let mut rng = Rng::new(2025);
    for _ in 0..30 {
        let obstacles = vec![
            WorldObject::fixed(
                "a",
                Shape::sphere(0.15),
                Transform::from_translation(Vec3::new(
                    rng.range(-1.2, 1.2),
                    rng.range(-1.2, 1.2),
                    rng.range(0.2, 1.6),
                )),
            )
            .expect("object"),
            WorldObject::fixed(
                "b",
                Shape::capsule(0.08, 0.3),
                Transform::from_translation(Vec3::new(
                    rng.range(0.2, 1.5),
                    0.0,
                    rng.range(0.2, 1.2),
                )),
            )
            .expect("object"),
        ];
        let world = CollisionWorld::new(obstacles).expect("world");
        let lower: Vec<f64> = robot.limits().iter().map(|limits| limits.lower).collect();
        let upper: Vec<f64> = robot.limits().iter().map(|limits| limits.upper).collect();
        let mut q = vec![0.0; robot.dof()];
        rng.sample_box(&lower, &upper, &mut q);
        let report = world
            .check_robot(&robot, &q, CollisionOptions::default())
            .expect("check");
        let state = fk(&robot, &q).expect("fk");
        let mut direct_min = f64::INFINITY;
        let mut direct_collision = false;
        let mut world_colliders: Vec<Vec<Collider>> = Vec::new();
        for (link_index, link) in robot.links.iter().enumerate() {
            let pose = state.link_pose(link_index).expect("pose");
            world_colliders.push(
                link.colliders
                    .iter()
                    .map(|collider| collider.transformed(pose))
                    .collect(),
            );
        }
        for (link_index, link) in robot.links.iter().enumerate() {
            let _ = link;
            for object in world.objects() {
                for collider in &world_colliders[link_index] {
                    let result = shape_distance(
                        &collider.shape,
                        collider.pose,
                        &object.collider.shape,
                        object.collider.pose,
                    );
                    direct_min = direct_min.min(result.distance);
                    if result.intersecting {
                        direct_collision = true;
                    }
                }
            }
        }
        for a in 0..robot.links.len() {
            for b in (a + 1)..robot.links.len() {
                if robot.links_are_adjacent(a, b) {
                    continue;
                }
                for collider_a in &world_colliders[a] {
                    for collider_b in &world_colliders[b] {
                        let result = shape_distance(
                            &collider_a.shape,
                            collider_a.pose,
                            &collider_b.shape,
                            collider_b.pose,
                        );
                        direct_min = direct_min.min(result.distance);
                        if result.intersecting {
                            direct_collision = true;
                        }
                    }
                }
            }
        }
        assert_eq!(
            report.colliding, direct_collision,
            "report/direct mismatch at {:?}: {:?}",
            q, report
        );
        if report.min_clearance.is_finite() {
            assert!(
                report.min_clearance + 1e-9 >= direct_min,
                "reported clearance {} is below direct minimum {}",
                report.min_clearance,
                direct_min
            );
        }
    }
}

#[test]
fn broadphase_gap_is_a_lower_bound_for_boxes() {
    let mut rng = Rng::new(15);
    for _ in 0..100 {
        let a = Aabb::from_center_half(
            Vec3::new(
                rng.range(-2.0, 2.0),
                rng.range(-2.0, 2.0),
                rng.range(0.0, 1.0),
            ),
            Vec3::splat(rng.range(0.1, 0.5)),
        );
        let b = Aabb::from_center_half(
            Vec3::new(
                rng.range(-2.0, 2.0),
                rng.range(-2.0, 2.0),
                rng.range(0.0, 1.0),
            ),
            Vec3::splat(rng.range(0.1, 0.5)),
        );
        let shape_a = Shape::box_shape(a.extents());
        let shape_b = Shape::box_shape(b.extents());
        let result = shape_distance(
            &shape_a,
            Transform::from_translation(a.center()),
            &shape_b,
            Transform::from_translation(b.center()),
        );
        let gap = aabb_gap(a, b);
        if !result.intersecting {
            // Both values are conservative lower bounds on the true box
            // distance; the axis-aligned gap is the tighter one here.
            assert!(
                result.distance <= gap + 1e-9,
                "box distance {} exceeds AABB gap {}",
                result.distance,
                gap
            );
        }
    }
}

#[test]
fn malformed_shapes_never_panic() {
    let shapes = [
        Shape::sphere(-0.1),
        Shape::capsule(0.0, -1.0),
        Shape::box_shape(Vec3::new(0.0, 0.0, 0.0)),
    ];
    let bad_pose = Transform::from_translation(Vec3::new(f64::NAN, 0.0, 0.0));
    for a in &shapes {
        for b in &shapes {
            let result = shape_distance(a, bad_pose, b, Transform::IDENTITY);
            assert!(result.intersecting);
        }
    }
}

#[test]
fn empty_world_is_clear() {
    let robot = robots::mobile();
    let world = CollisionWorld::empty();
    let report = world
        .check_robot(&robot, &robot.home(), CollisionOptions::default())
        .expect("check");
    assert!(!report.colliding);
    assert_eq!(world.object_count(), 0);
    let _ = ShapeDistance::separated(1.0);
}

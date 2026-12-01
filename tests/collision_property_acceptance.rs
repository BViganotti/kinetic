//! Property checks for primitive collision distances and malformed inputs.

use kinetic_collision::distance::shape_distance;
use kinetic_model::geometry::Shape;
use kinetic_model::math::{Transform, Vec3};
use kinetic_model::rng::Rng;

fn random_shape(rng: &mut Rng) -> Shape {
    match rng.index(4) {
        0 => Shape::sphere(rng.range(0.02, 0.6)),
        1 => Shape::capsule(rng.range(0.02, 0.3), rng.range(0.0, 0.5)),
        2 => Shape::box_shape(Vec3::new(
            rng.range(0.02, 0.5),
            rng.range(0.02, 0.5),
            rng.range(0.02, 0.5),
        )),
        _ => Shape::mesh(
            kinetic_model::geometry::Mesh::box_mesh(Vec3::new(
                rng.range(0.05, 0.3),
                rng.range(0.05, 0.3),
                rng.range(0.05, 0.3),
            ))
            .expect("mesh"),
        ),
    }
}

fn random_pose(rng: &mut Rng) -> Transform {
    let axis = Vec3::new(
        rng.range(-1.0, 1.0),
        rng.range(-1.0, 1.0),
        rng.range(-1.0, 1.0),
    );
    let angle = rng.range(-3.1, 3.1);
    Transform::from_axis_angle(
        axis,
        angle,
        Vec3::new(
            rng.range(-2.0, 2.0),
            rng.range(-2.0, 2.0),
            rng.range(-1.0, 2.0),
        ),
    )
    .unwrap_or(Transform::IDENTITY)
}

#[test]
fn thousand_random_shape_pairs_are_symmetric_and_finite() {
    let mut rng = Rng::new(0xc0111d);
    for _ in 0..1_000 {
        let a = random_shape(&mut rng);
        let b = random_shape(&mut rng);
        let pose_a = random_pose(&mut rng);
        let pose_b = random_pose(&mut rng);
        let forward = shape_distance(&a, pose_a, &b, pose_b);
        let backward = shape_distance(&b, pose_b, &a, pose_a);
        assert_eq!(forward.intersecting, backward.intersecting);
        assert!(forward.distance.is_finite() || forward.intersecting);
        assert!(forward.distance >= 0.0);
        assert!((forward.distance - backward.distance).abs() < 1e-6);
    }
}

#[test]
fn malformed_shapes_and_poses_do_not_panic() {
    let mut rng = Rng::new(0xdead_5eed);
    let malformed = [
        Shape::sphere(-1.0),
        Shape::capsule(0.0, -1.0),
        Shape::box_shape(Vec3::new(0.0, 0.0, 0.0)),
        Shape::mesh(
            kinetic_model::geometry::Mesh::new(
                vec![Vec3::ZERO, Vec3::UNIT_X, Vec3::UNIT_Y],
                vec![[0, 1, 2]],
            )
            .expect("mesh"),
        ),
    ];
    let bad_poses = [
        Transform::from_translation(Vec3::splat(f64::NAN)),
        Transform::from_translation(Vec3::splat(f64::INFINITY)),
        Transform::new(
            kinetic_model::math::Mat3::from_cols(Vec3::ZERO, Vec3::ZERO, Vec3::ZERO),
            Vec3::ZERO,
        ),
    ];
    for _ in 0..500 {
        let a = &malformed[rng.index(malformed.len())];
        let b = &malformed[rng.index(malformed.len())];
        let pose_a = bad_poses[rng.index(bad_poses.len())];
        let pose_b = bad_poses[rng.index(bad_poses.len())];
        let result = shape_distance(a, pose_a, b, pose_b);
        assert!(result.distance.is_finite());
    }
}

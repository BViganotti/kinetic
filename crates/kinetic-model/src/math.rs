//! Small, dependency-free vector and transform math.
//!
//! All types are `Copy` and use `f64`. Operations that could silently produce
//! invalid directions (normalizing a zero vector, inverting a singular matrix)
//! return `Option` or are validated by callers. No operation panics on numeric
//! input.

use std::ops::{Add, AddAssign, Div, Mul, Neg, Sub, SubAssign};

/// A 3D vector in meters (positions) or unitless direction space.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3 {
    pub const ZERO: Vec3 = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
    pub const UNIT_X: Vec3 = Vec3 { x: 1.0, y: 0.0, z: 0.0 };
    pub const UNIT_Y: Vec3 = Vec3 { x: 0.0, y: 1.0, z: 0.0 };
    pub const UNIT_Z: Vec3 = Vec3 { x: 0.0, y: 0.0, z: 1.0 };

    pub const fn new(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3 { x, y, z }
    }

    pub const fn splat(value: f64) -> Vec3 {
        Vec3 { x: value, y: value, z: value }
    }

    pub fn dot(self, other: Vec3) -> f64 {
        self.x * other.x + self.y * other.y + self.z * other.z
    }

    pub fn cross(self, other: Vec3) -> Vec3 {
        Vec3 {
            x: self.y * other.z - self.z * other.y,
            y: self.z * other.x - self.x * other.z,
            z: self.x * other.y - self.y * other.x,
        }
    }

    pub fn norm_squared(self) -> f64 {
        self.dot(self)
    }

    pub fn norm(self) -> f64 {
        self.norm_squared().sqrt()
    }

    /// Returns a unit vector, or `None` for a zero, non-finite or denormal
    /// direction.
    pub fn normalized(self) -> Option<Vec3> {
        if !self.is_finite() {
            return None;
        }
        let length = self.norm();
        if length <= f64::MIN_POSITIVE || !length.is_finite() {
            return None;
        }
        Some(self / length)
    }

    /// Normalizes, falling back to `fallback` for degenerate vectors.
    pub fn normalized_or(self, fallback: Vec3) -> Vec3 {
        self.normalized().unwrap_or(fallback)
    }

    pub fn distance(self, other: Vec3) -> f64 {
        (self - other).norm()
    }

    pub fn distance_squared(self, other: Vec3) -> f64 {
        (self - other).norm_squared()
    }

    pub fn lerp(self, other: Vec3, t: f64) -> Vec3 {
        self + (other - self) * t
    }

    pub fn abs(self) -> Vec3 {
        Vec3::new(self.x.abs(), self.y.abs(), self.z.abs())
    }

    pub fn min(self, other: Vec3) -> Vec3 {
        Vec3::new(self.x.min(other.x), self.y.min(other.y), self.z.min(other.z))
    }

    pub fn max(self, other: Vec3) -> Vec3 {
        Vec3::new(self.x.max(other.x), self.y.max(other.y), self.z.max(other.z))
    }

    pub fn max_component(self) -> f64 {
        self.x.max(self.y).max(self.z)
    }

    pub fn min_component(self) -> f64 {
        self.x.min(self.y).min(self.z)
    }

    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }

    /// A vector orthogonal to `self`, or `None` for a degenerate input.
    pub fn any_orthogonal(self) -> Option<Vec3> {
        let axis = self.normalized()?;
        let helper = if axis.x.abs() < 0.9 { Vec3::UNIT_X } else { Vec3::UNIT_Y };
        axis.cross(helper).normalized()
    }
}

impl Add for Vec3 {
    type Output = Vec3;
    fn add(self, other: Vec3) -> Vec3 {
        Vec3::new(self.x + other.x, self.y + other.y, self.z + other.z)
    }
}

impl Sub for Vec3 {
    type Output = Vec3;
    fn sub(self, other: Vec3) -> Vec3 {
        Vec3::new(self.x - other.x, self.y - other.y, self.z - other.z)
    }
}

impl Mul<f64> for Vec3 {
    type Output = Vec3;
    fn mul(self, scalar: f64) -> Vec3 {
        Vec3::new(self.x * scalar, self.y * scalar, self.z * scalar)
    }
}

impl Mul<Vec3> for f64 {
    type Output = Vec3;
    fn mul(self, vector: Vec3) -> Vec3 {
        vector * self
    }
}

impl Div<f64> for Vec3 {
    type Output = Vec3;
    fn div(self, scalar: f64) -> Vec3 {
        Vec3::new(self.x / scalar, self.y / scalar, self.z / scalar)
    }
}

impl Neg for Vec3 {
    type Output = Vec3;
    fn neg(self) -> Vec3 {
        Vec3::new(-self.x, -self.y, -self.z)
    }
}

impl AddAssign for Vec3 {
    fn add_assign(&mut self, other: Vec3) {
        *self = *self + other;
    }
}

impl SubAssign for Vec3 {
    fn sub_assign(&mut self, other: Vec3) {
        *self = *self - other;
    }
}

/// A 2D vector used by planar mobile-base states and footprints.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec2 {
    pub x: f64,
    pub y: f64,
}

impl Vec2 {
    pub const ZERO: Vec2 = Vec2 { x: 0.0, y: 0.0 };
    pub const UNIT_X: Vec2 = Vec2 { x: 1.0, y: 0.0 };
    pub const UNIT_Y: Vec2 = Vec2 { x: 0.0, y: 1.0 };

    pub const fn new(x: f64, y: f64) -> Vec2 {
        Vec2 { x, y }
    }

    pub fn dot(self, other: Vec2) -> f64 {
        self.x * other.x + self.y * other.y
    }

    /// The scalar z component of the 3D cross product.
    pub fn cross(self, other: Vec2) -> f64 {
        self.x * other.y - self.y * other.x
    }

    pub fn norm_squared(self) -> f64 {
        self.dot(self)
    }

    pub fn norm(self) -> f64 {
        self.norm_squared().sqrt()
    }

    pub fn normalized(self) -> Option<Vec2> {
        if !self.is_finite() {
            return None;
        }
        let length = self.norm();
        if length <= f64::MIN_POSITIVE || !length.is_finite() {
            return None;
        }
        Some(self / length)
    }

    pub fn rotate(self, angle: f64) -> Vec2 {
        let (sin, cos) = angle.sin_cos();
        Vec2::new(self.x * cos - self.y * sin, self.x * sin + self.y * cos)
    }

    pub fn perp(self) -> Vec2 {
        Vec2::new(-self.y, self.x)
    }

    pub fn distance(self, other: Vec2) -> f64 {
        (self - other).norm()
    }

    pub fn lerp(self, other: Vec2, t: f64) -> Vec2 {
        self + (other - self) * t
    }

    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite()
    }

    pub fn angle(self) -> f64 {
        self.y.atan2(self.x)
    }
}

impl Add for Vec2 {
    type Output = Vec2;
    fn add(self, other: Vec2) -> Vec2 {
        Vec2::new(self.x + other.x, self.y + other.y)
    }
}

impl Sub for Vec2 {
    type Output = Vec2;
    fn sub(self, other: Vec2) -> Vec2 {
        Vec2::new(self.x - other.x, self.y - other.y)
    }
}

impl Mul<f64> for Vec2 {
    type Output = Vec2;
    fn mul(self, scalar: f64) -> Vec2 {
        Vec2::new(self.x * scalar, self.y * scalar)
    }
}

impl Div<f64> for Vec2 {
    type Output = Vec2;
    fn div(self, scalar: f64) -> Vec2 {
        Vec2::new(self.x / scalar, self.y / scalar)
    }
}

impl Neg for Vec2 {
    type Output = Vec2;
    fn neg(self) -> Vec2 {
        Vec2::new(-self.x, -self.y)
    }
}

/// A 3x3 rotation matrix stored as three column vectors.
///
/// Only orthonormal matrices represent rotations. Helpers that build matrices
/// from angles produce orthonormal values up to floating-point rounding.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mat3 {
    pub x: Vec3,
    pub y: Vec3,
    pub z: Vec3,
}

impl Mat3 {
    pub const IDENTITY: Mat3 = Mat3 {
        x: Vec3::UNIT_X,
        y: Vec3::UNIT_Y,
        z: Vec3::UNIT_Z,
    };

    pub const fn from_cols(x: Vec3, y: Vec3, z: Vec3) -> Mat3 {
        Mat3 { x, y, z }
    }

    pub fn from_rows(r0: Vec3, r1: Vec3, r2: Vec3) -> Mat3 {
        Mat3 {
            x: Vec3::new(r0.x, r1.x, r2.x),
            y: Vec3::new(r0.y, r1.y, r2.y),
            z: Vec3::new(r0.z, r1.z, r2.z),
        }
    }

    /// Rotation about an arbitrary axis. Degenerate axes yield the identity.
    pub fn from_axis_angle(axis: Vec3, angle: f64) -> Mat3 {
        Self::try_from_axis_angle(axis, angle).unwrap_or(Mat3::IDENTITY)
    }

    /// Rotation about an arbitrary axis, or `None` for a degenerate axis.
    pub fn try_from_axis_angle(axis: Vec3, angle: f64) -> Option<Mat3> {
        if !angle.is_finite() {
            return None;
        }
        let unit = axis.normalized()?;
        let (sin, cos) = angle.sin_cos();
        let t = 1.0 - cos;
        Some(Mat3 {
            x: Vec3::new(
                cos + unit.x * unit.x * t,
                unit.y * unit.x * t + unit.z * sin,
                unit.z * unit.x * t - unit.y * sin,
            ),
            y: Vec3::new(
                unit.x * unit.y * t - unit.z * sin,
                cos + unit.y * unit.y * t,
                unit.z * unit.y * t + unit.x * sin,
            ),
            z: Vec3::new(
                unit.x * unit.z * t + unit.y * sin,
                unit.y * unit.z * t - unit.x * sin,
                cos + unit.z * unit.z * t,
            ),
        })
    }

    /// Intrinsic roll/pitch/yaw, i.e. `Rz(yaw) * Ry(pitch) * Rx(roll)`.
    pub fn from_euler_rpy(roll: f64, pitch: f64, yaw: f64) -> Mat3 {
        Mat3::from_axis_angle(Vec3::UNIT_Z, yaw)
            * Mat3::from_axis_angle(Vec3::UNIT_Y, pitch)
            * Mat3::from_axis_angle(Vec3::UNIT_X, roll)
    }

    pub fn transpose(self) -> Mat3 {
        Mat3::from_rows(self.x, self.y, self.z)
    }

    pub fn mul_vec(self, vector: Vec3) -> Vec3 {
        self.x * vector.x + self.y * vector.y + self.z * vector.z
    }

    pub fn mul_mat(self, other: Mat3) -> Mat3 {
        Mat3::from_cols(
            self.mul_vec(other.x),
            self.mul_vec(other.y),
            self.mul_vec(other.z),
        )
    }

    pub fn determinant(self) -> f64 {
        self.x.dot(self.y.cross(self.z))
    }

    /// Inverse via the adjugate. Returns `None` when the determinant is too
    /// small to invert safely.
    pub fn inverse(self) -> Option<Mat3> {
        let det = self.determinant();
        if !det.is_finite() || det.abs() <= 1e-12 {
            return None;
        }
        let inv_det = 1.0 / det;
        let column = |v: Vec3| v * inv_det;
        let x = column(self.y.cross(self.z));
        let y = column(self.z.cross(self.x));
        let z = column(self.x.cross(self.y));
        Some(Mat3::from_rows(x, y, z))
    }

    /// Gram-Schmidt re-orthonormalization. Returns `None` for a degenerate or
    /// non-finite basis.
    pub fn orthonormalized(self) -> Option<Mat3> {
        let x = self.x.normalized()?;
        let y_raw = self.y - x * self.y.dot(x);
        let y = y_raw.normalized()?;
        let z = x.cross(y);
        if z.norm_squared() < 0.5 {
            return None;
        }
        Some(Mat3::from_cols(x, y, z))
    }

    /// Maximum absolute difference against another matrix.
    pub fn max_abs_difference(self, other: Mat3) -> f64 {
        let columns = [
            (self.x - other.x),
            (self.y - other.y),
            (self.z - other.z),
        ];
        columns
            .iter()
            .map(|v| v.abs().max_component())
            .fold(0.0, f64::max)
    }

    /// Applies the rotation angle of this matrix to a vector, useful in tests.
    pub fn trace(self) -> f64 {
        self.x.x + self.y.y + self.z.z
    }

    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }

    /// Closest rotation matrix via a small number of Gram-Schmidt passes.
    pub fn nearest_rotation(self) -> Mat3 {
        let mut current = self;
        for _ in 0..4 {
            match current.orthonormalized() {
                Some(next) => current = next,
                None => return Mat3::IDENTITY,
            }
        }
        current
    }
}

impl Mul<Vec3> for Mat3 {
    type Output = Vec3;
    fn mul(self, vector: Vec3) -> Vec3 {
        self.mul_vec(vector)
    }
}

impl Mul<Mat3> for Mat3 {
    type Output = Mat3;
    fn mul(self, other: Mat3) -> Mat3 {
        self.mul_mat(other)
    }
}

impl Mul<f64> for Mat3 {
    type Output = Mat3;
    fn mul(self, scalar: f64) -> Mat3 {
        Mat3::from_cols(self.x * scalar, self.y * scalar, self.z * scalar)
    }
}

/// Wraps an angle to `[-pi, pi)`.
pub fn wrap_angle(angle: f64) -> f64 {
    if !angle.is_finite() {
        return 0.0;
    }
    let two_pi = std::f64::consts::TAU;
    let wrapped = angle - two_pi * ((angle + std::f64::consts::PI) / two_pi).floor();
    if wrapped >= std::f64::consts::PI {
        wrapped - two_pi
    } else {
        wrapped
    }
}

/// Shortest signed angular difference `to - from`, in `[-pi, pi]`.
pub fn angle_difference(from: f64, to: f64) -> f64 {
    wrap_angle(to - from)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-12
    }

    #[test]
    fn vector_arithmetic() {
        let a = Vec3::new(1.0, 2.0, 3.0);
        let b = Vec3::new(-1.0, 0.5, 2.0);
        assert_eq!(a + b, Vec3::new(0.0, 2.5, 5.0));
        assert_eq!(a - b, Vec3::new(2.0, 1.5, 1.0));
        assert_eq!(a * 2.0, Vec3::new(2.0, 4.0, 6.0));
        assert_eq!(a / 2.0, Vec3::new(0.5, 1.0, 1.5));
        assert_eq!(-a, Vec3::new(-1.0, -2.0, -3.0));
    }

    #[test]
    fn dot_and_cross_identities() {
        let a = Vec3::new(1.0, 2.0, 3.0);
        let b = Vec3::new(4.0, -5.0, 6.0);
        assert!(close(a.dot(b), 12.0));
        assert!(close(a.dot(a.cross(b)), 0.0));
        assert!(close(b.dot(a.cross(b)), 0.0));
        assert_eq!(Vec3::UNIT_X.cross(Vec3::UNIT_Y), Vec3::UNIT_Z);
    }

    #[test]
    fn normalization_handles_degenerate_input() {
        assert_eq!(Vec3::ZERO.normalized(), None);
        assert_eq!(Vec3::new(f64::NAN, 0.0, 0.0).normalized(), None);
        let unit = Vec3::new(3.0, 4.0, 0.0).normalized().expect("nonzero");
        assert!(close(unit.norm(), 1.0));
        assert_eq!(Vec3::ZERO.normalized_or(Vec3::UNIT_Z), Vec3::UNIT_Z);
    }

    #[test]
    fn distances_and_lerp() {
        let a = Vec3::new(1.0, 0.0, 0.0);
        let b = Vec3::new(4.0, 4.0, 0.0);
        assert!(close(a.distance(b), 5.0));
        assert!(close(a.distance_squared(b), 25.0));
        assert_eq!(a.lerp(b, 0.0), a);
        assert_eq!(a.lerp(b, 1.0), b);
        assert_eq!(a.lerp(b, 0.5), Vec3::new(2.5, 2.0, 0.0));
    }

    #[test]
    fn component_helpers_and_bounds() {
        let v = Vec3::new(-2.0, 3.0, -4.0);
        assert_eq!(v.abs(), Vec3::new(2.0, 3.0, 4.0));
        assert_eq!(v.min(Vec3::ZERO), Vec3::new(-2.0, 0.0, -4.0));
        assert_eq!(v.max(Vec3::ZERO), Vec3::new(0.0, 3.0, 0.0));
        assert_eq!(v.max_component(), 3.0);
        assert_eq!(v.min_component(), -4.0);
        assert!(v.is_finite());
        assert!(!Vec3::new(0.0, f64::INFINITY, 0.0).is_finite());
    }

    #[test]
    fn orthogonal_helper_is_orthogonal() {
        for axis in [Vec3::UNIT_X, Vec3::UNIT_Y, Vec3::UNIT_Z, Vec3::new(1.0, 1.0, 0.5)] {
            let orthogonal = axis.any_orthogonal().expect("nonzero");
            assert!(orthogonal.dot(axis).abs() < 1e-12);
            assert!((orthogonal.norm() - 1.0).abs() < 1e-12);
        }
        assert_eq!(Vec3::ZERO.any_orthogonal(), None);
    }

    #[test]
    fn vec2_rotation_and_cross() {
        let v = Vec2::new(1.0, 0.0);
        let rotated = v.rotate(std::f64::consts::FRAC_PI_2);
        assert!(close(rotated.x, 0.0) && close(rotated.y, 1.0));
        assert!(close(Vec2::UNIT_X.cross(Vec2::UNIT_Y), 1.0));
        assert_eq!(Vec2::UNIT_X.perp(), Vec2::UNIT_Y);
        assert_eq!(Vec2::ZERO.normalized(), None);
        assert!(close(Vec2::new(3.0, 4.0).norm(), 5.0));
    }

    #[test]
    fn angle_wrapping() {
        let pi = std::f64::consts::PI;
        assert!(close(wrap_angle(0.0), 0.0));
        assert!(close(wrap_angle(pi), -pi));
        assert!(close(wrap_angle(3.0 * pi), -pi));
        assert!(close(wrap_angle(2.0 * pi + 0.5), 0.5));
        assert!(close(angle_difference(0.1, -0.1), -0.2));
        assert_eq!(wrap_angle(f64::NAN), 0.0);
    }

    fn assert_matrix_close(a: Mat3, b: Mat3) {
        assert!(a.max_abs_difference(b) < 1e-12, "{:?} vs {:?}", a, b);
    }

    #[test]
    fn rotation_about_axes() {
        let half_turn = Mat3::from_axis_angle(Vec3::UNIT_Z, std::f64::consts::PI);
        let rotated = half_turn.mul_vec(Vec3::UNIT_X);
        assert!(close(rotated.x, -1.0) && close(rotated.y, 0.0));
        let quarter = Mat3::from_axis_angle(Vec3::UNIT_Z, std::f64::consts::FRAC_PI_2);
        let rotated = quarter.mul_vec(Vec3::UNIT_X);
        assert!(close(rotated.x, 0.0) && close(rotated.y, 1.0));
        assert_eq!(Mat3::from_axis_angle(Vec3::ZERO, 1.0), Mat3::IDENTITY);
        assert_eq!(Mat3::try_from_axis_angle(Vec3::ZERO, 1.0), None);
        assert_eq!(
            Mat3::try_from_axis_angle(Vec3::UNIT_X, f64::NAN),
            None
        );
    }

    #[test]
    fn rotation_is_orthonormal_with_unit_determinant() {
        let rotation = Mat3::from_euler_rpy(0.3, -0.8, 1.2);
        assert!((rotation.determinant() - 1.0).abs() < 1e-12);
        assert_matrix_close(rotation * rotation.transpose(), Mat3::IDENTITY);
        let vector = Vec3::new(0.3, -1.2, 2.0);
        assert!((rotation.mul_vec(vector).norm() - vector.norm()).abs() < 1e-12);
    }

    #[test]
    fn inverse_inverts() {
        let rotation = Mat3::from_euler_rpy(-0.4, 0.2, 2.1);
        let inverse = rotation.inverse().expect("rotation invertible");
        assert_matrix_close(rotation * inverse, Mat3::IDENTITY);
        assert_eq!(Mat3::from_cols(Vec3::ZERO, Vec3::UNIT_Y, Vec3::UNIT_Z).inverse(), None);
    }

    #[test]
    fn euler_order_is_rpy() {
        let roll = Mat3::from_axis_angle(Vec3::UNIT_X, 0.2);
        let pitch = Mat3::from_axis_angle(Vec3::UNIT_Y, -0.3);
        let yaw = Mat3::from_axis_angle(Vec3::UNIT_Z, 0.4);
        assert_matrix_close(Mat3::from_euler_rpy(0.2, -0.3, 0.4), yaw * pitch * roll);
    }

    #[test]
    fn orthonormalization_repairs_drift() {
        let drifted = Mat3::from_cols(
            Vec3::new(1.001, 0.0, 0.0),
            Vec3::new(0.0, 0.999, 0.01),
            Vec3::new(0.0, 0.0, 1.0),
        );
        let repaired = drifted.orthonormalized().expect("recoverable");
        assert!((repaired.determinant() - 1.0).abs() < 1e-12);
        assert!((repaired.x.norm() - 1.0).abs() < 1e-12);
        assert!(repaired.x.dot(repaired.y).abs() < 1e-12);
        assert_eq!(
            Mat3::from_cols(Vec3::ZERO, Vec3::ZERO, Vec3::ZERO).orthonormalized(),
            None
        );
    }

    #[test]
    fn mat3_construction_helpers() {
        let rows = Mat3::from_rows(
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(4.0, 5.0, 6.0),
            Vec3::new(7.0, 8.0, 9.0),
        );
        assert_eq!(rows.x, Vec3::new(1.0, 4.0, 7.0));
        assert_eq!(rows.transpose().x, Vec3::new(1.0, 2.0, 3.0));
        assert!(close(rows.trace(), 15.0));
        assert!(Mat3::IDENTITY.is_finite());
    }
}

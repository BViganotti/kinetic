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
}

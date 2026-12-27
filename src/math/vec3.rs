use std::ops::{Add, AddAssign, Mul, MulAssign, Neg, Sub, SubAssign};

// World axes: x and y are the ground, z is up
#[derive(Clone, Copy)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3 {
    pub fn new(x: f64, y: f64, z: f64) -> Self {
        return Vec3 { x: x, y: y, z: z };
    }

    pub fn zeros() -> Self {
        return Vec3::new(0.0, 0.0, 0.0);
    }

    pub fn magnitude(&self) -> f64 {
        let mag_squared: f64 = self.x * self.x + self.y * self.y + self.z * self.z;
        return mag_squared.sqrt();
    }

    pub fn normalize(&self) -> Self {
        let mag: f64 = self.magnitude();
        if mag == 0.0 {
            return Vec3::zeros();
        } else {
            return Vec3::new(self.x / mag, self.y / mag, self.z / mag);
        }
    }

    pub fn dot(&self, other: Self) -> f64 {
        return self.x * other.x + self.y * other.y + self.z * other.z;
    }

    pub fn cross(&self, other: Self) -> Self {
        let x: f64 = self.y * other.z - self.z * other.y;
        let y: f64 = self.z * other.x - self.x * other.z;
        let z: f64 = self.x * other.y - self.y * other.x;

        return Vec3::new(x, y, z);
    }
}

impl Add<Vec3> for Vec3 {
    type Output = Self;

    fn add(self, other: Self) -> Self {
        return Vec3::new(self.x + other.x, self.y + other.y, self.z + other.z);
    }
}

impl AddAssign<Vec3> for Vec3 {
    fn add_assign(&mut self, other: Self) {
        *self = Vec3::new(self.x + other.x, self.y + other.y, self.z + other.z);
    }
}

impl Sub<Vec3> for Vec3 {
    type Output = Self;

    fn sub(self, other: Self) -> Self {
        return Vec3::new(self.x - other.x, self.y - other.y, self.z - other.z);
    }
}

impl SubAssign<Vec3> for Vec3 {
    fn sub_assign(&mut self, other: Self) {
        *self = Vec3::new(self.x - other.x, self.y - other.y, self.z - other.z);
    }
}

impl Mul<f64> for Vec3 {
    type Output = Self;

    fn mul(self, other: f64) -> Self {
        return Vec3::new(self.x * other, self.y * other, self.z * other);
    }
}

impl Mul<Vec3> for f64 {
    type Output = Vec3;

    fn mul(self, other: Vec3) -> Vec3 {
        return Vec3::new(self * other.x, self * other.y, self * other.z);
    }
}

impl MulAssign<f64> for Vec3 {
    fn mul_assign(&mut self, other: f64) {
        *self = Vec3::new(self.x * other, self.y * other, self.z * other);
    }
}

impl Neg for Vec3 {
    type Output = Self;
    fn neg(self) -> Self {
        return Vec3::new(-self.x, -self.y, -self.z);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn assert_vec3_eq(v: Vec3, x: f64, y: f64, z: f64) {
        assert_eq!((v.x, v.y, v.z), (x, y, z));
    }

    #[test]
    fn test_vec3_new() {
        let v: Vec3 = Vec3::new(1.0, -2.0, 3.5);
        assert_vec3_eq(v, 1.0, -2.0, 3.5);
    }

    #[test]
    fn test_vec3_zeros() {
        assert_vec3_eq(Vec3::zeros(), 0.0, 0.0, 0.0);
    }

    #[test]
    fn test_vec3_magnitude() {
        let v: Vec3 = Vec3::new(3.0, 4.0, 0.0);
        assert_eq!(v.magnitude(), 5.0);
    }

    #[test]
    fn test_vec3_magnitude_3d_and_zero() {
        assert_eq!(Vec3::new(2.0, -3.0, 6.0).magnitude(), 7.0);
        assert_eq!(Vec3::zeros().magnitude(), 0.0);
    }

    #[test]
    fn test_vec3_clone_copy() {
        let a: Vec3 = Vec3::new(1.0, 2.0, 3.0);
        let b: Vec3 = a; // Copy: `a` is still usable afterwards
        let c: Vec3 = a.clone();
        assert_vec3_eq(a, 1.0, 2.0, 3.0);
        assert_vec3_eq(b, 1.0, 2.0, 3.0);
        assert_vec3_eq(c, 1.0, 2.0, 3.0);
    }

    #[test]
    fn test_vec3_add() {
        let v: Vec3 = Vec3::new(1.0, 2.0, 3.0) + Vec3::new(4.0, -5.0, 0.5);
        assert_vec3_eq(v, 5.0, -3.0, 3.5);
    }

    #[test]
    fn test_vec3_add_assign() {
        let mut v: Vec3 = Vec3::new(1.0, 2.0, 3.0);
        v += Vec3::new(4.0, -5.0, 0.5);
        assert_vec3_eq(v, 5.0, -3.0, 3.5);
    }

    #[test]
    fn test_vec3_sub() {
        let v: Vec3 = Vec3::new(1.0, 2.0, 3.0) - Vec3::new(4.0, -5.0, 0.5);
        assert_vec3_eq(v, -3.0, 7.0, 2.5);
    }

    #[test]
    fn test_vec3_sub_assign() {
        let mut v: Vec3 = Vec3::new(1.0, 2.0, 3.0);
        v -= Vec3::new(4.0, -5.0, 0.5);
        assert_vec3_eq(v, -3.0, 7.0, 2.5);
    }

    #[test]
    fn test_vec3_mul_scalar() {
        let v: Vec3 = Vec3::new(1.0, -2.0, 3.0) * 2.0;
        assert_vec3_eq(v, 2.0, -4.0, 6.0);
    }

    #[test]
    fn test_scalar_mul_vec3() {
        let v: Vec3 = 2.0 * Vec3::new(1.0, -2.0, 3.0);
        assert_vec3_eq(v, 2.0, -4.0, 6.0);
    }

    #[test]
    fn test_vec3_mul_assign() {
        let mut v: Vec3 = Vec3::new(1.0, -2.0, 3.0);
        v *= -0.5;
        assert_vec3_eq(v, -0.5, 1.0, -1.5);
    }

    #[test]
    fn test_vec3_normalize() {
        let v: Vec3 = Vec3::new(3.0, 0.0, 4.0).normalize();
        assert_vec3_eq(v, 0.6, 0.0, 0.8);
    }

    #[test]
    fn test_vec3_normalize_is_unit_length() {
        let v: Vec3 = Vec3::new(2.0, -3.0, 6.0).normalize();
        assert!((v.magnitude() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn test_vec3_normalize_zero_is_zero() {
        assert_vec3_eq(Vec3::zeros().normalize(), 0.0, 0.0, 0.0);
    }

    #[test]
    fn test_vec3_dot() {
        let d: f64 = Vec3::new(1.0, 2.0, 3.0).dot(Vec3::new(4.0, -5.0, 6.0));
        assert_eq!(d, 12.0);
    }

    #[test]
    fn test_vec3_dot_perpendicular_is_zero() {
        let d: f64 = Vec3::new(1.0, 0.0, 0.0).dot(Vec3::new(0.0, 0.0, 1.0));
        assert_eq!(d, 0.0);
    }

    #[test]
    fn test_vec3_dot_with_self_is_magnitude_squared() {
        let v: Vec3 = Vec3::new(2.0, -3.0, 6.0);
        assert_eq!(v.dot(v), 49.0);
    }

    #[test]
    fn test_vec3_neg() {
        let v: Vec3 = -Vec3::new(1.0, -2.0, 0.0);
        assert_vec3_eq(v, -1.0, 2.0, -0.0);
    }
}

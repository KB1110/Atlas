use std::ops::{Add, AddAssign, Mul, MulAssign};

// World axes: x and y are the ground, z is up
#[derive(Clone, Copy)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3 {
    pub fn new(x: f64, y: f64, z:f64) -> Self {
        return Vec3 { x: x, y: y, z: z };
    }

    pub fn zeros() -> Self {
        return Vec3::new(0.0, 0.0, 0.0);
    }

    pub fn magnitude(&self) -> f64 {
        let mag_squared: f64 = (self.x * self.x) + (self.y * self.y) + (self.z * self.z);
        return mag_squared.sqrt();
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

impl Mul<f64> for Vec3 {
    type Output = Self;

    fn mul(self, other: f64) -> Self {
        return Vec3::new(self.x * other, self.y * other, self.z * other);
    }
}

impl MulAssign<f64> for Vec3 {
    fn mul_assign(&mut self, other: f64) {
        *self = Vec3::new(self.x * other, self.y * other, self.z * other);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_vec3_magnitude() {
        let v = Vec3::new(3.0, 4.0, 0.0);
        assert_eq!(v.magnitude(), 5.0);
    }
}

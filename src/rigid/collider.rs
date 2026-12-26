use crate::collision::shape::Shape;
use crate::math::vec3::Vec3;

pub struct Collider {
    pub shape: Shape,
    pub offset: Vec3,
    pub elasticity: f64,
    pub enabled: bool,
}

impl Collider {
    pub fn new(shape: Shape) -> Self {
        return Collider {
            shape: shape,
            offset: Vec3::zeros(),
            elasticity: 0.8,
            enabled: true,
        };
    }

    pub fn with_offset(mut self, offset: Vec3) -> Self {
        self.offset = offset;
        return self;
    }

    pub fn with_elasticity(mut self, elasticity: f64) -> Self {
        self.elasticity = elasticity;
        return self;
    }

    pub fn with_enabled(mut self, enabled: bool) -> Self {
        self.enabled = enabled;
        return self;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_collider_new_defaults() {
        let collider: Collider = Collider::new(Shape::Sphere { radius: 1.0 });
        assert_eq!(
            (collider.offset.x, collider.offset.y, collider.offset.z),
            (0.0, 0.0, 0.0)
        );
        assert_eq!(collider.elasticity, 0.8);
        assert!(collider.enabled);
    }

    #[test]
    fn test_collider_new_keeps_shape() {
        let collider: Collider = Collider::new(Shape::Sphere { radius: 2.5 });
        assert!(matches!(collider.shape, Shape::Sphere { radius } if radius == 2.5));
    }

    #[test]
    fn test_collider_new_keeps_plane_shape() {
        let collider: Collider = Collider::new(Shape::Plane {
            normal: Vec3::new(0.0, 0.0, 1.0),
        });
        assert!(matches!(collider.shape, Shape::Plane { normal } if normal.z == 1.0));
    }

    #[test]
    fn test_collider_with_offset() {
        let collider: Collider =
            Collider::new(Shape::Sphere { radius: 1.0 }).with_offset(Vec3::new(1.0, -2.0, 3.0));
        assert_eq!(
            (collider.offset.x, collider.offset.y, collider.offset.z),
            (1.0, -2.0, 3.0)
        );
    }

    #[test]
    fn test_collider_with_elasticity() {
        let collider: Collider = Collider::new(Shape::Sphere { radius: 1.0 }).with_elasticity(0.3);
        assert_eq!(collider.elasticity, 0.3);
    }

    #[test]
    fn test_collider_with_enabled_false() {
        let collider: Collider = Collider::new(Shape::Sphere { radius: 1.0 }).with_enabled(false);
        assert!(!collider.enabled);
    }

    #[test]
    fn test_collider_builders_chain_without_overwriting() {
        let collider: Collider = Collider::new(Shape::Sphere { radius: 1.0 })
            .with_offset(Vec3::new(0.0, 0.0, 2.0))
            .with_elasticity(0.5)
            .with_enabled(false);
        assert_eq!(collider.offset.z, 2.0);
        assert_eq!(collider.elasticity, 0.5);
        assert!(!collider.enabled);
    }
}

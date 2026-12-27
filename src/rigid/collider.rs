use crate::collision::shape::Shape;
use crate::math::vec3::Vec3;

#[derive(Clone, Copy)]
pub struct Material {
    pub elasticity: f64,
    pub grip: f64,
}

impl Material {
    pub fn new(elasticity: f64) -> Self {
        return Material {
            elasticity,
            grip: 0.5,
        };
    }

    pub fn with_grip(mut self, grip: f64) -> Self {
        self.grip = grip;
        return self;
    }
}

pub struct Collider {
    pub shape: Shape,
    pub offset: Vec3,
    pub material: Material,
    pub enabled: bool,
}

impl Collider {
    pub fn new(shape: Shape) -> Self {
        return Collider {
            shape: shape,
            offset: Vec3::zeros(),
            material: Material::new(0.8).with_grip(0.5),
            enabled: true,
        };
    }

    pub fn with_offset(mut self, offset: Vec3) -> Self {
        self.offset = offset;
        return self;
    }

    pub fn with_material(mut self, material: Material) -> Self {
        self.material = material;
        return self;
    }

    pub fn with_elasticity(mut self, elasticity: f64) -> Self {
        self.material.elasticity = elasticity;
        return self;
    }

    pub fn with_grip(mut self, grip: f64) -> Self {
        self.material.grip = grip;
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
        assert_eq!(collider.material.elasticity, 0.8);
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
        assert_eq!(collider.material.elasticity, 0.3);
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
        assert_eq!(collider.material.elasticity, 0.5);
        assert!(!collider.enabled);
    }

    #[test]
    fn test_material_new_defaults() {
        let material: Material = Material::new(0.3);
        assert_eq!(material.elasticity, 0.3);
        assert_eq!(material.grip, 0.5);
    }

    #[test]
    fn test_material_with_grip() {
        let material: Material = Material::new(0.3).with_grip(0.9);
        assert_eq!(material.elasticity, 0.3);
        assert_eq!(material.grip, 0.9);
    }

    #[test]
    fn test_material_is_copied() {
        let original: Material = Material::new(0.3);
        let mut copy: Material = original;
        copy.grip = 0.9;
        assert_eq!(original.grip, 0.5);
        assert_eq!(copy.grip, 0.9);
    }

    #[test]
    fn test_collider_new_default_grip() {
        let collider: Collider = Collider::new(Shape::Sphere { radius: 1.0 });
        assert_eq!(collider.material.grip, 0.5);
    }

    #[test]
    fn test_collider_with_grip() {
        let collider: Collider = Collider::new(Shape::Sphere { radius: 1.0 }).with_grip(0.2);
        assert_eq!(collider.material.grip, 0.2);
        assert_eq!(collider.material.elasticity, 0.8);
    }

    #[test]
    fn test_collider_with_material() {
        let collider: Collider = Collider::new(Shape::Sphere { radius: 1.0 })
            .with_material(Material::new(0.1).with_grip(0.7));
        assert_eq!(collider.material.elasticity, 0.1);
        assert_eq!(collider.material.grip, 0.7);
    }

    #[test]
    fn test_collider_with_elasticity_keeps_grip() {
        let collider: Collider = Collider::new(Shape::Sphere { radius: 1.0 })
            .with_grip(0.2)
            .with_elasticity(0.3);
        assert_eq!(collider.material.elasticity, 0.3);
        assert_eq!(collider.material.grip, 0.2);
    }

    #[test]
    fn test_collider_with_material_replaces_earlier_settings() {
        let collider: Collider = Collider::new(Shape::Sphere { radius: 1.0 })
            .with_grip(0.2)
            .with_material(Material::new(0.1));
        assert_eq!(collider.material.elasticity, 0.1);
        assert_eq!(collider.material.grip, 0.5);
    }
}

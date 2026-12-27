use crate::math::vec3::Vec3;
use crate::rigid::collider::Collider;

pub struct RigidBody {
    pub position: Vec3,
    pub velocity: Vec3,
    mass: f64,
    pub is_static: bool,
    pub colliders: Vec<Collider>,
}

impl RigidBody {
    pub fn new(position: Vec3) -> Self {
        return RigidBody {
            position: position,
            velocity: Vec3::zeros(),
            mass: 1.0,
            is_static: false,
            colliders: vec![],
        };
    }

    pub fn with_velocity(mut self, velocity: Vec3) -> Self {
        self.velocity = velocity;
        return self;
    }

    pub fn with_mass(mut self, mass: f64) -> Self {
        assert!(mass > 0.0 && mass.is_finite(), "Invalid mass: {}", mass);
        self.mass = mass;
        return self;
    }

    pub fn with_is_static(mut self, is_static: bool) -> Self {
        self.is_static = is_static;
        return self;
    }

    pub fn with_colliders(mut self, colliders: Vec<Collider>) -> Self {
        self.colliders = colliders;
        return self;
    }

    pub fn mass(&self) -> f64 {
        return self.mass;
    }

    pub fn inverse_mass(&self) -> f64 {
        if self.is_static {
            return 0.0;
        } else {
            return 1.0 / self.mass;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision::shape::Shape;

    #[test]
    fn test_rigid_body_new_defaults() {
        let body: RigidBody = RigidBody::new(Vec3::new(1.0, 2.0, 3.0));
        assert_eq!(
            (body.position.x, body.position.y, body.position.z),
            (1.0, 2.0, 3.0)
        );
        assert_eq!(
            (body.velocity.x, body.velocity.y, body.velocity.z),
            (0.0, 0.0, 0.0)
        );
        assert_eq!(body.mass, 1.0);
        assert!(!body.is_static);
        assert_eq!(body.colliders.len(), 0);
    }

    #[test]
    fn test_rigid_body_with_velocity() {
        let body: RigidBody =
            RigidBody::new(Vec3::zeros()).with_velocity(Vec3::new(4.0, -5.0, 6.0));
        assert_eq!(
            (body.velocity.x, body.velocity.y, body.velocity.z),
            (4.0, -5.0, 6.0)
        );
    }

    #[test]
    fn test_rigid_body_with_mass() {
        let body: RigidBody = RigidBody::new(Vec3::zeros()).with_mass(2.5);
        assert_eq!(body.mass, 2.5);
    }

    #[test]
    fn test_rigid_body_with_is_static() {
        let body: RigidBody = RigidBody::new(Vec3::zeros()).with_is_static(true);
        assert!(body.is_static);
    }

    #[test]
    fn test_rigid_body_with_colliders() {
        let colliders: Vec<Collider> = vec![
            Collider::new(Shape::Sphere { radius: 1.0 }),
            Collider::new(Shape::Sphere { radius: 0.5 }).with_offset(Vec3::new(0.0, 0.0, 1.5)),
        ];
        let body: RigidBody = RigidBody::new(Vec3::zeros()).with_colliders(colliders);
        assert_eq!(body.colliders.len(), 2);
        assert_eq!(body.colliders[1].offset.z, 1.5);
    }

    #[test]
    fn test_rigid_body_builders_chain_without_overwriting() {
        let body: RigidBody = RigidBody::new(Vec3::new(0.0, 0.0, 10.0))
            .with_velocity(Vec3::new(1.0, 0.0, 0.0))
            .with_mass(3.0)
            .with_is_static(true)
            .with_colliders(vec![Collider::new(Shape::Sphere { radius: 1.0 })]);
        assert_eq!(body.position.z, 10.0);
        assert_eq!(body.velocity.x, 1.0);
        assert_eq!(body.mass, 3.0);
        assert!(body.is_static);
        assert_eq!(body.colliders.len(), 1);
    }

    #[test]
    fn test_rigid_body_mass_getter_default() {
        let body: RigidBody = RigidBody::new(Vec3::zeros());
        assert_eq!(body.mass(), 1.0);
    }

    #[test]
    fn test_rigid_body_mass_getter_after_with_mass() {
        let body: RigidBody = RigidBody::new(Vec3::zeros()).with_mass(4.0);
        assert_eq!(body.mass(), 4.0);
    }

    #[test]
    fn test_rigid_body_static_keeps_mass() {
        let body: RigidBody = RigidBody::new(Vec3::zeros())
            .with_mass(4.0)
            .with_is_static(true);
        assert_eq!(body.mass(), 4.0);
    }

    #[test]
    fn test_rigid_body_inverse_mass_default() {
        let body: RigidBody = RigidBody::new(Vec3::zeros());
        assert_eq!(body.inverse_mass(), 1.0);
    }

    #[test]
    fn test_rigid_body_inverse_mass() {
        let body: RigidBody = RigidBody::new(Vec3::zeros()).with_mass(4.0);
        assert_eq!(body.inverse_mass(), 0.25);
    }

    #[test]
    fn test_rigid_body_inverse_mass_static_is_zero() {
        let body: RigidBody = RigidBody::new(Vec3::zeros())
            .with_mass(4.0)
            .with_is_static(true);
        assert_eq!(body.inverse_mass(), 0.0);
    }

    #[test]
    fn test_rigid_body_inverse_mass_back_to_dynamic() {
        let body: RigidBody = RigidBody::new(Vec3::zeros())
            .with_mass(2.0)
            .with_is_static(true)
            .with_is_static(false);
        assert_eq!(body.inverse_mass(), 0.5);
    }

    #[test]
    #[should_panic(expected = "Invalid mass")]
    fn test_rigid_body_with_mass_zero_panics() {
        let _body: RigidBody = RigidBody::new(Vec3::zeros()).with_mass(0.0);
    }

    #[test]
    #[should_panic(expected = "Invalid mass")]
    fn test_rigid_body_with_mass_negative_panics() {
        let _body: RigidBody = RigidBody::new(Vec3::zeros()).with_mass(-1.0);
    }

    #[test]
    #[should_panic(expected = "Invalid mass")]
    fn test_rigid_body_with_mass_infinite_panics() {
        let _body: RigidBody = RigidBody::new(Vec3::zeros()).with_mass(f64::INFINITY);
    }

    #[test]
    #[should_panic(expected = "Invalid mass")]
    fn test_rigid_body_with_mass_nan_panics() {
        let _body: RigidBody = RigidBody::new(Vec3::zeros()).with_mass(f64::NAN);
    }
}

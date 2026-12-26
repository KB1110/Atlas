use crate::math::vec3::Vec3;
use crate::rigid::collider::Collider;

pub struct RigidBody {
    pub position: Vec3,
    pub velocity: Vec3,
    pub mass: f64,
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
}

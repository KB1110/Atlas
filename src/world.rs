use crate::math::vec3::Vec3;
use crate::rigid::rigid_body::RigidBody;

pub struct World {
    pub gravity: Vec3,
    dt: f64,
    pub rigid_bodies: Vec<RigidBody>,
}

impl World {
    pub fn new(gravity: Vec3) -> Self {
        return World {
            gravity: gravity,
            dt: 0.1,
            rigid_bodies: vec![],
        };
    }

    pub fn with_dt(mut self, dt: f64) -> Self {
        self.update_dt(dt);
        return self;
    }

    pub fn with_rigid_bodies(mut self, rigid_bodies: Vec<RigidBody>) -> Self {
        self.rigid_bodies = rigid_bodies;
        return self;
    }

    pub fn add_rigid_body(&mut self, rigid_body: RigidBody) -> usize {
        self.rigid_bodies.push(rigid_body);
        return self.rigid_bodies.len() - 1;
    }

    pub fn update_dt(&mut self, dt: f64) {
        self.dt = dt;
    }

    pub fn get_dt(&self) -> f64 {
        return self.dt;
    }

    pub fn step(&mut self) {
        for rigid_body in &mut self.rigid_bodies {
            if rigid_body.is_static {
                // Do Nothing
            } else {
                rigid_body.velocity += self.gravity * self.dt;
                rigid_body.position += rigid_body.velocity * self.dt;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn earth_gravity() -> Vec3 {
        return Vec3::new(0.0, 0.0, -9.81);
    }

    #[test]
    fn test_world_step_falls_under_gravity() {
        let mut world: World = World::new(earth_gravity());
        world.update_dt(0.1);
        let id: usize = world.add_rigid_body(RigidBody::new(Vec3::new(0.0, 0.0, 10.0)));
        world.step();
        let z: f64 = world.rigid_bodies[id].position.z;
        assert!((z - 9.9019).abs() < 1e-9);
    }

    #[test]
    fn test_world_static_body_does_not_move() {
        let mut world: World = World::new(earth_gravity());
        let id: usize =
            world.add_rigid_body(RigidBody::new(Vec3::new(1.0, 2.0, 3.0)).with_is_static(true));
        for _ in 0..100 {
            world.step();
        }
        let body: &RigidBody = &world.rigid_bodies[id];
        assert_eq!(
            (body.position.x, body.position.y, body.position.z),
            (1.0, 2.0, 3.0)
        );
        assert_eq!(
            (body.velocity.x, body.velocity.y, body.velocity.z),
            (0.0, 0.0, 0.0)
        );
    }

    #[test]
    fn test_world_add_rigid_body_returns_index() {
        let mut world: World = World::new(earth_gravity());
        let first: usize = world.add_rigid_body(RigidBody::new(Vec3::zeros()));
        let second: usize = world.add_rigid_body(RigidBody::new(Vec3::zeros()));
        assert_eq!(first, 0);
        assert_eq!(second, 1);
    }

    #[test]
    fn test_world_new_defaults() {
        let world: World = World::new(earth_gravity());
        assert_eq!(
            (world.gravity.x, world.gravity.y, world.gravity.z),
            (0.0, 0.0, -9.81)
        );
        assert_eq!(world.dt, 0.1);
        assert_eq!(world.rigid_bodies.len(), 0);
    }

    #[test]
    fn test_world_with_dt() {
        let world: World = World::new(earth_gravity()).with_dt(0.01);
        assert_eq!(world.dt, 0.01);
    }

    #[test]
    fn test_world_update_dt() {
        let mut world: World = World::new(earth_gravity());
        world.update_dt(0.02);
        assert_eq!(world.dt, 0.02);
    }

    #[test]
    fn test_world_with_rigid_bodies() {
        let bodies: Vec<RigidBody> = vec![
            RigidBody::new(Vec3::new(1.0, 0.0, 0.0)),
            RigidBody::new(Vec3::new(2.0, 0.0, 0.0)),
        ];
        let world: World = World::new(earth_gravity()).with_rigid_bodies(bodies);
        assert_eq!(world.rigid_bodies.len(), 2);
        assert_eq!(world.rigid_bodies[1].position.x, 2.0);
    }

    #[test]
    fn test_world_add_after_with_rigid_bodies_continues_index() {
        let bodies: Vec<RigidBody> = vec![RigidBody::new(Vec3::zeros())];
        let mut world: World = World::new(earth_gravity()).with_rigid_bodies(bodies);
        let id: usize = world.add_rigid_body(RigidBody::new(Vec3::zeros()));
        assert_eq!(id, 1);
        assert_eq!(world.rigid_bodies.len(), 2);
    }

    #[test]
    fn test_world_step_empty_world_does_nothing() {
        let mut world: World = World::new(earth_gravity());
        world.step();
        assert_eq!(world.rigid_bodies.len(), 0);
    }

    #[test]
    fn test_world_step_updates_velocity() {
        let mut world: World = World::new(earth_gravity());
        let id: usize = world.add_rigid_body(RigidBody::new(Vec3::new(0.0, 0.0, 10.0)));
        world.step();
        let vz: f64 = world.rigid_bodies[id].velocity.z;
        assert!((vz - -0.981).abs() < 1e-9);
    }

    #[test]
    fn test_world_two_steps_accumulate() {
        let mut world: World = World::new(earth_gravity());
        let id: usize = world.add_rigid_body(RigidBody::new(Vec3::new(0.0, 0.0, 10.0)));
        world.step();
        world.step();
        let z: f64 = world.rigid_bodies[id].position.z;
        assert!((z - 9.7057).abs() < 1e-9);
    }

    #[test]
    fn test_world_step_keeps_horizontal_velocity() {
        let mut world: World = World::new(earth_gravity());
        let id: usize = world
            .add_rigid_body(RigidBody::new(Vec3::zeros()).with_velocity(Vec3::new(2.0, -1.0, 0.0)));
        world.step();
        let body: &RigidBody = &world.rigid_bodies[id];
        assert!((body.position.x - 0.2).abs() < 1e-12);
        assert!((body.position.y - -0.1).abs() < 1e-12);
        assert_eq!((body.velocity.x, body.velocity.y), (2.0, -1.0));
    }

    #[test]
    fn test_world_zero_gravity_moves_at_constant_velocity() {
        let mut world: World = World::new(Vec3::zeros());
        let id: usize = world
            .add_rigid_body(RigidBody::new(Vec3::zeros()).with_velocity(Vec3::new(1.0, 0.0, 0.0)));
        for _ in 0..10 {
            world.step();
        }
        let body: &RigidBody = &world.rigid_bodies[id];
        assert!((body.position.x - 1.0).abs() < 1e-12);
        assert_eq!(body.velocity.x, 1.0);
    }

    #[test]
    fn test_world_static_body_ignores_its_velocity() {
        let mut world: World = World::new(earth_gravity());
        let id: usize = world.add_rigid_body(
            RigidBody::new(Vec3::zeros())
                .with_velocity(Vec3::new(5.0, 0.0, 0.0))
                .with_is_static(true),
        );
        world.step();
        assert_eq!(world.rigid_bodies[id].position.x, 0.0);
    }

    #[test]
    fn test_world_step_moves_only_dynamic_bodies() {
        let mut world: World = World::new(earth_gravity());
        let floor: usize = world.add_rigid_body(RigidBody::new(Vec3::zeros()).with_is_static(true));
        let ball: usize = world.add_rigid_body(RigidBody::new(Vec3::new(0.0, 0.0, 10.0)));
        world.step();
        assert_eq!(world.rigid_bodies[floor].position.z, 0.0);
        assert!(world.rigid_bodies[ball].position.z < 10.0);
    }

    #[test]
    fn test_world_fall_does_not_depend_on_mass() {
        let mut world: World = World::new(earth_gravity());
        let light: usize = world.add_rigid_body(RigidBody::new(Vec3::new(0.0, 0.0, 10.0)));
        let heavy: usize =
            world.add_rigid_body(RigidBody::new(Vec3::new(0.0, 0.0, 10.0)).with_mass(50.0));
        world.step();
        assert_eq!(
            world.rigid_bodies[light].position.z,
            world.rigid_bodies[heavy].position.z
        );
    }
}

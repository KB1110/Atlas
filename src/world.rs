use crate::collision::contact::{Contact, find_contact};
use crate::math::vec3::Vec3;
use crate::rigid::collider::{Collider, Material};
use crate::rigid::response::resolve_contact;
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

    pub fn dt(&self) -> f64 {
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

        for (i, j) in self.candidate_pairs_rigid() {
            self.resolve_pair_collision_rigid(i, j);
        }
    }

    fn candidate_pairs_rigid(&self) -> Vec<(usize, usize)> {
        let count: usize = self.rigid_bodies.len();
        let mut pairs: Vec<(usize, usize)> = vec![];

        for i in 0..count {
            for j in i + 1..count {
                if self.rigid_bodies[i].is_static && self.rigid_bodies[j].is_static {
                    continue;
                }
                pairs.push((i, j));
            }
        }

        return pairs;
    }

    fn resolve_pair_collision_rigid(&mut self, i: usize, j: usize) {
        let [body_a, body_b] = self.rigid_bodies.get_disjoint_mut([i, j]).unwrap();

        for m in 0..body_a.colliders.len() {
            for n in 0..body_b.colliders.len() {
                let collider_a: &Collider = &body_a.colliders[m];
                let collider_b: &Collider = &body_b.colliders[n];

                if (!collider_a.enabled) || (!collider_b.enabled) {
                    continue;
                }

                let material_a: Material = collider_a.material;
                let material_b: Material = collider_b.material;

                let found: Option<Contact> = find_contact(
                    &collider_a.shape,
                    body_a.position + collider_a.offset,
                    &collider_b.shape,
                    body_b.position + collider_b.offset,
                );

                if let Some(contact) = found {
                    let rest_speed: f64 = 2.0 * self.gravity.magnitude() * self.dt;
                    resolve_contact(body_a, material_a, body_b, material_b, &contact, rest_speed);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision::shape::Shape;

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
        assert_eq!(world.dt(), 0.1);
        assert_eq!(world.rigid_bodies.len(), 0);
    }

    #[test]
    fn test_world_with_dt() {
        let world: World = World::new(earth_gravity()).with_dt(0.01);
        assert_eq!(world.dt(), 0.01);
    }

    #[test]
    fn test_world_update_dt() {
        let mut world: World = World::new(earth_gravity());
        world.update_dt(0.02);
        assert_eq!(world.dt(), 0.02);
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

    fn floor() -> RigidBody {
        return RigidBody::new(Vec3::zeros())
            .with_is_static(true)
            .with_colliders(vec![Collider::new(Shape::Plane {
                normal: Vec3::new(0.0, 0.0, 1.0),
            })]);
    }

    fn ball_at(position: Vec3) -> RigidBody {
        return RigidBody::new(position)
            .with_colliders(vec![Collider::new(Shape::Sphere { radius: 1.0 })]);
    }

    fn elastic_ball_at(position: Vec3, enabled: bool) -> RigidBody {
        return RigidBody::new(position).with_colliders(vec![
            Collider::new(Shape::Sphere { radius: 1.0 })
                .with_elasticity(1.0)
                .with_enabled(enabled),
        ]);
    }

    #[test]
    fn test_world_ball_bounces_off_floor() {
        let mut world: World = World::new(earth_gravity());
        world.add_rigid_body(floor());
        let ball: usize = world.add_rigid_body(ball_at(Vec3::new(0.0, 0.0, 10.0)));
        for _ in 0..14 {
            world.step();
        }
        let body: &RigidBody = &world.rigid_bodies[ball];
        assert!(
            (body.position.z - 1.0).abs() < 1e-9,
            "z was {}",
            body.position.z
        );
        assert!(
            (body.velocity.z - 10.9872).abs() < 1e-9,
            "velocity.z was {}",
            body.velocity.z
        );
    }

    #[test]
    fn test_world_ball_never_sinks_into_floor() {
        let mut world: World = World::new(earth_gravity());
        world.add_rigid_body(floor());
        let ball: usize = world.add_rigid_body(ball_at(Vec3::new(0.0, 0.0, 10.0)));
        for step in 0..200 {
            world.step();
            let z: f64 = world.rigid_bodies[ball].position.z;
            assert!(z >= 1.0 - 1e-9, "z was {} after step {}", z, step + 1);
        }
    }

    #[test]
    fn test_world_elastic_balls_swap_velocity() {
        let mut world: World = World::new(Vec3::zeros());
        let a: usize = world.add_rigid_body(
            elastic_ball_at(Vec3::zeros(), true).with_velocity(Vec3::new(2.0, 0.0, 0.0)),
        );
        let b: usize = world.add_rigid_body(elastic_ball_at(Vec3::new(3.0, 0.0, 0.0), true));
        for _ in 0..20 {
            world.step();
        }
        let velocity_a: f64 = world.rigid_bodies[a].velocity.x;
        let velocity_b: f64 = world.rigid_bodies[b].velocity.x;
        assert!(velocity_a.abs() < 1e-9, "A's velocity was {}", velocity_a);
        assert!(
            (velocity_b - 2.0).abs() < 1e-9,
            "B's velocity was {}",
            velocity_b
        );
    }

    #[test]
    fn test_world_disabled_collider_passes_through() {
        let mut world: World = World::new(Vec3::zeros());
        let a: usize = world.add_rigid_body(
            elastic_ball_at(Vec3::zeros(), true).with_velocity(Vec3::new(2.0, 0.0, 0.0)),
        );
        let b: usize = world.add_rigid_body(elastic_ball_at(Vec3::new(3.0, 0.0, 0.0), false));
        for _ in 0..20 {
            world.step();
        }
        let velocity_a: f64 = world.rigid_bodies[a].velocity.x;
        let velocity_b: f64 = world.rigid_bodies[b].velocity.x;
        assert_eq!(velocity_a, 2.0);
        assert_eq!(velocity_b, 0.0);
    }

    #[test]
    fn test_world_ball_comes_to_rest_on_floor() {
        let mut world: World = World::new(earth_gravity());
        world.add_rigid_body(floor());
        let ball: usize = world.add_rigid_body(ball_at(Vec3::new(0.0, 0.0, 10.0)));
        for _ in 0..200 {
            world.step();
        }
        let velocity_z: f64 = world.rigid_bodies[ball].velocity.z;
        assert!(velocity_z.abs() < 1e-9, "velocity.z was {}", velocity_z);
    }

    #[test]
    fn test_world_friction_stops_ball_sliding_on_floor() {
        let mut world: World = World::new(earth_gravity());
        world.add_rigid_body(floor());
        let ball: usize = world.add_rigid_body(
            ball_at(Vec3::new(0.0, 0.0, 1.0)).with_velocity(Vec3::new(2.0, 0.0, 0.0)),
        );
        for _ in 0..50 {
            world.step();
        }
        let body: &RigidBody = &world.rigid_bodies[ball];
        assert!(
            body.velocity.x.abs() < 1e-9,
            "velocity.x was {}",
            body.velocity.x
        );
        assert!(body.position.x > 0.0);
    }

    #[test]
    fn test_world_zero_grip_ball_keeps_sliding() {
        let mut world: World = World::new(earth_gravity());
        world.add_rigid_body(floor());
        let ball: usize = world.add_rigid_body(
            RigidBody::new(Vec3::new(0.0, 0.0, 1.0))
                .with_velocity(Vec3::new(2.0, 0.0, 0.0))
                .with_colliders(vec![
                    Collider::new(Shape::Sphere { radius: 1.0 }).with_grip(0.0),
                ]),
        );
        for _ in 0..50 {
            world.step();
        }
        let velocity_x: f64 = world.rigid_bodies[ball].velocity.x;
        assert!(
            (velocity_x - 2.0).abs() < 1e-9,
            "velocity.x was {}",
            velocity_x
        );
    }

    #[test]
    fn test_world_friction_slows_ball_like_the_viewer() {
        let floor: RigidBody = RigidBody::new(Vec3::zeros())
            .with_is_static(true)
            .with_colliders(vec![
                Collider::new(Shape::Plane {
                    normal: Vec3::new(0.0, 0.0, 1.0),
                })
                .with_grip(0.1),
            ]);
        let ball: RigidBody = RigidBody::new(Vec3::new(0.0, 0.0, 10.0))
            .with_velocity(Vec3::new(5.0, 0.0, 0.0))
            .with_colliders(vec![
                Collider::new(Shape::Sphere { radius: 1.0 }).with_grip(0.1),
            ]);

        let mut world: World = World::new(earth_gravity());
        world.add_rigid_body(floor);
        let id: usize = world.add_rigid_body(ball);

        let checkpoints: [(usize, f64); 3] = [(14, 2.52788), (36, 0.620816), (53, 0.0)];
        let mut steps_taken: usize = 0;
        for (steps, expected) in checkpoints {
            while steps_taken < steps {
                world.step();
                steps_taken += 1;
            }
            let velocity_x: f64 = world.rigid_bodies[id].velocity.x;
            assert!(
                (velocity_x - expected).abs() < 1e-9,
                "after {} steps velocity.x was {}, expected {}",
                steps,
                velocity_x,
                expected
            );
        }
    }
}

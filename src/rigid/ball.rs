use crate::math::vec3::Vec3;

pub struct Ball {
    pub position: Vec3,
    pub velocity: Vec3,
    pub radius: f64,
}

impl Ball {
    pub fn new(position: Vec3) -> Self {
        return Ball {
            position,
            velocity: Vec3::zeros(),
            radius: 1.0,
        };
    }

    pub fn with_velocity(mut self, velocity: Vec3) -> Self {
        self.velocity = velocity;
        return self;
    }

    pub fn with_radius(mut self, radius: f64) -> Self {
        self.radius = radius;
        return self;
    }

    pub fn step(&mut self, gravity: Vec3, dt: f64, restitution: f64, friction: f64) {
        self.velocity += gravity * dt;
        self.position += self.velocity * dt;

        if self.position.z <= 0.0 {
            let speed_z: f64 = self.velocity.z.abs();
            if speed_z >= gravity.z.abs() * dt * 2.0 {
                self.velocity.z *= -restitution;
            } else {
                self.velocity.z = 0.0;
            }

            self.position.z = 0.0;

            let push: f64 = speed_z + self.velocity.z;
            let xy_speed: f64 = Vec3::new(self.velocity.x, self.velocity.y, 0.0).magnitude();
            let xy_speed_lost: f64 = friction * push;
            let new_xy_speed: f64 = (0.0_f64).max(xy_speed - xy_speed_lost);

            if xy_speed != 0.0 {
                self.velocity.x *= new_xy_speed / xy_speed;
                self.velocity.y *= new_xy_speed / xy_speed;
            }
        }
    }

    pub fn overlaps(&self, other_ball: &Ball) -> bool {
        let centre_distance: f64 = (self.position - other_ball.position).magnitude();

        return centre_distance < self.radius + other_ball.radius;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Clone, Copy)]
    struct SimParams {
        gravity: Vec3,
        dt: f64,
        restitution: f64,
        friction: f64,
    }

    impl Default for SimParams {
        fn default() -> Self {
            SimParams {
                gravity: Vec3::new(0.0, 0.0, -9.81),
                dt: 0.1,
                restitution: 0.8,
                friction: 0.1,
            }
        }
    }

    #[test]
    fn test_xy_friction_nan() {
        let p = SimParams::default();

        let mut ball: Ball =
            Ball::new(Vec3::new(0.0, 0.0, 10.0)).with_velocity(Vec3::new(5.0, 0.0, 0.0));
        for _ in 0..100 {
            ball.step(p.gravity, p.dt, p.restitution, p.friction);
        }
        assert!(!ball.position.x.is_nan());
    }

    #[test]
    fn test_friction_stops_ball() {
        let p = SimParams::default();

        let mut ball: Ball =
            Ball::new(Vec3::new(0.0, 0.0, 10.0)).with_velocity(Vec3::new(3.0, 4.0, 0.0));
        for _ in 0..100 {
            ball.step(p.gravity, p.dt, p.restitution, p.friction);
        }
        assert_eq!(ball.velocity.x, 0.0);
        assert_eq!(ball.velocity.y, 0.0);
    }

    #[test]
    fn test_ball_comes_to_rest_no_jitter() {
        let p = SimParams::default();

        let mut ball: Ball = Ball::new(Vec3::new(0.0, 0.0, 10.0)).with_velocity(Vec3::zeros());
        for _ in 0..100 {
            ball.step(p.gravity, p.dt, p.restitution, p.friction);
        }
        assert_eq!(ball.velocity.z, 0.0);
    }

    fn ball_at(x: f64, y: f64, z: f64) -> Ball {
        Ball::new(Vec3::new(x, y, z)).with_radius(1.0)
    }

    #[test]
    fn test_overlaps_close_along_x() {
        assert!(ball_at(0.0, 0.0, 0.0).overlaps(&ball_at(1.5, 0.0, 0.0)));
    }

    #[test]
    fn test_overlaps_far_along_x() {
        assert!(!ball_at(0.0, 0.0, 0.0).overlaps(&ball_at(3.0, 0.0, 0.0)));
    }

    #[test]
    fn test_overlaps_diagonal_apart() {
        // Distance is about 2.12, just over the combined radius of 2
        assert!(!ball_at(0.0, 0.0, 0.0).overlaps(&ball_at(1.5, 1.5, 0.0)));
    }

    #[test]
    fn test_overlaps_uses_both_radii() {
        let a = ball_at(0.0, 0.0, 0.0);
        assert!(!a.overlaps(&ball_at(3.0, 0.0, 0.0)));

        // Same centres, but the second ball is bigger: 1 + 2.5 = 3.5 > 3
        let bigger = ball_at(3.0, 0.0, 0.0).with_radius(2.5);
        assert!(a.overlaps(&bigger));
    }
}

use crate::vec3::Vec3;

pub struct Ball {
    pub position: Vec3,
    pub velocity: Vec3,
}

impl Ball {
    pub fn step(&mut self, gravity: Vec3, dt: f64, restitution: f64, friction: f64) {
        self.velocity += gravity * dt;
        self.position += self.velocity * dt;

        if self.position.z <= 0.0 {
            let speed_z: f64 = self.velocity.z.abs();

            self.position.z = 0.0;
            self.velocity.z *= -restitution;

            let push: f64 = speed_z + self.velocity.z;
            let xy_speed: f64 = Vec3::new(self.velocity.x, self.velocity.y, 0.0).magnitude();
            let xy_speed_lost: f64 = friction * push;
            let new_xy_speed: f64 = 0.0_f64.max(xy_speed - xy_speed_lost);

            if xy_speed != 0.0 {
                self.velocity.x *= new_xy_speed/xy_speed;
                self.velocity.y *= new_xy_speed/xy_speed;
            }
        }
    }

    pub fn new(position: Vec3) -> Self {
        return Ball {position, velocity: Vec3::zeros()};
    }

    pub fn with_velocity(mut self, velocity: Vec3) -> Self {
        self.velocity = velocity;
        return self;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_xy_friction_nan() {
        let gravity: Vec3 = Vec3::new(0.0, 0.0, -9.81);
        let dt: f64 = 0.1;
        let restitution: f64 = 0.8;
        let friction: f64 = 0.1;

        let mut ball: Ball = Ball::new(Vec3::new(0.0, 0.0, 10.0)).with_velocity(Vec3::new(5.0, 0.0, 0.0));
        for _ in 0..100 {
            ball.step(gravity, dt, restitution, friction);
        }
        assert!(!ball.position.x.is_nan());
    }

    #[test]
    fn test_friction_stops_ball() {
        let gravity: Vec3 = Vec3::new(0.0, 0.0, -9.81);
        let dt: f64 = 0.1;
        let restitution: f64 = 0.8;
        let friction: f64 = 0.1;

        let mut ball: Ball = Ball::new(Vec3::new(0.0, 0.0, 10.0)).with_velocity(Vec3::new(5.0, 0.0, 0.0));
        for _ in 0..100 {
            ball.step(gravity, dt, restitution, friction);
        }
        assert_eq!(ball.velocity.x, 0.0);
    }
}

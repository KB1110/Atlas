use atlas::math::vec3::Vec3;
use atlas::rigid::ball::Ball;
use std::time::Instant;

///// Main Function /////
fn main() {
    let gravity: Vec3 = Vec3::new(0.0, 0.0, -9.81);
    let dt: f64 = 0.1;
    let restitution: f64 = 0.8;
    let friction: f64 = 0.1;

    let mut ball: Ball =
        Ball::new(Vec3::new(0.0, 0.0, 10.0)).with_velocity(Vec3::new(5.0, 0.0, 0.0));

    let start = Instant::now();
    for i in 0..100 {
        ball.step(gravity, dt, restitution, friction);

        println!("Step: {}", i);
        println!(
            "Position: x={}, y={}, z={}",
            ball.position.x, ball.position.y, ball.position.z
        );
        println!(
            "Velocity: x={}, y={}, z={}",
            ball.velocity.x, ball.velocity.y, ball.velocity.z
        );
    }
    println!("Took {:?}", start.elapsed());
}

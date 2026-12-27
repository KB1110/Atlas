use atlas::collision::shape::Shape;
use atlas::math::vec3::Vec3;
use atlas::rigid::collider::Collider;
use atlas::rigid::rigid_body::RigidBody;
use atlas::world::World;
use macroquad::prelude::*;

fn to_screen(v: Vec3) -> macroquad::math::Vec3 {
    return vec3(v.x as f32, v.y as f32, v.z as f32);
}

fn draw_plane(position: Vec3, normal: Vec3) {
    let normal: Vec3 = normal.normalize();

    let helper: Vec3 = if normal.x.abs() > 0.9 {
        Vec3::new(0.0, 1.0, 0.0) // normal is nearly along x, so use y
    } else {
        Vec3::new(1.0, 0.0, 0.0) // otherwise x is safe
    };

    let side_1: Vec3 = normal.cross(helper).normalize();
    let side_2: Vec3 = normal.cross(side_1);

    for i in -20..=20 {
        let offset: f64 = i as f64;
        let mut middle: Vec3 = position + side_2 * offset;
        draw_line_3d(
            to_screen(middle - side_1 * 20.0),
            to_screen(middle + side_1 * 20.0),
            BLUE,
        );

        middle = position + side_1 * offset;
        draw_line_3d(
            to_screen(middle - side_2 * 20.0),
            to_screen(middle + side_2 * 20.0),
            BLUE,
        );
    }
}

#[macroquad::main("Atlas viewer")]
async fn main() {
    let camera = Camera3D {
        position: vec3(15.0, -20.0, 10.0),
        target: vec3(0.0, 0.0, 4.0),
        up: vec3(0.0, 0.0, 1.0), // z is up
        ..Default::default()
    };

    let mut world: World = World::new(Vec3::new(0.0, 0.0, -9.81)).with_dt(1.0 / 100.0);

    world.add_rigid_body(
        RigidBody::new(Vec3::new(0.0, 0.0, 0.0))
            .with_is_static(true)
            .with_colliders(vec![Collider::new(Shape::Plane {
                normal: Vec3::new(0.0, 0.0, 1.0),
            })]),
    );

    world.add_rigid_body(
        RigidBody::new(Vec3::new(-8.0, 0.0, 10.0))
            .with_velocity(Vec3::new(5.0, 0.0, 0.0))
            .with_colliders(vec![Collider::new(Shape::Sphere { radius: 1.0 })]),
    );

    let mut time_saved: f64 = 0.0;

    loop {
        clear_background(BLACK);
        set_camera(&camera);

        time_saved += (get_frame_time() as f64).min(0.25);
        while time_saved >= world.dt() {
            world.step();
            time_saved -= world.dt();
        }

        for body in &world.rigid_bodies {
            for collider in &body.colliders {
                let position: Vec3 = body.position + collider.offset;
                match &collider.shape {
                    Shape::Sphere { radius } => {
                        draw_sphere_wires(to_screen(position), *radius as f32, None, YELLOW)
                    }
                    Shape::Plane { normal } => draw_plane(position, *normal),
                }
            }
        }
        next_frame().await;
    }
}

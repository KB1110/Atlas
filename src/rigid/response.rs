use crate::collision::contact::Contact;
use crate::math::vec3::Vec3;
use crate::rigid::collider::Material;
use crate::rigid::rigid_body::RigidBody;

pub fn resolve_contact(
    body_a: &mut RigidBody,
    material_a: Material,
    body_b: &mut RigidBody,
    material_b: Material,
    contact: &Contact,
    rest_speed: f64,
) {
    let total_inverse_mass: f64 = body_a.inverse_mass() + body_b.inverse_mass();

    // Both bodies are static
    if total_inverse_mass == 0.0 {
        return;
    }

    let correction: Vec3 = contact.normal * (contact.depth / total_inverse_mass);

    body_a.position -= correction * body_a.inverse_mass();
    body_b.position += correction * body_b.inverse_mass();

    let closing_speed: f64 = (body_a.velocity - body_b.velocity).dot(contact.normal);

    if closing_speed <= 0.0 {
        return;
    }

    let elasticity: f64 = if closing_speed <= rest_speed {
        0.0
    } else {
        (material_a.elasticity + material_b.elasticity) / 2.0
    };

    let impulse: f64 = (1.0 + elasticity) * closing_speed / total_inverse_mass;

    body_a.velocity -= contact.normal * impulse * body_a.inverse_mass();
    body_b.velocity += contact.normal * impulse * body_b.inverse_mass();

    let relative_velocity: Vec3 = body_a.velocity - body_b.velocity;
    let sideways_velocity: Vec3 =
        relative_velocity - (contact.normal * relative_velocity.dot(contact.normal));

    if sideways_velocity.magnitude() == 0.0 {
        return;
    }

    // Enough to stop the sliding, but no more than friction allows
    let friction: f64 = (material_a.grip * material_b.grip).sqrt();

    let friction_impulse: f64 =
        (sideways_velocity.magnitude() / total_inverse_mass).min(friction * impulse);

    body_a.velocity -= sideways_velocity.normalize() * friction_impulse * body_a.inverse_mass();
    body_b.velocity += sideways_velocity.normalize() * friction_impulse * body_b.inverse_mass();
}

#[cfg(test)]
mod tests {
    use super::*;

    fn contact_along_x() -> Contact {
        return Contact {
            normal: Vec3::new(1.0, 0.0, 0.0),
            depth: 0.5,
        };
    }

    #[test]
    fn test_resolve_contact_equal_masses_split_evenly() {
        let mut a: RigidBody = RigidBody::new(Vec3::zeros());
        let mut b: RigidBody = RigidBody::new(Vec3::zeros());
        resolve_contact(
            &mut a,
            Material::new(1.0).with_grip(0.0),
            &mut b,
            Material::new(1.0).with_grip(0.0),
            &contact_along_x(),
            0.0,
        );
        assert_eq!(a.position.x, -0.25);
        assert_eq!(b.position.x, 0.25);
    }

    #[test]
    fn test_resolve_contact_static_b_moves_only_a() {
        let mut a: RigidBody = RigidBody::new(Vec3::zeros());
        let mut b: RigidBody = RigidBody::new(Vec3::zeros()).with_is_static(true);
        resolve_contact(
            &mut a,
            Material::new(1.0).with_grip(0.0),
            &mut b,
            Material::new(1.0).with_grip(0.0),
            &contact_along_x(),
            0.0,
        );
        assert_eq!(a.position.x, -0.5);
        assert_eq!(b.position.x, 0.0);
    }

    #[test]
    fn test_resolve_contact_heavier_body_moves_less() {
        let mut a: RigidBody = RigidBody::new(Vec3::zeros());
        let mut b: RigidBody = RigidBody::new(Vec3::zeros()).with_mass(3.0);
        resolve_contact(
            &mut a,
            Material::new(1.0).with_grip(0.0),
            &mut b,
            Material::new(1.0).with_grip(0.0),
            &contact_along_x(),
            0.0,
        );
        assert!((a.position.x - -0.375).abs() < 1e-12);
        assert!((b.position.x - 0.125).abs() < 1e-12);
    }

    #[test]
    fn test_resolve_contact_both_static_nothing_moves() {
        let mut a: RigidBody = RigidBody::new(Vec3::zeros()).with_is_static(true);
        let mut b: RigidBody = RigidBody::new(Vec3::zeros()).with_is_static(true);
        resolve_contact(
            &mut a,
            Material::new(1.0).with_grip(0.0),
            &mut b,
            Material::new(1.0).with_grip(0.0),
            &contact_along_x(),
            0.0,
        );
        assert_eq!(a.position.x, 0.0);
        assert_eq!(b.position.x, 0.0);
    }

    fn assert_velocity(body: &RigidBody, x: f64, y: f64, z: f64) {
        let v: Vec3 = body.velocity;
        assert!(
            (v.x - x).abs() < 1e-12 && (v.y - y).abs() < 1e-12 && (v.z - z).abs() < 1e-12,
            "velocity was ({}, {}, {}), expected ({}, {}, {})",
            v.x,
            v.y,
            v.z,
            x,
            y,
            z
        );
    }

    #[test]
    fn test_resolve_contact_elastic_equal_masses_swap_velocity() {
        let mut a: RigidBody =
            RigidBody::new(Vec3::zeros()).with_velocity(Vec3::new(2.0, 0.0, 0.0));
        let mut b: RigidBody = RigidBody::new(Vec3::zeros());
        resolve_contact(
            &mut a,
            Material::new(1.0).with_grip(0.0),
            &mut b,
            Material::new(1.0).with_grip(0.0),
            &contact_along_x(),
            0.0,
        );
        assert_velocity(&a, 0.0, 0.0, 0.0);
        assert_velocity(&b, 2.0, 0.0, 0.0);
    }

    #[test]
    fn test_resolve_contact_inelastic_equal_masses_move_together() {
        let mut a: RigidBody =
            RigidBody::new(Vec3::zeros()).with_velocity(Vec3::new(2.0, 0.0, 0.0));
        let mut b: RigidBody = RigidBody::new(Vec3::zeros());
        resolve_contact(
            &mut a,
            Material::new(0.0).with_grip(0.0),
            &mut b,
            Material::new(0.0).with_grip(0.0),
            &contact_along_x(),
            0.0,
        );
        assert_velocity(&a, 1.0, 0.0, 0.0);
        assert_velocity(&b, 1.0, 0.0, 0.0);
    }

    #[test]
    fn test_resolve_contact_elastic_light_bounces_off_heavy() {
        let mut a: RigidBody =
            RigidBody::new(Vec3::zeros()).with_velocity(Vec3::new(2.0, 0.0, 0.0));
        let mut b: RigidBody = RigidBody::new(Vec3::zeros()).with_mass(3.0);
        resolve_contact(
            &mut a,
            Material::new(1.0).with_grip(0.0),
            &mut b,
            Material::new(1.0).with_grip(0.0),
            &contact_along_x(),
            0.0,
        );
        assert_velocity(&a, -1.0, 0.0, 0.0);
        assert_velocity(&b, 1.0, 0.0, 0.0);
    }

    #[test]
    fn test_resolve_contact_separating_leaves_velocity_unchanged() {
        let mut a: RigidBody =
            RigidBody::new(Vec3::zeros()).with_velocity(Vec3::new(-2.0, 0.0, 0.0));
        let mut b: RigidBody = RigidBody::new(Vec3::zeros());
        resolve_contact(
            &mut a,
            Material::new(1.0).with_grip(0.0),
            &mut b,
            Material::new(1.0).with_grip(0.0),
            &contact_along_x(),
            0.0,
        );
        assert_eq!((a.velocity.x, a.velocity.y, a.velocity.z), (-2.0, 0.0, 0.0));
        assert_eq!((b.velocity.x, b.velocity.y, b.velocity.z), (0.0, 0.0, 0.0));
    }

    #[test]
    fn test_resolve_contact_glancing_hit_keeps_sideways_velocity() {
        let mut a: RigidBody =
            RigidBody::new(Vec3::zeros()).with_velocity(Vec3::new(2.0, 3.0, 0.0));
        let mut b: RigidBody = RigidBody::new(Vec3::zeros());
        resolve_contact(
            &mut a,
            Material::new(1.0).with_grip(0.0),
            &mut b,
            Material::new(1.0).with_grip(0.0),
            &contact_along_x(),
            0.0,
        );
        assert_velocity(&a, 0.0, 3.0, 0.0);
        assert_velocity(&b, 2.0, 0.0, 0.0);
    }

    #[test]
    fn test_resolve_contact_ball_bounces_off_static_floor() {
        let mut ball: RigidBody =
            RigidBody::new(Vec3::zeros()).with_velocity(Vec3::new(0.0, 0.0, -10.0));
        let mut floor: RigidBody = RigidBody::new(Vec3::zeros()).with_is_static(true);
        let contact: Contact = Contact {
            normal: Vec3::new(0.0, 0.0, -1.0),
            depth: 0.5,
        };
        resolve_contact(
            &mut ball,
            Material::new(0.8).with_grip(0.0),
            &mut floor,
            Material::new(0.8).with_grip(0.0),
            &contact,
            0.0,
        );
        assert_velocity(&ball, 0.0, 0.0, 8.0);
        assert_velocity(&floor, 0.0, 0.0, 0.0);
    }

    #[test]
    fn test_resolve_contact_averages_elasticities() {
        let mut a: RigidBody =
            RigidBody::new(Vec3::zeros()).with_velocity(Vec3::new(2.0, 0.0, 0.0));
        let mut b: RigidBody = RigidBody::new(Vec3::zeros());
        resolve_contact(
            &mut a,
            Material::new(1.0).with_grip(0.0),
            &mut b,
            Material::new(0.0).with_grip(0.0),
            &contact_along_x(),
            0.0,
        );
        assert_velocity(&a, 0.5, 0.0, 0.0);
        assert_velocity(&b, 1.5, 0.0, 0.0);
    }

    fn floor_contact() -> Contact {
        return Contact {
            normal: Vec3::new(0.0, 0.0, -1.0),
            depth: 0.5,
        };
    }

    #[test]
    fn test_resolve_contact_friction_limited_by_normal_impulse() {
        let mut ball: RigidBody =
            RigidBody::new(Vec3::zeros()).with_velocity(Vec3::new(3.0, 0.0, -10.0));
        let mut floor: RigidBody = RigidBody::new(Vec3::zeros()).with_is_static(true);
        resolve_contact(
            &mut ball,
            Material::new(0.8).with_grip(0.1),
            &mut floor,
            Material::new(0.8).with_grip(0.1),
            &floor_contact(),
            0.0,
        );
        assert_velocity(&ball, 1.2, 0.0, 8.0);
        assert_velocity(&floor, 0.0, 0.0, 0.0);
    }

    #[test]
    fn test_resolve_contact_strong_friction_stops_sliding_on_floor() {
        let mut ball: RigidBody =
            RigidBody::new(Vec3::zeros()).with_velocity(Vec3::new(3.0, 0.0, -10.0));
        let mut floor: RigidBody = RigidBody::new(Vec3::zeros()).with_is_static(true);
        resolve_contact(
            &mut ball,
            Material::new(0.8).with_grip(0.5),
            &mut floor,
            Material::new(0.8).with_grip(0.5),
            &floor_contact(),
            0.0,
        );
        assert_velocity(&ball, 0.0, 0.0, 8.0);
    }

    #[test]
    fn test_resolve_contact_strong_friction_equal_masses_share_sideways() {
        let mut a: RigidBody =
            RigidBody::new(Vec3::zeros()).with_velocity(Vec3::new(2.0, 3.0, 0.0));
        let mut b: RigidBody = RigidBody::new(Vec3::zeros());
        resolve_contact(
            &mut a,
            Material::new(1.0).with_grip(10.0),
            &mut b,
            Material::new(1.0).with_grip(10.0),
            &contact_along_x(),
            0.0,
        );
        assert_velocity(&a, 0.0, 1.5, 0.0);
        assert_velocity(&b, 2.0, 1.5, 0.0);
    }

    #[test]
    fn test_resolve_contact_strong_friction_heavier_body_moves_less() {
        let mut a: RigidBody =
            RigidBody::new(Vec3::zeros()).with_velocity(Vec3::new(2.0, 3.0, 0.0));
        let mut b: RigidBody = RigidBody::new(Vec3::zeros()).with_mass(3.0);
        resolve_contact(
            &mut a,
            Material::new(1.0).with_grip(10.0),
            &mut b,
            Material::new(1.0).with_grip(10.0),
            &contact_along_x(),
            0.0,
        );
        assert_velocity(&a, -1.0, 0.75, 0.0);
        assert_velocity(&b, 1.0, 0.75, 0.0);
    }

    #[test]
    fn test_resolve_contact_no_friction_when_separating() {
        let mut a: RigidBody =
            RigidBody::new(Vec3::zeros()).with_velocity(Vec3::new(-2.0, 3.0, 0.0));
        let mut b: RigidBody = RigidBody::new(Vec3::zeros());
        resolve_contact(
            &mut a,
            Material::new(1.0).with_grip(1.0),
            &mut b,
            Material::new(1.0).with_grip(1.0),
            &contact_along_x(),
            0.0,
        );
        assert_eq!((a.velocity.x, a.velocity.y, a.velocity.z), (-2.0, 3.0, 0.0));
        assert_eq!((b.velocity.x, b.velocity.y, b.velocity.z), (0.0, 0.0, 0.0));
    }

    #[test]
    fn test_resolve_contact_friction_head_on_changes_nothing_sideways() {
        let mut a: RigidBody =
            RigidBody::new(Vec3::zeros()).with_velocity(Vec3::new(2.0, 0.0, 0.0));
        let mut b: RigidBody = RigidBody::new(Vec3::zeros());
        resolve_contact(
            &mut a,
            Material::new(1.0).with_grip(1.0),
            &mut b,
            Material::new(1.0).with_grip(1.0),
            &contact_along_x(),
            0.0,
        );
        assert_velocity(&a, 0.0, 0.0, 0.0);
        assert_velocity(&b, 2.0, 0.0, 0.0);
    }

    #[test]
    fn test_resolve_contact_friction_combines_grips() {
        let mut ball: RigidBody =
            RigidBody::new(Vec3::zeros()).with_velocity(Vec3::new(3.0, 0.0, -10.0));
        let mut floor: RigidBody = RigidBody::new(Vec3::zeros()).with_is_static(true);
        resolve_contact(
            &mut ball,
            Material::new(0.8).with_grip(0.01),
            &mut floor,
            Material::new(0.8).with_grip(1.0),
            &floor_contact(),
            0.0,
        );
        // sqrt(0.01 * 1.0) = 0.1, so this matches the 0.1 friction case
        assert_velocity(&ball, 1.2, 0.0, 8.0);
    }

    #[test]
    fn test_resolve_contact_zero_grip_on_one_side_means_no_friction() {
        let mut ball: RigidBody =
            RigidBody::new(Vec3::zeros()).with_velocity(Vec3::new(3.0, 0.0, -10.0));
        let mut floor: RigidBody = RigidBody::new(Vec3::zeros()).with_is_static(true);
        resolve_contact(
            &mut ball,
            Material::new(0.8).with_grip(0.0),
            &mut floor,
            Material::new(0.8).with_grip(1.0),
            &floor_contact(),
            0.0,
        );
        assert_velocity(&ball, 3.0, 0.0, 8.0);
    }
}

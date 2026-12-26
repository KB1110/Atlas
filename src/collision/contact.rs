use crate::collision::shape::Shape;
use crate::math::vec3::Vec3;

pub struct Contact {
    pub normal: Vec3,
    pub depth: f64,
}

fn overlap_along(
    shape_a: &Shape,
    pos_a: Vec3,
    shape_b: &Shape,
    pos_b: Vec3,
    direction: Vec3,
) -> Option<f64> {
    let direction: Vec3 = direction.normalize();
    let point_a: Vec3 = pos_a + shape_a.support(direction)?;
    let point_b: Vec3 = pos_b + shape_b.support(-direction)?;

    return Some((point_a - point_b).dot(direction));
}

pub fn find_contact(shape_a: &Shape, pos_a: Vec3, shape_b: &Shape, pos_b: Vec3) -> Option<Contact> {
    // From A's centre toward B's; any axis works if the centres coincide
    let centre_offset: Vec3 = pos_b - pos_a;
    let centre_direction: Vec3 = if centre_offset.magnitude() == 0.0 {
        Vec3::new(0.0, 0.0, 1.0)
    } else {
        centre_offset.normalize()
    };
    let mut directions: Vec<Vec3> = vec![centre_direction];
    for normal in shape_a.face_normals() {
        directions.push(normal);
        directions.push(-normal);
    }

    for normal in shape_b.face_normals() {
        directions.push(normal);
        directions.push(-normal);
    }

    let mut best_depth: f64 = f64::INFINITY;
    let mut best_direction: Vec3 = Vec3::zeros();

    for direction in directions {
        match overlap_along(shape_a, pos_a, shape_b, pos_b, direction) {
            None => {} // can't be measured, so skip it
            Some(overlap) => {
                if overlap <= 0.0 {
                    return None;
                } else if overlap < best_depth {
                    best_depth = overlap;
                    best_direction = direction;
                }
            }
        }
    }

    if best_depth == f64::INFINITY {
        return None;
    } else {
        return Some(Contact {
            depth: best_depth,
            normal: best_direction,
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_overlap_along_spheres_apart_is_negative() {
        let a: Shape = Shape::Sphere { radius: 1.0 };
        let b: Shape = Shape::Sphere { radius: 1.0 };
        let overlap: Option<f64> = overlap_along(
            &a,
            Vec3::zeros(),
            &b,
            Vec3::new(3.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
        );
        assert_eq!(overlap, Some(-1.0));
    }

    #[test]
    fn test_overlap_along_spheres_overlapping_is_positive() {
        let a: Shape = Shape::Sphere { radius: 1.0 };
        let b: Shape = Shape::Sphere { radius: 1.0 };
        let overlap: Option<f64> = overlap_along(
            &a,
            Vec3::zeros(),
            &b,
            Vec3::new(1.5, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
        );
        assert_eq!(overlap, Some(0.5));
    }

    #[test]
    fn test_overlap_along_spheres_touching_is_zero() {
        let a: Shape = Shape::Sphere { radius: 1.0 };
        let b: Shape = Shape::Sphere { radius: 1.0 };
        let overlap: Option<f64> = overlap_along(
            &a,
            Vec3::zeros(),
            &b,
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
        );
        assert_eq!(overlap, Some(0.0));
    }

    #[test]
    fn test_overlap_along_uses_both_radii() {
        let a: Shape = Shape::Sphere { radius: 2.0 };
        let b: Shape = Shape::Sphere { radius: 0.5 };
        let overlap: Option<f64> = overlap_along(
            &a,
            Vec3::zeros(),
            &b,
            Vec3::new(3.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
        );
        assert_eq!(overlap, Some(-0.5));
    }

    #[test]
    fn test_overlap_along_ignores_direction_length() {
        let a: Shape = Shape::Sphere { radius: 1.0 };
        let b: Shape = Shape::Sphere { radius: 1.0 };
        let overlap: Option<f64> = overlap_along(
            &a,
            Vec3::zeros(),
            &b,
            Vec3::new(1.5, 0.0, 0.0),
            Vec3::new(10.0, 0.0, 0.0),
        );
        assert_eq!(overlap, Some(0.5));
    }

    #[test]
    fn test_overlap_along_zero_direction_is_none() {
        let a: Shape = Shape::Sphere { radius: 1.0 };
        let b: Shape = Shape::Sphere { radius: 1.0 };
        let overlap: Option<f64> = overlap_along(
            &a,
            Vec3::zeros(),
            &b,
            Vec3::new(5.0, 0.0, 0.0),
            Vec3::zeros(),
        );
        assert!(overlap.is_none());
    }

    #[test]
    fn test_overlap_along_swapped_order_matches() {
        let a: Shape = Shape::Sphere { radius: 1.0 };
        let b: Shape = Shape::Sphere { radius: 1.0 };
        let pos_a: Vec3 = Vec3::zeros();
        let pos_b: Vec3 = Vec3::new(1.5, 0.0, 0.0);
        let direction: Vec3 = Vec3::new(1.0, 0.0, 0.0);
        let forward: Option<f64> = overlap_along(&a, pos_a, &b, pos_b, direction);
        let backward: Option<f64> = overlap_along(&b, pos_b, &a, pos_a, -direction);
        assert_eq!(forward, backward);
    }

    #[test]
    fn test_overlap_along_sphere_sinking_into_plane() {
        let ball: Shape = Shape::Sphere { radius: 1.0 };
        let ground: Shape = Shape::Plane {
            normal: Vec3::new(0.0, 0.0, 1.0),
        };
        let overlap: Option<f64> = overlap_along(
            &ball,
            Vec3::new(0.0, 0.0, 0.5),
            &ground,
            Vec3::zeros(),
            Vec3::new(0.0, 0.0, -1.0),
        );
        assert_eq!(overlap, Some(0.5));
    }

    #[test]
    fn test_overlap_along_sphere_above_plane_is_negative() {
        let ball: Shape = Shape::Sphere { radius: 1.0 };
        let ground: Shape = Shape::Plane {
            normal: Vec3::new(0.0, 0.0, 1.0),
        };
        let overlap: Option<f64> = overlap_along(
            &ball,
            Vec3::new(0.0, 0.0, 3.0),
            &ground,
            Vec3::zeros(),
            Vec3::new(0.0, 0.0, -1.0),
        );
        assert_eq!(overlap, Some(-2.0));
    }

    #[test]
    fn test_overlap_along_plane_wrong_direction_is_none() {
        let ball: Shape = Shape::Sphere { radius: 1.0 };
        let ground: Shape = Shape::Plane {
            normal: Vec3::new(0.0, 0.0, 1.0),
        };
        let up: Option<f64> = overlap_along(
            &ball,
            Vec3::new(0.0, 0.0, 0.5),
            &ground,
            Vec3::zeros(),
            Vec3::new(0.0, 0.0, 1.0),
        );
        let sideways: Option<f64> = overlap_along(
            &ball,
            Vec3::new(0.0, 0.0, 0.5),
            &ground,
            Vec3::zeros(),
            Vec3::new(1.0, 0.0, 0.0),
        );
        assert!(up.is_none());
        assert!(sideways.is_none());
    }

    #[test]
    fn test_find_contact_sphere_on_floor() {
        let ball: Shape = Shape::Sphere { radius: 1.0 };
        let floor: Shape = Shape::Plane {
            normal: Vec3::new(0.0, 0.0, 1.0),
        };
        let contact: Contact =
            find_contact(&ball, Vec3::new(7.0, 0.0, 0.5), &floor, Vec3::zeros()).unwrap();
        assert_eq!(contact.depth, 0.5);
        assert_eq!(
            (contact.normal.x, contact.normal.y, contact.normal.z),
            (0.0, 0.0, -1.0)
        );
    }

    #[test]
    fn test_find_contact_floor_under_sphere() {
        let floor: Shape = Shape::Plane {
            normal: Vec3::new(0.0, 0.0, 1.0),
        };
        let ball: Shape = Shape::Sphere { radius: 1.0 };
        let contact: Contact =
            find_contact(&floor, Vec3::zeros(), &ball, Vec3::new(7.0, 0.0, 0.5)).unwrap();
        assert_eq!(contact.depth, 0.5);
        assert_eq!(
            (contact.normal.x, contact.normal.y, contact.normal.z),
            (0.0, 0.0, 1.0)
        );
    }

    #[test]
    fn test_find_contact_sphere_above_floor_is_none() {
        let ball: Shape = Shape::Sphere { radius: 1.0 };
        let floor: Shape = Shape::Plane {
            normal: Vec3::new(0.0, 0.0, 1.0),
        };
        let contact: Option<Contact> =
            find_contact(&ball, Vec3::new(0.0, 0.0, 3.0), &floor, Vec3::zeros());
        assert!(contact.is_none());
    }

    #[test]
    fn test_find_contact_spheres_overlapping() {
        let a: Shape = Shape::Sphere { radius: 1.0 };
        let b: Shape = Shape::Sphere { radius: 1.0 };
        let contact: Contact =
            find_contact(&a, Vec3::zeros(), &b, Vec3::new(1.5, 0.0, 0.0)).unwrap();
        assert_eq!(contact.depth, 0.5);
        assert_eq!(
            (contact.normal.x, contact.normal.y, contact.normal.z),
            (1.0, 0.0, 0.0)
        );
    }

    #[test]
    fn test_find_contact_spheres_same_centre() {
        let a: Shape = Shape::Sphere { radius: 1.0 };
        let b: Shape = Shape::Sphere { radius: 1.0 };
        let contact: Contact = find_contact(&a, Vec3::zeros(), &b, Vec3::zeros()).unwrap();
        assert_eq!(contact.depth, 2.0);
    }
}

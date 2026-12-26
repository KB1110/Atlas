use crate::math::vec3::Vec3;

pub enum Shape {
    Sphere { radius: f64 },
    Plane { normal: Vec3 },
}

impl Shape {
    pub fn support(&self, direction: Vec3) -> Option<Vec3> {
        if direction.magnitude() == 0.0 {
            return None;
        }
        match self {
            Shape::Sphere { radius } => Some(direction.normalize() * *radius),
            Shape::Plane { normal } => {
                if direction.normalize().dot(normal.normalize()) >= 1.0 - 1e-9 {
                    Some(Vec3::zeros())
                } else {
                    None
                }
            }
        }
    }

    pub fn face_normals(&self) -> Vec<Vec3> {
        match self {
            Shape::Sphere { .. } => Vec::<Vec3>::new(),
            Shape::Plane { normal } => vec![normal.normalize()],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_sphere_support_up() {
        let ball: Shape = Shape::Sphere { radius: 2.0 };
        let p: Vec3 = ball.support(Vec3::new(0.0, 0.0, 1.0)).unwrap();
        assert_eq!(p.z, 2.0);
    }

    #[test]
    fn test_sphere_support_normalizes_direction() {
        let ball: Shape = Shape::Sphere { radius: 2.0 };
        let p: Vec3 = ball.support(Vec3::new(0.0, 0.0, -10.0)).unwrap();
        assert_eq!(p.z, -2.0);
    }

    #[test]
    fn test_plane_support_up_is_some() {
        let plane: Shape = Shape::Plane {
            normal: Vec3::new(0.0, 0.0, 1.0),
        };
        let p: Vec3 = plane.support(Vec3::new(0.0, 0.0, 1.0)).unwrap();
        assert_eq!((p.x, p.y, p.z), (0.0, 0.0, 0.0));
    }

    #[test]
    fn test_plane_support_down_is_none() {
        let plane: Shape = Shape::Plane {
            normal: Vec3::new(0.0, 0.0, 1.0),
        };
        assert!(plane.support(Vec3::new(0.0, 0.0, -1.0)).is_none());
    }

    #[test]
    fn test_plane_support_sideways_is_none() {
        let plane: Shape = Shape::Plane {
            normal: Vec3::new(0.0, 0.0, 1.0),
        };
        assert!(plane.support(Vec3::new(1.0, 0.0, 0.0)).is_none());
    }

    #[test]
    fn test_sphere_support_diagonal_is_on_surface() {
        let ball: Shape = Shape::Sphere { radius: 2.0 };
        let p: Vec3 = ball.support(Vec3::new(1.0, 1.0, 1.0)).unwrap();
        assert!((p.magnitude() - 2.0).abs() < 1e-12);
        assert!(p.x > 0.0 && p.x == p.y && p.y == p.z);
    }

    #[test]
    fn test_sphere_support_zero_direction_is_none() {
        let ball: Shape = Shape::Sphere { radius: 2.0 };
        let p: Option<Vec3> = ball.support(Vec3::zeros());
        assert!(p.is_none());
    }

    #[test]
    fn test_plane_support_unnormalized_normal_and_direction() {
        let plane: Shape = Shape::Plane {
            normal: Vec3::new(0.0, 0.0, 5.0),
        };
        assert!(plane.support(Vec3::new(0.0, 0.0, 3.0)).is_some());
    }

    #[test]
    fn test_plane_support_zero_direction_is_none() {
        let plane: Shape = Shape::Plane {
            normal: Vec3::new(0.0, 0.0, 1.0),
        };
        assert!(plane.support(Vec3::zeros()).is_none());
    }

    #[test]
    fn test_plane_support_slightly_tilted_is_none() {
        let plane: Shape = Shape::Plane {
            normal: Vec3::new(0.0, 0.0, 1.0),
        };
        assert!(plane.support(Vec3::new(0.1, 0.0, 1.0)).is_none());
    }

    #[test]
    fn test_sphere_face_normals_is_empty() {
        let ball: Shape = Shape::Sphere { radius: 2.0 };
        assert_eq!(ball.face_normals().len(), 0);
    }

    #[test]
    fn test_plane_face_normals_is_normalized() {
        let plane: Shape = Shape::Plane {
            normal: Vec3::new(0.0, 0.0, 5.0),
        };
        let normals: Vec<Vec3> = plane.face_normals();
        assert_eq!(normals.len(), 1);
        assert_eq!(normals[0].z, 1.0);
    }

    #[test]
    fn test_plane_face_normals_tilted_is_unit_length() {
        let plane: Shape = Shape::Plane {
            normal: Vec3::new(3.0, 0.0, 4.0),
        };
        let normals: Vec<Vec3> = plane.face_normals();
        assert_eq!(normals.len(), 1);
        assert_eq!((normals[0].x, normals[0].y, normals[0].z), (0.6, 0.0, 0.8));
    }
}

//! 容差判定测试。

use fastcad_core::{
    math::{Point2, Point3, Vector2, Vector3},
    tolerance::Tolerance,
};

#[test]
fn test_tolerance_default() {
    let tol = Tolerance::default();
    assert_eq!(tol.distance, 1e-9);
    assert_eq!(tol.angle, 1e-9);
}

#[test]
fn test_equals_distance() {
    let tol = Tolerance::default();
    assert!(tol.equals_distance(1.0, 1.0));
    assert!(tol.equals_distance(1.0, 1.0 + 1e-10));
    assert!(!tol.equals_distance(1.0, 1.0 + 1e-8));
}

#[test]
fn test_equals_angle() {
    let tol = Tolerance::default();
    assert!(tol.equals_angle(0.0, 0.0));
    assert!(tol.equals_angle(1.0, 1.0 + 1e-10));
    assert!(!tol.equals_angle(1.0, 1.0 + 1e-8));
}

#[test]
fn test_is_equal_points() {
    let tol = Tolerance::default();
    let p1 = Point3::new(0.0, 0.0, 0.0);
    let p2 = Point3::new(1e-10, 0.0, 0.0);
    assert!(tol.is_equal_points(p1, p2));

    let p3 = Point3::new(1e-8, 0.0, 0.0);
    assert!(!tol.is_equal_points(p1, p3));
}

#[test]
fn test_is_null_vector() {
    let tol = Tolerance::default();
    assert!(tol.is_null_vector(Vector3::ZERO));
    assert!(tol.is_null_vector(Vector3::new(1e-10, 0.0, 0.0)));
    assert!(!tol.is_null_vector(Vector3::X));
}

#[test]
fn test_is_normalized() {
    let tol = Tolerance::default();
    assert!(tol.is_normalized(Vector3::X));
    assert!(tol.is_normalized(Vector3::Y));
    assert!(tol.is_normalized(Vector3::Z));
    assert!(!tol.is_normalized(Vector3::new(2.0, 0.0, 0.0)));
}

#[test]
fn test_same_direction() {
    let tol = Tolerance::default();

    // 相同方向
    assert!(tol.same_direction(Vector3::X, Vector3::X, true));
    assert!(tol.same_direction(Vector3::X, Vector3::new(2.0, 0.0, 0.0), false));

    // 相反方向（也被认为是相同方向）
    assert!(tol.same_direction(Vector3::X, -Vector3::X, true));

    // 垂直方向
    assert!(!tol.same_direction(Vector3::X, Vector3::Y, true));
}

#[test]
fn test_same_not_opposite_direction() {
    let tol = Tolerance::default();

    // 相同方向
    assert!(tol.same_not_opposite_direction(Vector3::X, Vector3::X));
    assert!(tol.same_not_opposite_direction(Vector3::X, Vector3::new(2.0, 0.0, 0.0)));

    // 相反方向（不应该匹配）
    assert!(!tol.same_not_opposite_direction(Vector3::X, -Vector3::X));
}

#[test]
fn test_opposite_direction() {
    let tol = Tolerance::default();

    assert!(tol.opposite_direction(Vector3::X, -Vector3::X));
    assert!(!tol.opposite_direction(Vector3::X, Vector3::X));
}

#[test]
fn test_is_perpendicular() {
    let tol = Tolerance::default();

    // 垂直向量
    assert!(tol.is_perpendicular(Vector3::X, Vector3::Y, true));
    assert!(tol.is_perpendicular(Vector3::X, Vector3::Z, true));
    assert!(tol.is_perpendicular(Vector3::Y, Vector3::Z, true));

    // 非垂直向量
    assert!(!tol.is_perpendicular(Vector3::X, Vector3::X, true));

    // 零向量（被认为与任何向量垂直）
    assert!(tol.is_perpendicular(Vector3::ZERO, Vector3::X, true));
}

#[test]
fn test_is_point_on_plane() {
    let tol = Tolerance::default();

    let plane_origin = Point3::ZERO;
    let plane_normal = Vector3::Z;

    // 在平面上的点
    assert!(tol.is_point_on_plane(Point3::new(1.0, 1.0, 0.0), plane_origin, plane_normal));
    assert!(tol.is_point_on_plane(Point3::new(0.0, 0.0, 1e-10), plane_origin, plane_normal));

    // 不在平面上的点
    assert!(!tol.is_point_on_plane(Point3::new(0.0, 0.0, 1.0), plane_origin, plane_normal));
}

#[test]
fn test_is_collinear() {
    let tol = Tolerance::default();

    // 共线的点
    assert!(tol.is_collinear(
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(2.0, 0.0, 0.0)
    ));

    // 不共线的点
    assert!(!tol.is_collinear(
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(0.0, 1.0, 0.0)
    ));

    // 重合的点（认为共线）
    assert!(tol.is_collinear(
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 0.0, 0.0)
    ));
}

#[test]
fn test_is_null_angle() {
    let tol = Tolerance::default();

    assert!(tol.is_null_angle(0.0));
    assert!(tol.is_null_angle(1e-10));
    assert!(!tol.is_null_angle(1e-8));
}

#[test]
fn test_custom_tolerance() {
    let tol = Tolerance::with_values(1e-6, 1e-5);
    assert_eq!(tol.distance, 1e-6);
    assert_eq!(tol.angle, 1e-5);

    // 使用自定义容差
    assert!(tol.equals_distance(1.0, 1.0 + 1e-7));
    assert!(!tol.equals_distance(1.0, 1.0 + 1e-5));
}

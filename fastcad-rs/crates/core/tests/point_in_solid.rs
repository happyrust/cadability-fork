//! 点内测试（point-in-solid）测试。

use fastcad_core::{math::Point3, tolerance::Tolerance, Solid};

#[test]
fn test_point_in_box() {
    let tol = Tolerance::default();

    // 创建一个轴对齐盒体：[0,0,0] 到 [1,1,1]
    let box_solid = Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0))
        .expect("create box");

    // 盒体内的点
    assert!(box_solid.contains_point(Point3::new(0.5, 0.5, 0.5), tol));
    assert!(box_solid.contains_point(Point3::new(0.1, 0.1, 0.1), tol));
    assert!(box_solid.contains_point(Point3::new(0.9, 0.9, 0.9), tol));

    // 盒体外的点
    assert!(!box_solid.contains_point(Point3::new(-0.1, 0.5, 0.5), tol));
    assert!(!box_solid.contains_point(Point3::new(1.1, 0.5, 0.5), tol));
    assert!(!box_solid.contains_point(Point3::new(0.5, -0.1, 0.5), tol));
    assert!(!box_solid.contains_point(Point3::new(0.5, 1.1, 0.5), tol));
    assert!(!box_solid.contains_point(Point3::new(0.5, 0.5, -0.1), tol));
    assert!(!box_solid.contains_point(Point3::new(0.5, 0.5, 1.1), tol));
}

#[test]
fn test_point_on_box_surface() {
    let tol = Tolerance::default();

    let box_solid = Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0))
        .expect("create box");

    // 面上的点（根据实现，可能在内部或外部）
    // 这里我们主要测试算法不会崩溃
    let _ = box_solid.contains_point(Point3::new(0.0, 0.5, 0.5), tol);
    let _ = box_solid.contains_point(Point3::new(1.0, 0.5, 0.5), tol);
    let _ = box_solid.contains_point(Point3::new(0.5, 0.0, 0.5), tol);
}


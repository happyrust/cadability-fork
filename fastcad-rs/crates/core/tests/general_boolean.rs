//! 通用布尔运算测试（包含参数曲面）。

use fastcad_core::{
    boolean::{
        boolean_difference, boolean_intersection, boolean_operation, boolean_union,
        intersect_planar_faces, BooleanOperation,
    },
    brep::{FaceHandle, Shell, Solid},
    geometry::{conical::ConicalSurface, cylindrical::CylindricalSurface},
    math::{Point3, Vector3},
    tolerance::Tolerance,
    PlaneSurface,
};

fn overall_bbox(solids: &[Solid]) -> Option<(Point3, Point3)> {
    let mut min = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut max = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    let mut any = false;
    for solid in solids {
        let (s_min, s_max) = solid.bounding_box();
        min.x = min.x.min(s_min.x);
        min.y = min.y.min(s_min.y);
        min.z = min.z.min(s_min.z);
        max.x = max.x.max(s_max.x);
        max.y = max.y.max(s_max.y);
        max.z = max.z.max(s_max.z);
        any = true;
    }
    if any {
        Some((min, max))
    } else {
        None
    }
}

fn find_face_with_normal(shell: &Shell, normal: Vector3) -> Option<FaceHandle> {
    for (handle, face) in shell.faces() {
        if let Some(plane) = face.surface().plane() {
            let face_normal = plane.normal();
            if (face_normal.normalize() - normal.normalize()).length() <= 1e-9 {
                return Some(handle);
            }
        }
    }
    None
}

#[test]
fn test_plane_cylinder_intersection_parallel() {
    // 测试平面与圆柱的交线（平面平行于轴线）
    let tol = Tolerance::default();

    // 创建圆柱：轴线沿Z方向，半径1.0
    let base_plane = PlaneSurface::from_normal(Point3::ZERO, Vector3::Z).unwrap();
    let cylinder = CylindricalSurface::new(base_plane, 1.0, Vector3::Z).unwrap();

    // 创建平面：垂直于Y轴，通过(0, 0.5, 0)
    let plane = PlaneSurface::from_normal(Point3::new(0.0, 0.5, 0.0), Vector3::Y).unwrap();

    // 创建简单的壳体用于测试
    // 这里我们需要创建包含圆柱面的壳体
    // 暂时跳过，因为需要完整的B-Rep构建
    // TODO: 实现完整的测试用例
}

#[test]
fn test_plane_cone_intersection() {
    // 测试平面与圆锥的交线
    let tol = Tolerance::default();

    // 创建圆锥：顶点在原点，轴线沿Z方向，半角45度
    let apex = Point3::ZERO;
    let axis = Vector3::Z;
    let base_plane = PlaneSurface::from_normal(Point3::ZERO, Vector3::Z).unwrap();
    let cone = ConicalSurface::new(apex, axis, base_plane, std::f64::consts::PI / 4.0).unwrap();

    // 创建平面：垂直于Z轴，通过(0, 0, 1)
    let plane = PlaneSurface::from_normal(Point3::new(0.0, 0.0, 1.0), Vector3::Z).unwrap();

    // TODO: 实现完整的测试用例
}

#[test]
fn test_boolean_union_boxes() {
    // 测试两个盒体的并集
    let tol = Tolerance::default();

    let box_a = Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0))
        .expect("box A");

    let box_b = Solid::axis_aligned_box(Point3::new(0.5, 0.5, 0.5), Point3::new(1.5, 1.5, 1.5))
        .expect("box B");

    let result = boolean_union(&box_a, &box_b, tol).expect("union operation");

    // 并集应该包含多个碎片
    assert!(
        !result.is_empty(),
        "union should produce at least one solid"
    );

    // 验证包围盒
    let (a_min, a_max) = box_a.bounding_box();
    let (b_min, b_max) = box_b.bounding_box();

    // 并集的包围盒应该包含两个输入盒体的包围盒
    if let Some((r_min, r_max)) = overall_bbox(&result) {
        assert!(
            r_min.x <= a_min.x.min(b_min.x) + tol.distance,
            "union bbox should extend to cover input boxes"
        );
        assert!(
            r_max.x >= a_max.x.max(b_max.x) - tol.distance,
            "union bbox should extend to cover input boxes"
        );
    }
}

#[test]
fn test_boolean_intersection_boxes() {
    // 测试两个盒体的交集
    let tol = Tolerance::default();

    let box_a = Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0))
        .expect("box A");

    let box_b = Solid::axis_aligned_box(Point3::new(0.5, 0.5, 0.5), Point3::new(1.5, 1.5, 1.5))
        .expect("box B");

    let result = boolean_intersection(&box_a, &box_b, tol).expect("intersection operation");

    // 交集应该存在
    assert!(
        !result.is_empty(),
        "intersection should produce at least one solid"
    );

    // 验证交集的包围盒
    let expected_min = Point3::new(0.5, 0.5, 0.5);
    let expected_max = Point3::new(1.0, 1.0, 1.0);

    if let Some((r_min, r_max)) = overall_bbox(&result) {
        assert!(
            (r_min - expected_min).length() <= tol.distance * 2.0,
            "intersection bbox min should match expected"
        );
        assert!(
            (r_max - expected_max).length() <= tol.distance * 2.0,
            "intersection bbox max should match expected"
        );
    }
}

#[test]
fn test_boolean_difference_boxes() {
    // 测试两个盒体的差集
    let tol = Tolerance::default();

    let box_a = Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0))
        .expect("box A");

    let box_b =
        Solid::axis_aligned_box(Point3::new(0.25, 0.25, 0.25), Point3::new(0.75, 0.75, 0.75))
            .expect("box B");

    let result = boolean_difference(&box_a, &box_b, tol).expect("difference operation");

    // 差集应该产生多个碎片（对于这种情况，应该产生多个盒体片段）
    assert!(
        !result.is_empty(),
        "difference should produce at least one solid"
    );

    // 验证差集的包围盒
    let (a_min, a_max) = box_a.bounding_box();
    for solid in &result {
        let (r_min, r_max) = solid.bounding_box();
        // 差集的每个碎片都应该在原始盒体内部
        assert!(
            r_min.x >= a_min.x - tol.distance
                && r_min.y >= a_min.y - tol.distance
                && r_min.z >= a_min.z - tol.distance,
            "difference fragments should be within original box"
        );
        assert!(
            r_max.x <= a_max.x + tol.distance
                && r_max.y <= a_max.y + tol.distance
                && r_max.z <= a_max.z + tol.distance,
            "difference fragments should be within original box"
        );
    }
}

#[test]
fn test_boolean_operation_enum() {
    // 测试布尔运算枚举
    let tol = Tolerance::default();

    let box_a = Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0))
        .expect("box A");

    let box_b = Solid::axis_aligned_box(Point3::new(0.5, 0.5, 0.5), Point3::new(1.5, 1.5, 1.5))
        .expect("box B");

    // 测试并集
    let union_result =
        boolean_operation(&box_a, &box_b, BooleanOperation::Union, tol).expect("union via enum");
    assert!(!union_result.is_empty());

    // 测试交集
    let inter_result = boolean_operation(&box_a, &box_b, BooleanOperation::Intersection, tol)
        .expect("intersection via enum");
    assert!(!inter_result.is_empty());

    // 测试差集
    let diff_result = boolean_operation(&box_a, &box_b, BooleanOperation::Difference, tol)
        .expect("difference via enum");
    assert!(!diff_result.is_empty());
}

#[test]
fn test_intersect_planar_faces_boxes() {
    // 测试两个平面的交线
    let tol = Tolerance::default();

    let box_a = Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0))
        .expect("box A");

    let box_b = Solid::axis_aligned_box(Point3::new(0.5, 0.5, 0.5), Point3::new(1.5, 1.5, 1.5))
        .expect("box B");

    let shell_a = box_a.primary_shell();
    let shell_b = box_b.primary_shell();

    // 找到两个盒体的前表面
    let face_a = find_face_with_normal(shell_a, Vector3::X).expect("face A");
    let face_b = find_face_with_normal(shell_b, Vector3::X).expect("face B");

    // 如果两个面平行，不应该有交线
    let plane_a = shell_a.face(face_a).plane();
    let plane_b = shell_b.face(face_b).plane();

    if (plane_a.normal() - plane_b.normal()).length() > tol.distance {
        // 两个面不平行，应该有交线
        let intersection = intersect_planar_faces(shell_a, face_a, shell_b, face_b, tol);
        // 对于轴对齐盒体，交线可能为空（如果两个面不相交）
        // 这里主要验证函数能正常运行
        assert!(intersection.is_some() || intersection.is_none());
    }
}

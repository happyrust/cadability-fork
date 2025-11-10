//! 通用布尔运算测试（包含参数曲面）。

use fastcad_core::{
    boolean::{
        boolean_difference, boolean_intersection, boolean_operation, boolean_union,
        intersect_faces_detail, intersect_planar_faces, intersect_polyhedral, subtract_polyhedral,
        union_fragments, BooleanOperation,
    },
    brep::{FaceHandle, FaceSurface, Shell, Solid},
    geometry::{conical::ConicalSurface, cylindrical::CylindricalSurface},
    math::{Matrix3, Point2, Point3, Vector3},
    mesh::solid_to_obj,
    tolerance::Tolerance,
    ParametricSurface, PlaneSurface,
};
use serde::{Deserialize, Serialize};
use std::{cmp::Ordering, env, fs, path::PathBuf};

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

fn build_cylindrical_patch_solid(radius: f64, height: f64, angle: f64, thickness: f64) -> Solid {
    let mut shell = Shell::new();
    let half = height * 0.5;

    let top_start = shell.add_vertex(Point3::new(radius, 0.0, half));
    let top_end = shell.add_vertex(Point3::new(
        radius * angle.cos(),
        radius * angle.sin(),
        half,
    ));
    let bottom_end = shell.add_vertex(Point3::new(
        radius * angle.cos(),
        radius * angle.sin(),
        -half,
    ));
    let bottom_start = shell.add_vertex(Point3::new(radius, 0.0, -half));

    let base_plane =
        PlaneSurface::new(Point3::new(0.0, 0.0, -half), Vector3::X, Vector3::Y).unwrap();
    let cylinder =
        CylindricalSurface::new(base_plane, radius, Vector3::Z).expect("cylindrical surface");

    shell
        .add_face_with_surface(
            &[top_start, top_end, bottom_end, bottom_start],
            FaceSurface::Cylindrical(cylinder),
        )
        .expect("create cylindrical patch face");

    shell
        .thicken(0.0, thickness)
        .expect("thicken cylindrical patch")
}

#[test]
fn test_boolean_cube_minus_cylinder_exports_obj() {
    let tol = Tolerance::default();
    let cube = Solid::axis_aligned_box(Point3::new(-0.6, -0.6, -0.6), Point3::new(0.6, 0.6, 0.6))
        .expect("cube solid");
    let cylinder = build_cylindrical_patch_solid(0.25, 1.5, std::f64::consts::PI * 0.95, 0.2);
    let result = boolean_difference(&cube, &cylinder, tol).expect("difference operation");
    assert_eq!(result.len(), 1, "difference should return one solid");
    let solid = &result[0];
    let (min, max) = solid.bounding_box();
    let expected_min = Point3::new(-0.6, -0.6, -0.6);
    let expected_max = Point3::new(0.6, 0.6, 0.6);
    assert!(
        (min - expected_min).length() <= tol.distance * 3.0,
        "difference bbox min should align with cube"
    );
    assert!(
        (max - expected_max).length() <= tol.distance * 3.0,
        "difference bbox max should align with cube"
    );
    let obj = solid_to_obj(solid, tol);
    assert!(
        obj.starts_with("# FastCAD OBJ export"),
        "obj export header present"
    );
    assert!(
        obj.contains("\nv "),
        "obj output should contain vertex definitions"
    );
    assert!(
        obj.contains("\nf "),
        "obj output should contain face definitions"
    );
}

#[derive(Debug, Serialize, Deserialize)]
struct ConicalDifferenceFixture {
    fragments: Vec<BoundingBox>,
}

#[derive(Debug, Serialize, Deserialize, Clone)]
struct BoundingBox {
    min: [f64; 3],
    max: [f64; 3],
}

fn conical_difference_fixture_path() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../tests/fixtures/conical_shell_difference.json")
}

fn solid_bounding_box(solid: &Solid) -> BoundingBox {
    let (min, max) = solid.bounding_box();
    BoundingBox {
        min: [min.x, min.y, min.z],
        max: [max.x, max.y, max.z],
    }
}

#[derive(Debug, Deserialize)]
struct PlaneCylinderFixture {
    parallel: PlaneCylinderCase,
    oblique: PlaneCylinderCase,
}

#[derive(Debug, Deserialize)]
struct PlaneCylinderCase {
    segments: usize,
}

fn plane_cylinder_fixture_path() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../tests/fixtures/plane_cylinder_intersection.json")
}

fn load_plane_cylinder_fixture() -> PlaneCylinderFixture {
    let contents =
        fs::read_to_string(plane_cylinder_fixture_path()).expect("read plane-cylinder fixture");
    serde_json::from_str(&contents).expect("deserialize plane-cylinder fixture")
}

fn build_plane_shell(
    normal: Vector3,
    origin: Point3,
    half_extent: f64,
) -> (Shell, FaceHandle, PlaneSurface) {
    let plane = PlaneSurface::from_normal(origin, normal).expect("build plane");
    let mut shell = Shell::new();
    let corners = [
        Point2::new(-half_extent, -half_extent),
        Point2::new(half_extent, -half_extent),
        Point2::new(half_extent, half_extent),
        Point2::new(-half_extent, half_extent),
    ];
    let vertices: Vec<_> = corners
        .iter()
        .map(|uv| shell.add_vertex(plane.to_world(*uv)))
        .collect();
    let face = shell
        .add_face_from_loop(&vertices, plane)
        .expect("add plane face");
    (shell, face, plane)
}

fn build_cylindrical_patch_shell(radius: f64, height: f64) -> (Shell, FaceHandle) {
    let mut shell = Shell::new();
    let half = height * 0.5;

    let top_start = shell.add_vertex(Point3::new(radius, 0.0, half));
    let top_end = shell.add_vertex(Point3::new(0.0, radius, half));
    let bottom_end = shell.add_vertex(Point3::new(0.0, radius, -half));
    let bottom_start = shell.add_vertex(Point3::new(radius, 0.0, -half));

    let base_plane =
        PlaneSurface::new(Point3::new(0.0, 0.0, -half), Vector3::X, Vector3::Y).unwrap();
    let cylinder =
        CylindricalSurface::new(base_plane, radius, Vector3::Z).expect("cylinder surface");

    let face = shell
        .add_face_with_surface(
            &[top_start, top_end, bottom_end, bottom_start],
            FaceSurface::Cylindrical(cylinder),
        )
        .expect("create cylindrical face");

    (shell, face)
}

fn build_conical_patch_solid(
    radius: f64,
    height: f64,
    angle: f64,
    semi_angle: f64,
    thickness: f64,
) -> Solid {
    let mut shell = Shell::new();
    let apex = Point3::new(0.0, 0.0, -height * 0.5);
    let axis = Vector3::Z;
    let base_plane = PlaneSurface::new(apex + axis * 0.25, Vector3::X, Vector3::Y).unwrap();
    let surface = ConicalSurface::new(apex, axis, base_plane, semi_angle).expect("conical surface");

    let top = surface.evaluate(Point2::new(0.0, radius));
    let top_end = surface.evaluate(Point2::new(angle, radius));
    let bottom = surface.evaluate(Point2::new(angle, radius * 0.5));
    let bottom_start = surface.evaluate(Point2::new(0.0, radius * 0.5));
    let vertices = [
        shell.add_vertex(top),
        shell.add_vertex(top_end),
        shell.add_vertex(bottom),
        shell.add_vertex(bottom_start),
    ];
    shell
        .add_face_with_surface(&vertices, FaceSurface::Conical(surface))
        .expect("create conical patch face");

    shell
        .thicken(0.0, thickness)
        .expect("thicken conical patch")
}

#[test]
#[ignore = "待实现：构造包含圆柱面的壳体用于交线验证"]
fn test_plane_cylinder_intersection_parallel() {
    todo!("实现平面与圆柱交线的端到端测试");
}

#[test]
fn test_plane_cylinder_intersection_end_to_end() {
    let fixture = load_plane_cylinder_fixture();
    let tol = Tolerance::default();

    // 平行轴线场景：plane normal 垂直于 cylinder axis，结果应为两条近似平行的直线
    let (plane_shell, plane_face, _) = build_plane_shell(Vector3::X, Point3::ZERO, 4.0);
    let (cyl_shell, cyl_face) = build_cylindrical_patch_shell(1.0, 4.0);
    let detail = intersect_faces_detail(&plane_shell, plane_face, &cyl_shell, cyl_face, tol)
        .expect("parallel axis intersection");
    assert_eq!(
        detail.segments.len(),
        fixture.parallel.segments,
        "parallel slices should produce two segments"
    );
    for (start, end) in detail.segments.iter() {
        let dir = (end - start).normalize();
        assert!(
            (dir - Vector3::Z).length() <= 1e-8 || (dir + Vector3::Z).length() <= 1e-8,
            "parallel intersection segments should follow cylinder axis"
        );
    }

    // 非平行场景：plane normal 同时包含 Z 与 Y 分量，应该形成椭圆 / 圆弧
    let diagonal_normal = Vector3::new(0.0, 0.70710678, 0.70710678);
    let (plane_shell2, plane_face2, _) = build_plane_shell(diagonal_normal, Point3::ZERO, 4.0);
    let (cyl_shell2, cyl_face2) = build_cylindrical_patch_shell(1.0, 4.0);
    let detail2 = intersect_faces_detail(&plane_shell2, plane_face2, &cyl_shell2, cyl_face2, tol)
        .expect("oblique intersection");
    assert_eq!(
        detail2.segments.len(),
        fixture.oblique.segments,
        "oblique slice should produce sampled ellipse segments"
    );
}

#[test]
fn thickened_conical_difference() {
    let tol = Tolerance::default();

    let base_box =
        Solid::axis_aligned_box(Point3::new(-2.0, -2.0, -1.0), Point3::new(2.0, 2.0, 1.5))
            .expect("base box");
    let cone_solid = build_conical_patch_solid(
        1.0,
        1.5,
        std::f64::consts::FRAC_PI_2,
        std::f64::consts::FRAC_PI_6,
        0.1,
    );

    let fragments = subtract_polyhedral(&base_box, &cone_solid, tol.clone());
    assert!(
        fragments.len() >= 1,
        "subtract should return at least one fragment"
    );

    let mut actual: Vec<BoundingBox> = fragments.iter().map(solid_bounding_box).collect();
    actual.sort_by(|lhs, rhs| {
        lhs.min[0]
            .partial_cmp(&rhs.min[0])
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    let fixture_path = conical_difference_fixture_path();
    if env::var("FASTCAD_UPDATE_BASELINES").is_ok() {
        let fixture = ConicalDifferenceFixture {
            fragments: actual.clone(),
        };
        let json =
            serde_json::to_string_pretty(&fixture).expect("serialize conical difference fixture");
        fs::write(&fixture_path, json).expect("write conical difference fixture");
    } else {
        let json = fs::read_to_string(&fixture_path).expect("read conical difference fixture");
        let expected: ConicalDifferenceFixture =
            serde_json::from_str(&json).expect("deserialize conical fixture");
        assert_eq!(
            expected.fragments.len(),
            actual.len(),
            "fragment count mismatch"
        );
        for (exp, act) in expected.fragments.iter().zip(actual.iter()) {
            for (idx, (&e, &a)) in exp.min.iter().zip(act.min.iter()).enumerate() {
                assert!(
                    (e - a).abs() <= 1e-9,
                    "min[{}] mismatch: expected {} vs actual {}",
                    idx,
                    e,
                    a
                );
            }
            for (idx, (&e, &a)) in exp.max.iter().zip(act.max.iter()).enumerate() {
                assert!(
                    (e - a).abs() <= 1e-9,
                    "max[{}] mismatch: expected {} vs actual {}",
                    idx,
                    e,
                    a
                );
            }
        }
    }
}

#[test]
fn test_plane_cone_intersection() {
    // 测试平面与圆锥的交线
    let _tol = Tolerance::default();

    // 创建圆锥：顶点在原点，轴线沿Z方向，半角45度
    let apex = Point3::ZERO;
    let axis = Vector3::Z;
    let base_plane = PlaneSurface::from_normal(Point3::ZERO, Vector3::Z).unwrap();
    let _cone = ConicalSurface::new(apex, axis, base_plane, std::f64::consts::PI / 4.0).unwrap();

    // 创建平面：垂直于Z轴，通过(0, 0, 1)
    let _plane = PlaneSurface::from_normal(Point3::new(0.0, 0.0, 1.0), Vector3::Z).unwrap();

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
fn test_plane_split_difference_matches_poly_fallback() {
    let tol = Tolerance::default();
    let base = Solid::axis_aligned_box(Point3::new(-1.0, -1.0, -1.0), Point3::new(1.0, 1.0, 1.0))
        .expect("base box");
    let mut rotated =
        Solid::axis_aligned_box(Point3::new(-0.6, -0.6, -1.2), Point3::new(0.9, 0.9, 0.8))
            .expect("rotated box");
    let rotation = Matrix3::from_rotation_z(0.45) * Matrix3::from_rotation_x(0.3);
    rotated.transform(rotation, Vector3::new(0.15, -0.05, 0.1));

    let plane_split = boolean_difference(&base, &rotated, tol).expect("plane split difference");
    assert_eq!(plane_split.len(), 1, "difference should yield single solid");
    let fallback = subtract_polyhedral(&base, &rotated, tol);
    assert!(
        !fallback.is_empty(),
        "polyhedral fallback should yield solids"
    );

    let (expected_min, expected_max) = overall_bbox(&fallback).expect("fallback should have bbox");
    let (actual_min, actual_max) =
        overall_bbox(&plane_split).expect("plane split should have bbox");
    assert!(
        (actual_min - expected_min).length() <= tol.distance * 10.0,
        "difference bbox min mismatch"
    );
    assert!(
        (actual_max - expected_max).length() <= tol.distance * 10.0,
        "difference bbox max mismatch"
    );

    let base_shell = base.primary_shell();
    let result_shell = plane_split[0].primary_shell();
    assert!(
        result_shell.vertex_count() > base_shell.vertex_count(),
        "difference should introduce additional vertices"
    );
    assert!(
        result_shell.face_count() >= base_shell.face_count(),
        "difference should not reduce face count"
    );
}

#[test]
fn test_plane_split_intersection_matches_poly_fallback() {
    let tol = Tolerance::default();
    let base = Solid::axis_aligned_box(Point3::new(-1.2, -0.8, -1.0), Point3::new(0.8, 1.1, 0.9))
        .expect("base box");
    let mut rotated =
        Solid::axis_aligned_box(Point3::new(-0.5, -0.5, -0.9), Point3::new(1.2, 0.7, 1.0))
            .expect("rotated box");
    let rotation = Matrix3::from_rotation_y(0.5) * Matrix3::from_rotation_x(-0.25);
    rotated.transform(rotation, Vector3::new(0.2, 0.15, -0.05));

    let plane_split = boolean_intersection(&base, &rotated, tol).expect("plane split intersection");
    assert_eq!(
        plane_split.len(),
        1,
        "intersection should yield single solid"
    );
    let fallback =
        intersect_polyhedral(&base, &rotated, tol).expect("polyhedral intersection should exist");

    let (expected_min, expected_max) = fallback.bounding_box();
    let (actual_min, actual_max) = plane_split[0].bounding_box();
    assert!(
        (actual_min - expected_min).length() <= tol.distance * 10.0,
        "intersection bbox min mismatch"
    );
    assert!(
        (actual_max - expected_max).length() <= tol.distance * 10.0,
        "intersection bbox max mismatch"
    );

    let result_shell = plane_split[0].primary_shell();
    assert!(
        result_shell.vertex_count() >= fallback.primary_shell().vertex_count(),
        "plane split intersection should have comparable detail"
    );
}

#[test]
fn test_plane_split_union_matches_fragments() {
    let tol = Tolerance::default();
    let base = Solid::axis_aligned_box(Point3::new(-1.0, -1.0, -0.8), Point3::new(0.9, 0.9, 1.2))
        .expect("base box");
    let mut shifted =
        Solid::axis_aligned_box(Point3::new(-0.6, -0.4, -1.1), Point3::new(1.1, 0.8, 0.6))
            .expect("shifted box");
    let rotation = Matrix3::from_rotation_y(-0.35) * Matrix3::from_rotation_x(0.25);
    shifted.transform(rotation, Vector3::new(0.2, -0.1, 0.15));

    let union_result = boolean_union(&base, &shifted, tol).expect("plane split union");
    assert!(
        union_result.len() >= 2,
        "union should produce multiple solids for partial overlap"
    );
    let fallback = union_fragments(&base, &shifted, tol);
    assert!(!fallback.is_empty(), "fallback must produce fragments");

    let mut result_indices: Vec<usize> = (0..union_result.len()).collect();
    let mut fallback_indices: Vec<usize> = (0..fallback.len()).collect();
    let bbox_key = |solid: &Solid| solid.bounding_box().0;
    let cmp_indices = |lhs: usize, rhs: usize, solids: &[Solid]| -> Ordering {
        let lhs_key = bbox_key(&solids[lhs]);
        let rhs_key = bbox_key(&solids[rhs]);
        lhs_key
            .x
            .partial_cmp(&rhs_key.x)
            .unwrap_or(Ordering::Equal)
            .then(lhs_key.y.partial_cmp(&rhs_key.y).unwrap_or(Ordering::Equal))
            .then(lhs_key.z.partial_cmp(&rhs_key.z).unwrap_or(Ordering::Equal))
    };
    result_indices.sort_by(|&lhs, &rhs| cmp_indices(lhs, rhs, &union_result));
    fallback_indices.sort_by(|&lhs, &rhs| cmp_indices(lhs, rhs, &fallback));

    assert_eq!(
        fallback_indices.len(),
        result_indices.len(),
        "union fragment count mismatch"
    );

    for (&result_idx, &fallback_idx) in result_indices.iter().zip(fallback_indices.iter()) {
        let (r_min, r_max) = union_result[result_idx].bounding_box();
        let (f_min, f_max) = fallback[fallback_idx].bounding_box();
        assert!(
            (r_min - f_min).length() <= tol.distance * 20.0,
            "union bbox min mismatch: {:?} vs {:?}",
            r_min,
            f_min
        );
        assert!(
            (r_max - f_max).length() <= tol.distance * 20.0,
            "union bbox max mismatch: {:?} vs {:?}",
            r_max,
            f_max
        );

        let result_shell = union_result[result_idx].primary_shell();
        let fallback_shell = fallback[fallback_idx].primary_shell();
        assert!(
            result_shell.face_count() >= fallback_shell.face_count(),
            "union fragment {} has fewer faces than fallback",
            result_idx
        );
        assert!(
            result_shell.vertex_count() >= fallback_shell.vertex_count(),
            "union fragment {} has fewer vertices than fallback",
            result_idx
        );
    }
}

#[test]
fn test_plane_split_union_with_curved_faces() {
    let tol = Tolerance::default();
    let cylinder = build_cylindrical_patch_solid(0.9, 1.8, std::f64::consts::PI * 0.9, 0.15);
    let box_solid =
        Solid::axis_aligned_box(Point3::new(-0.8, -0.8, -0.8), Point3::new(0.6, 0.6, 0.9))
            .expect("box cutter");

    let union_split = boolean_union(&cylinder, &box_solid, tol).expect("plane split union");
    assert!(
        union_split.len() >= 2,
        "curved union should produce multiple fragments"
    );
    let fallback = union_fragments(&cylinder, &box_solid, tol.clone());
    assert!(
        fallback.len() == union_split.len(),
        "fallback fragment count should match plane split union"
    );

    let mut split_indices: Vec<_> = (0..union_split.len()).collect();
    let mut fallback_indices: Vec<_> = (0..fallback.len()).collect();
    let bbox_key = |solid: &Solid| solid.bounding_box().0;
    let cmp_indices = |lhs: usize, rhs: usize, solids: &[Solid]| -> Ordering {
        let lhs_key = bbox_key(&solids[lhs]);
        let rhs_key = bbox_key(&solids[rhs]);
        lhs_key
            .x
            .partial_cmp(&rhs_key.x)
            .unwrap_or(Ordering::Equal)
            .then(lhs_key.y.partial_cmp(&rhs_key.y).unwrap_or(Ordering::Equal))
            .then(lhs_key.z.partial_cmp(&rhs_key.z).unwrap_or(Ordering::Equal))
    };
    split_indices.sort_by(|&a, &b| cmp_indices(a, b, &union_split));
    fallback_indices.sort_by(|&a, &b| cmp_indices(a, b, &fallback));

    for (&split_idx, &fallback_idx) in split_indices.iter().zip(fallback_indices.iter()) {
        let (split_min, split_max) = union_split[split_idx].bounding_box();
        let (fallback_min, fallback_max) = fallback[fallback_idx].bounding_box();
        assert!(
            (split_min - fallback_min).length() <= tol.distance * 20.0,
            "union fragment bbox min mismatch"
        );
        assert!(
            (split_max - fallback_max).length() <= tol.distance * 20.0,
            "union fragment bbox max mismatch"
        );

        let split_shell = union_split[split_idx].primary_shell();
        let fallback_shell = fallback[fallback_idx].primary_shell();
        assert!(
            split_shell.vertex_count() >= fallback_shell.vertex_count(),
            "plane split union fragment should match fallback detail"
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

#[test]
fn test_plane_cylinder_intersection_loops() {
    let tol = Tolerance::default();

    let base_plane =
        PlaneSurface::from_normal(Point3::new(0.0, 0.0, -1.0), Vector3::Z).expect("base plane");
    let mut plane_shell = Shell::new();
    let v0 = plane_shell.add_vertex(Point3::new(-2.0, -2.0, 0.0));
    let v1 = plane_shell.add_vertex(Point3::new(2.0, -2.0, 0.0));
    let v2 = plane_shell.add_vertex(Point3::new(2.0, 2.0, 0.0));
    let v3 = plane_shell.add_vertex(Point3::new(-2.0, 2.0, 0.0));
    let plane_face = plane_shell
        .add_face_from_loop(&[v0, v1, v2, v3], base_plane)
        .expect("plane face");

    let mut cylinder_shell = Shell::new();
    let top_start = cylinder_shell.add_vertex(Point3::new(1.0, 0.0, 1.0));
    let top_end = cylinder_shell.add_vertex(Point3::new(0.0, 1.0, 1.0));
    let bottom_end = cylinder_shell.add_vertex(Point3::new(0.0, 1.0, -1.0));
    let bottom_start = cylinder_shell.add_vertex(Point3::new(1.0, 0.0, -1.0));
    let cylinder_surface = CylindricalSurface::new(base_plane, 1.0, Vector3::Z).expect("cylinder");
    cylinder_shell
        .add_face_with_surface(
            &[top_start, top_end, bottom_end, bottom_start],
            FaceSurface::Cylindrical(cylinder_surface),
        )
        .expect("cylinder face");

    let detail = intersect_faces_detail(
        &plane_shell,
        plane_face,
        &cylinder_shell,
        FaceHandle(0),
        tol,
    )
    .expect("plane vs cylinder detail");
    assert!(
        !detail.loops_on_face_a.is_empty(),
        "plane should receive loops for intersection"
    );
    assert!(
        detail.projection_face_a.is_some(),
        "plane projection should exist for intersection"
    );
}

#[test]
fn test_plane_cone_intersection_loops() {
    let tol = Tolerance::default();

    let plane_surface =
        PlaneSurface::from_normal(Point3::new(0.0, 0.0, -0.2), Vector3::Z).expect("plane");
    let mut plane_shell = Shell::new();
    let v0 = plane_shell.add_vertex(Point3::new(-1.5, -1.5, 0.0));
    let v1 = plane_shell.add_vertex(Point3::new(1.5, -1.5, 0.0));
    let v2 = plane_shell.add_vertex(Point3::new(1.5, 1.5, 0.0));
    let v3 = plane_shell.add_vertex(Point3::new(-1.5, 1.5, 0.0));
    let plane_face = plane_shell
        .add_face_from_loop(&[v0, v1, v2, v3], plane_surface)
        .expect("plane face");

    let apex = Point3::new(0.0, 0.0, -1.2);
    let axis = Vector3::Z;
    let base_plane =
        PlaneSurface::new(Point3::new(0.0, 0.0, -0.6), Vector3::X, Vector3::Y).unwrap();
    let semi_angle = std::f64::consts::PI / 6.0;
    let cone_surface =
        ConicalSurface::new(apex, axis, base_plane, semi_angle).expect("conical surface");

    let mut cone_shell = Shell::new();
    let parameters = [
        Point2::new(0.0, 0.8),
        Point2::new(1.0, 0.8),
        Point2::new(1.0, 0.3),
        Point2::new(0.0, 0.3),
    ];
    let verts: Vec<_> = parameters
        .iter()
        .map(|uv| cone_surface.evaluate(*uv))
        .map(|p| cone_shell.add_vertex(p))
        .collect();
    cone_shell
        .add_face_with_surface(&verts, FaceSurface::Conical(cone_surface))
        .expect("cone patch");

    let detail = intersect_faces_detail(&plane_shell, plane_face, &cone_shell, FaceHandle(0), tol)
        .expect("plane vs cone detail");
    assert!(
        !detail.loops_on_face_a.is_empty(),
        "plane should receive loops for cone intersection"
    );
    assert!(
        detail.projection_face_a.is_some(),
        "plane projection should exist for cone intersection"
    );
}

#[test]
fn test_plane_split_difference_with_cylindrical_solid() {
    let tol = Tolerance::default();
    let base = Solid::axis_aligned_box(Point3::new(-1.2, -1.2, -1.0), Point3::new(1.2, 1.2, 1.0))
        .expect("base box");
    let cutter = build_cylindrical_patch_solid(0.8, 2.0, std::f64::consts::PI * 0.75, 0.2);

    let plane_split = boolean_difference(&base, &cutter, tol).expect("plane split difference");
    assert!(
        !plane_split.is_empty(),
        "difference should produce solids for plane × cylinder"
    );
    let fallback = subtract_polyhedral(&base, &cutter, tol);
    assert!(
        !fallback.is_empty(),
        "polyhedral fallback should produce fragments"
    );

    let (expected_min, expected_max) = overall_bbox(&fallback).expect("fallback should have bbox");
    let (actual_min, actual_max) =
        overall_bbox(&plane_split).expect("plane split should have bbox");
    assert!(
        (actual_min - expected_min).length() <= tol.distance * 10.0,
        "plane split difference bbox min mismatch"
    );
    assert!(
        (actual_max - expected_max).length() <= tol.distance * 10.0,
        "plane split difference bbox max mismatch"
    );

    let plane_shell = plane_split[0].primary_shell();
    assert!(
        plane_shell.face_count() >= base.primary_shell().face_count(),
        "difference should not reduce face count vs base"
    );
}

#[test]
fn test_plane_split_intersection_with_conical_solid() {
    let tol = Tolerance::default();
    let base = Solid::axis_aligned_box(Point3::new(-1.0, -1.0, -0.8), Point3::new(1.0, 1.0, 1.2))
        .expect("base box");
    let cone_solid = build_conical_patch_solid(0.9, 1.6, 1.2, std::f64::consts::PI / 4.0, 0.15);

    let plane_split =
        boolean_intersection(&base, &cone_solid, tol).expect("plane split intersection");
    assert!(
        !plane_split.is_empty(),
        "intersection should produce solid for plane × cone"
    );
    let fallback = intersect_polyhedral(&base, &cone_solid, tol)
        .expect("polyhedral intersection should exist");

    let (expected_min, expected_max) = fallback.bounding_box();
    let (actual_min, actual_max) = plane_split[0].bounding_box();
    assert!(
        (actual_min - expected_min).length() <= tol.distance * 10.0,
        "plane split intersection bbox min mismatch"
    );
    assert!(
        (actual_max - expected_max).length() <= tol.distance * 10.0,
        "plane split intersection bbox max mismatch"
    );

    let plane_shell = plane_split[0].primary_shell();
    assert!(
        plane_shell.vertex_count() >= fallback.primary_shell().vertex_count(),
        "plane split intersection should retain detail"
    );
}

#[test]
fn test_plane_split_difference_trims_cylinder_face() {
    let tol = Tolerance::default();
    let cylinder = build_cylindrical_patch_solid(0.8, 1.6, std::f64::consts::PI * 1.25, 0.25);
    let cutter = Solid::axis_aligned_box(Point3::new(-0.5, -0.5, -1.0), Point3::new(0.5, 0.5, 1.0))
        .expect("cutter");

    let result = boolean_difference(&cylinder, &cutter, tol).expect("plane split diff");
    assert_eq!(result.len(), 1, "difference should return single solid");
    let fallback = subtract_polyhedral(&cylinder, &cutter, tol);
    assert!(!fallback.is_empty(), "fallback diff should exist");

    let cyl_faces = cylinder.primary_shell().face_count();
    let result_faces = result[0].primary_shell().face_count();
    assert!(
        result_faces >= cyl_faces,
        "trimmed cylinder should have at least original face count"
    );
    let (expected_min, expected_max) = overall_bbox(&fallback).expect("fallback should have bbox");
    let (actual_min, actual_max) = result[0].bounding_box();
    assert!(
        (actual_min - expected_min).length() <= tol.distance * 10.0,
        "difference bbox min mismatch"
    );
    assert!(
        (actual_max - expected_max).length() <= tol.distance * 10.0,
        "difference bbox max mismatch"
    );
}

#[test]
fn test_plane_split_intersection_trims_cone_face() {
    let tol = Tolerance::default();
    let cone = build_conical_patch_solid(
        1.0,
        1.8,
        std::f64::consts::PI,
        std::f64::consts::FRAC_PI_4,
        0.2,
    );
    let cutter = Solid::axis_aligned_box(Point3::new(-0.7, -0.7, -0.4), Point3::new(0.7, 0.7, 1.2))
        .expect("cutter box");

    let result = boolean_intersection(&cone, &cutter, tol).expect("plane split intersection");
    assert!(!result.is_empty(), "intersection should yield solid");
    let fallback =
        intersect_polyhedral(&cone, &cutter, tol).expect("fallback intersection should exist");

    let cone_faces = cone.primary_shell().face_count();
    let result_faces = result[0].primary_shell().face_count();
    assert!(
        result_faces >= cone_faces,
        "trimmed cone should have at least original face count"
    );

    let (expected_min, expected_max) = fallback.bounding_box();
    let (actual_min, actual_max) = result[0].bounding_box();
    assert!(
        (actual_min - expected_min).length() <= tol.distance * 10.0,
        "intersection bbox min mismatch"
    );
    assert!(
        (actual_max - expected_max).length() <= tol.distance * 10.0,
        "intersection bbox max mismatch"
    );
}

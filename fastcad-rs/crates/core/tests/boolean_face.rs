use fastcad_core::ParametricSurface;
use fastcad_core::{
    boolean::{
        build_loops_from_segments, clip_plane_face_to_shell, collect_plane_face_intersections,
        create_plane_faces_from_loops, face_projection_with_intersections,
        intersect_face_loops_classified, intersect_faces, intersect_faces_detail,
        intersect_faces_loops, intersect_faces_loops_classified, intersect_line_with_face,
        FaceClipMode, FaceProjection,
    },
    geometry::{
        bspline::{BsplineSurface, KnotVector},
        conical::ConicalSurface,
        cylindrical::CylindricalSurface,
        line::Line,
        plane::PlaneSurface,
    },
    math::{Point2, Point3, Vector3},
    tolerance::Tolerance,
    FaceHandle, FaceSurface, Shell, Solid,
};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_3};

fn spline_knots(values: &[f64], mults: &[usize]) -> KnotVector {
    KnotVector::new(values.to_vec(), mults.to_vec()).expect("有效 knot 向量")
}

fn find_face_with_normal(shell: &Shell, normal: Vector3) -> FaceHandle {
    for (handle, face) in shell.faces() {
        let plane = face.plane();
        if (plane.normal().normalize() - normal.normalize()).length() <= 1e-9 {
            return handle;
        }
    }
    panic!("face with requested normal not found");
}

#[test]
fn face_projection_from_box_top_face() {
    let tol = Tolerance::default();
    let solid =
        Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0)).unwrap();
    let shell = solid.primary_shell();
    let face = find_face_with_normal(shell, Vector3::new(0.0, 0.0, 1.0));
    let projection = FaceProjection::from_face(shell, face, tol).expect("projection");
    let plane = projection.surface.plane().expect("平面投影");
    assert_eq!(projection.loops.len(), 1);
    let loop0 = &projection.loops[0];
    assert!(!loop0.is_hole);
    assert_eq!(loop0.points.len(), 4);
    let expected = [
        Point2::new(0.0, 0.0),
        Point2::new(1.0, 0.0),
        Point2::new(1.0, 1.0),
        Point2::new(0.0, 1.0),
    ];
    for p in loop0.points.iter() {
        assert!(
            expected.iter().any(|e| (*p - *e).length() <= 1e-9),
            "unexpected point {:?}",
            p
        );
    }
    let reconstructed = projection.to_world_loop(&loop0.points);
    let mut projected_again: Vec<Point2> =
        reconstructed.iter().map(|p| plane.to_local(*p)).collect();
    projected_again.sort_by(|a, b| {
        a.x.partial_cmp(&b.x)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(a.y.partial_cmp(&b.y).unwrap_or(std::cmp::Ordering::Equal))
    });
    let mut expected_sorted = expected.to_vec();
    expected_sorted.sort_by(|a, b| {
        a.x.partial_cmp(&b.x)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(a.y.partial_cmp(&b.y).unwrap_or(std::cmp::Ordering::Equal))
    });
    for (a, b) in projected_again.iter().zip(expected_sorted.iter()) {
        assert!((*a - *b).length() <= 1e-9, "reprojection mismatch");
    }
}

#[test]
fn face_projection_bspline_surface_loops() {
    let tol = Tolerance::default();
    let mut shell = Shell::new();
    let pts = [
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(0.0, 1.0, 0.0),
    ];
    let handles: Vec<_> = pts.iter().map(|p| shell.add_vertex(*p)).collect();
    let knots = spline_knots(&[0.0, 1.0], &[2, 2]);
    let surface = BsplineSurface::new(
        pts.to_vec(),
        2,
        2,
        None,
        knots.clone(),
        knots.clone(),
        1,
        1,
        false,
        false,
    )
    .expect("create bspline surface");
    let face = shell
        .add_face_with_surface(&handles, FaceSurface::Bspline(surface))
        .expect("add bspline face");
    let projection = FaceProjection::from_face(&shell, face, tol).expect("projection");
    assert_eq!(projection.loops.len(), 1);
    let loop0 = &projection.loops[0];
    assert!(!loop0.is_hole);
    assert_eq!(loop0.points.len(), 4);
}

#[test]
fn build_loops_from_segments_reconstructs_square() {
    let segments = vec![
        (Point2::new(0.0, 0.0), Point2::new(1.0, 0.0)),
        (Point2::new(1.0, 0.0), Point2::new(1.0, 1.0)),
        (Point2::new(1.0, 1.0), Point2::new(0.0, 1.0)),
        (Point2::new(0.0, 1.0), Point2::new(0.0, 0.0)),
    ];
    let loops = build_loops_from_segments(&segments, 1e-9);
    assert_eq!(loops.len(), 1);
    let loop0 = &loops[0];
    assert_eq!(loop0.len(), 4);
    let area = loop0.windows(2).fold(0.0, |acc, pair| {
        acc + pair[0].x * pair[1].y - pair[1].x * pair[0].y
    }) + loop0.last().unwrap().x * loop0[0].y
        - loop0[0].x * loop0.last().unwrap().y;
    assert!(area > 0.0);
}

#[test]
fn build_loops_handles_split_segments() {
    let segments = vec![
        (Point2::new(0.0, 0.0), Point2::new(0.5, 0.0)),
        (Point2::new(0.5, 0.0), Point2::new(1.0, 0.0)),
        (Point2::new(1.0, 0.0), Point2::new(1.0, 0.5)),
        (Point2::new(1.0, 0.5), Point2::new(1.0, 1.0)),
        (Point2::new(1.0, 1.0), Point2::new(0.5, 1.0)),
        (Point2::new(0.5, 1.0), Point2::new(0.0, 1.0)),
        (Point2::new(0.0, 1.0), Point2::new(0.0, 0.5)),
        (Point2::new(0.0, 0.5), Point2::new(0.0, 0.0)),
    ];
    let loops = build_loops_from_segments(&segments, 1e-9);
    assert_eq!(loops.len(), 1);
    assert_eq!(loops[0].len(), 4);
}

#[test]
fn intersect_line_with_planar_face_single_point() {
    let tol = Tolerance::default();
    let solid =
        Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0)).unwrap();
    let shell = solid.primary_shell();
    let face = find_face_with_normal(shell, Vector3::new(0.0, 0.0, 1.0));
    let line = Line::new(Point3::new(0.5, 0.5, -1.0), Point3::new(0.5, 0.5, 2.0));
    let hits = intersect_line_with_face(shell, face, &line, tol);
    assert_eq!(hits.len(), 1);
    let hit = hits[0];
    assert!((hit.z - 1.0).abs() <= 1e-9);
    assert!((hit.x - 0.5).abs() <= 1e-9);
    assert!((hit.y - 0.5).abs() <= 1e-9);
}

#[test]
fn intersect_line_with_planar_face_segment_clip() {
    let tol = Tolerance::default();
    let solid =
        Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0)).unwrap();
    let shell = solid.primary_shell();
    let face = find_face_with_normal(shell, Vector3::new(0.0, 0.0, 1.0));
    let line = Line::new(Point3::new(0.2, 0.2, 1.0), Point3::new(0.8, 0.2, 1.0));
    let hits = intersect_line_with_face(shell, face, &line, tol);
    assert_eq!(hits.len(), 2);
    let mut sorted = hits.clone();
    sorted.sort_by(|a, b| a.x.partial_cmp(&b.x).unwrap());
    assert!((sorted[0] - Point3::new(0.2, 0.2, 1.0)).length() <= 1e-9);
    assert!((sorted[1] - Point3::new(0.8, 0.2, 1.0)).length() <= 1e-9);
}

#[test]
fn intersect_line_with_planar_face_no_intersection() {
    let tol = Tolerance::default();
    let solid =
        Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0)).unwrap();
    let shell = solid.primary_shell();
    let face = find_face_with_normal(shell, Vector3::new(0.0, 0.0, 1.0));
    let line = Line::new(Point3::new(1.2, 0.5, 1.0), Point3::new(1.5, 0.5, 1.0));
    let hits = intersect_line_with_face(shell, face, &line, tol);
    assert!(hits.is_empty());
}

#[test]
fn intersect_faces_returns_single_segment() {
    let tol = Tolerance::default();
    let box_a =
        Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0)).unwrap();
    let box_b =
        Solid::axis_aligned_box(Point3::new(0.5, -0.5, 0.0), Point3::new(1.5, 1.5, 1.5)).unwrap();

    let shell_a = box_a.primary_shell();
    let shell_b = box_b.primary_shell();

    let face_a = find_face_with_normal(shell_a, Vector3::new(0.0, 0.0, 1.0));
    let face_b = find_face_with_normal(shell_b, Vector3::new(-1.0, 0.0, 0.0));

    let segments = intersect_faces(shell_a, face_a, shell_b, face_b, tol)
        .expect("expected intersection segments");
    assert_eq!(segments.len(), 1);
    let (start, end) = segments[0];
    assert!((start.z - 1.0).abs() <= 1e-9 && (end.z - 1.0).abs() <= 1e-9);
    assert!((start.x - 0.5).abs() <= 1e-9 && (end.x - 0.5).abs() <= 1e-9);
    let mut ys = [start.y, end.y];
    ys.sort_by(|a, b| a.partial_cmp(b).unwrap());
    assert!((ys[0] - 0.0).abs() <= 1e-9);
    assert!((ys[1] - 1.0).abs() <= 1e-9);
}

#[test]
fn intersect_faces_none_when_disjoint() {
    let tol = Tolerance::default();
    let box_a =
        Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0)).unwrap();
    let box_b =
        Solid::axis_aligned_box(Point3::new(2.0, 2.0, 2.0), Point3::new(3.0, 3.0, 3.0)).unwrap();

    let shell_a = box_a.primary_shell();
    let shell_b = box_b.primary_shell();

    let face_a = find_face_with_normal(shell_a, Vector3::new(0.0, 0.0, 1.0));
    let face_b = find_face_with_normal(shell_b, Vector3::new(0.0, 0.0, 1.0));

    assert!(intersect_faces(shell_a, face_a, shell_b, face_b, tol).is_none());
}

#[test]
fn intersect_line_with_cylindrical_face_hits() {
    let tol = Tolerance::default();
    let (shell, face, _) = build_cylindrical_patch_shell();
    let line = Line::new(Point3::new(2.0, 0.0, 0.5), Point3::new(-1.0, 0.0, 0.5));
    let hits = intersect_line_with_face(&shell, face, &line, tol);
    assert_eq!(hits.len(), 1);
    let hit = hits[0];
    assert!((hit.x - 1.0).abs() <= 1e-9);
    assert!((hit.z - 0.5).abs() <= 1e-9);
}

#[test]
fn intersect_faces_cylinder_plane_segment() {
    let tol = Tolerance::default();
    let (cyl_shell, cyl_face, _) = build_cylindrical_patch_shell();
    let (plane_shell, plane_face) = build_plane_cut_face();

    let segments = intersect_faces(&cyl_shell, cyl_face, &plane_shell, plane_face, tol)
        .expect("expected intersection");
    assert_eq!(segments.len(), 1);
    let (start, end) = segments[0];
    assert!((start.x - 1.0).abs() <= 1e-9);
    assert!((end.x - 1.0).abs() <= 1e-9);
}

#[test]
fn intersect_line_with_conical_face_hits() {
    let tol = Tolerance::default();
    let (shell, face, cone) = build_conical_patch_shell();
    let target = cone.evaluate(Point2::new(0.0, 1.0));
    let line = Line::new(
        target + Vector3::new(0.0, -1.0, 0.0),
        target + Vector3::new(0.0, 1.0, 0.0),
    );
    let hits = intersect_line_with_face(&shell, face, &line, tol);
    assert_eq!(hits.len(), 1);
    assert!((hits[0] - target).length() <= 1e-9);
}

#[test]
fn intersect_faces_loops_cylinder_plane_circle() {
    let tol = Tolerance::default();
    let (cyl_shell, cyl_face, _) = build_cylindrical_patch_shell();
    let (plane_shell, plane_face) = build_plane_cap_face();
    let loops = intersect_faces_loops(&cyl_shell, cyl_face, &plane_shell, plane_face, tol)
        .expect("closed loop expected");
    assert_eq!(loops.len(), 1);
    let loop_points = &loops[0];
    assert!(loop_points.len() > 6);
    let first = loop_points.first().unwrap();
    let last = loop_points.last().unwrap();
    assert!((*first - *last).length() <= 1e-6);
}

#[test]
fn intersect_face_loops_classified_outer_loop() {
    let tol = Tolerance::default();
    let (cyl_shell, cyl_face, _) = build_cylindrical_patch_shell();
    let (plane_shell, plane_face) = build_plane_cap_face();
    let loops =
        intersect_face_loops_classified(&plane_shell, plane_face, &cyl_shell, cyl_face, tol)
            .expect("classified loops");
    assert_eq!(loops.len(), 1);
    assert!(!loops[0].is_hole);
    let pts = &loops[0].points;
    assert!(pts.len() > 6);
    assert!((pts.first().unwrap() - pts.last().unwrap()).length() <= 1e-6);
}

#[test]
fn intersect_faces_loops_classified_both() {
    let tol = Tolerance::default();
    let (cyl_shell, cyl_face, _) = build_cylindrical_patch_shell();
    let (plane_shell, plane_face) = build_plane_cap_face();
    let (loops_plane, loops_cyl) =
        intersect_faces_loops_classified(&plane_shell, plane_face, &cyl_shell, cyl_face, tol)
            .expect("both faces classification");
    assert_eq!(loops_plane.len(), 1);
    assert_eq!(loops_cyl.len(), 1);
    assert!(!loops_plane[0].is_hole);
    assert!(!loops_cyl[0].is_hole);
}

#[test]
fn intersect_faces_detail_contains_loops() {
    let tol = Tolerance::default();
    let (cyl_shell, cyl_face, _) = build_cylindrical_patch_shell();
    let (plane_shell, plane_face) = build_plane_cap_face();
    let detail = intersect_faces_detail(&plane_shell, plane_face, &cyl_shell, cyl_face, tol)
        .expect("detailed intersection");
    assert!(!detail.segments.is_empty());
    assert_eq!(detail.loops_on_face_a.len(), 1);
    assert_eq!(detail.loops_on_face_b.len(), 1);
    assert!(detail.projection_face_a.is_some());
    assert!(detail.projection_face_b.is_some());
}

#[test]
fn face_projection_accepts_intersection_loops() {
    let tol = Tolerance::default();
    let (plane_shell, plane_face) = build_plane_cap_face();
    let projection = FaceProjection::from_face(&plane_shell, plane_face, tol).expect("projection");
    let (cyl_shell, cyl_face, _) = build_cylindrical_patch_shell();
    let loops_on_plane =
        intersect_face_loops_classified(&plane_shell, plane_face, &cyl_shell, cyl_face, tol)
            .expect("loops on plane");
    let mut projection = projection;
    let before = projection.loops.len();
    projection.add_intersection_loops(&loops_on_plane, tol.distance);
    assert_eq!(projection.loops.len(), before + loops_on_plane.len());

    let world = projection
        .clipped_world_loops(&loops_on_plane, FaceClipMode::Merge, tol.distance)
        .expect("clipped loops");
    assert!(!world.is_empty());
    assert!(world[0].0.len() >= 3);
}

#[test]
fn face_projection_replace_mode() {
    let tol = Tolerance::default();
    let (plane_shell, plane_face) = build_plane_cap_face();
    let projection = FaceProjection::from_face(&plane_shell, plane_face, tol).expect("projection");
    let (cyl_shell, cyl_face, _) = build_cylindrical_patch_shell();
    let loops_on_plane =
        intersect_face_loops_classified(&plane_shell, plane_face, &cyl_shell, cyl_face, tol)
            .expect("loops on plane");
    let world = projection
        .clipped_world_loops(
            &loops_on_plane,
            FaceClipMode::ReplaceWithIntersections,
            tol.distance,
        )
        .expect("replace loops");
    assert_eq!(world.len(), loops_on_plane.len());
}

#[test]
fn create_plane_face_from_clipped_loops() {
    let tol = Tolerance::default();
    let (plane_shell, plane_face) = build_plane_cap_face();
    let projection = FaceProjection::from_face(&plane_shell, plane_face, tol).expect("projection");
    let (cyl_shell, cyl_face, _) = build_cylindrical_patch_shell();
    let loops_on_plane =
        intersect_face_loops_classified(&plane_shell, plane_face, &cyl_shell, cyl_face, tol)
            .expect("loops on plane");
    let detail_projection =
        face_projection_with_intersections(&plane_shell, plane_face, &loops_on_plane, tol)
            .expect("detail projection");
    let world_loops = detail_projection
        .clipped_world_loops(&loops_on_plane, FaceClipMode::Merge, tol.distance)
        .expect("world loops");

    let mut shell = Shell::new();
    let faces = create_plane_faces_from_loops(
        &mut shell,
        projection.surface.plane().expect("plane"),
        &world_loops,
        tol.distance,
        None,
    )
    .expect("created faces");
    assert!(!faces.is_empty());
    assert!(shell.face_count() >= faces.len());
}

#[test]
fn clip_plane_face_to_shell_creates_faces() {
    let tol = Tolerance::default();
    let (mut plane_shell, plane_face) = build_plane_cap_face();
    let (cyl_shell, cyl_face, _) = build_cylindrical_patch_shell();
    let loops_on_plane =
        intersect_face_loops_classified(&plane_shell, plane_face, &cyl_shell, cyl_face, tol)
            .expect("loops on plane");
    let face_count_before = plane_shell.face_count();
    let faces = clip_plane_face_to_shell(
        &mut plane_shell,
        plane_face,
        &loops_on_plane,
        FaceClipMode::Merge,
        tol,
    )
    .expect("faces created");
    assert!(!faces.is_empty());
    assert!(plane_shell.face_count() >= face_count_before + faces.len());
}

#[test]
fn collect_plane_face_intersections_finds_pairs() {
    let tol = Tolerance::default();
    let solid_a = Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0))
        .expect("solid a");
    let solid_b = Solid::axis_aligned_box(Point3::new(0.5, 0.5, 0.0), Point3::new(1.5, 1.5, 1.0))
        .expect("solid b");
    let shell_a = solid_a.primary_shell();
    let shell_b = solid_b.primary_shell();
    let pairs = collect_plane_face_intersections(shell_a, shell_b, tol);
    assert!(!pairs.is_empty());
    assert!(pairs.iter().all(|pair| !pair.detail.segments.is_empty()));
}

fn build_cylindrical_patch_shell() -> (Shell, FaceHandle, CylindricalSurface) {
    let mut shell = Shell::new();
    let base_plane = PlaneSurface::new(Point3::new(0.0, 0.0, 0.0), Vector3::X, Vector3::Y).unwrap();
    let cylinder = CylindricalSurface::new(base_plane, 1.0, Vector3::Z).expect("cylinder");

    let v0 = cylinder.evaluate(Point2::new(0.0, 0.0));
    let v1 = cylinder.evaluate(Point2::new(FRAC_PI_2, 0.0));
    let v2 = cylinder.evaluate(Point2::new(FRAC_PI_2, 1.0));
    let v3 = cylinder.evaluate(Point2::new(0.0, 1.0));

    let vertices = [
        shell.add_vertex(v0),
        shell.add_vertex(v1),
        shell.add_vertex(v2),
        shell.add_vertex(v3),
    ];

    let face = shell
        .add_face_with_surface(&vertices, FaceSurface::Cylindrical(cylinder))
        .expect("append cylindrical face");
    (shell, face, cylinder)
}

fn build_plane_cut_face() -> (Shell, FaceHandle) {
    let mut shell = Shell::new();
    let plane = PlaneSurface::new(Point3::new(1.0, 0.0, 0.0), Vector3::Z, Vector3::Y).unwrap();
    let verts = [
        shell.add_vertex(Point3::new(1.0, -0.2, 0.0)),
        shell.add_vertex(Point3::new(1.0, 0.2, 0.0)),
        shell.add_vertex(Point3::new(1.0, 0.2, 1.0)),
        shell.add_vertex(Point3::new(1.0, -0.2, 1.0)),
    ];
    let face = shell
        .add_face_with_surface(&verts, FaceSurface::Plane(plane))
        .expect("append plane face");
    (shell, face)
}

fn build_plane_cap_face() -> (Shell, FaceHandle) {
    let mut shell = Shell::new();
    let plane = PlaneSurface::new(Point3::new(0.0, 0.0, 0.5), Vector3::X, Vector3::Y).unwrap();
    let verts = [
        shell.add_vertex(Point3::new(-1.2, -1.2, 0.5)),
        shell.add_vertex(Point3::new(1.2, -1.2, 0.5)),
        shell.add_vertex(Point3::new(1.2, 1.2, 0.5)),
        shell.add_vertex(Point3::new(-1.2, 1.2, 0.5)),
    ];
    let face = shell
        .add_face_with_surface(&verts, FaceSurface::Plane(plane))
        .expect("append plane cap face");
    (shell, face)
}

fn build_conical_patch_shell() -> (Shell, FaceHandle, ConicalSurface) {
    let mut shell = Shell::new();
    let apex = Point3::new(0.0, 0.0, -0.5);
    let axis = Vector3::Z;
    let base_plane = PlaneSurface::new(Point3::new(0.0, 0.0, 0.0), Vector3::X, Vector3::Y).unwrap();
    let semi_angle = std::f64::consts::PI / 6.0;
    let cone = ConicalSurface::new(apex, axis, base_plane, semi_angle).expect("cone");

    let v0 = cone.evaluate(Point2::new(0.0, 0.8));
    let v1 = cone.evaluate(Point2::new(FRAC_PI_3, 0.8));
    let v2 = cone.evaluate(Point2::new(FRAC_PI_3, 1.2));
    let v3 = cone.evaluate(Point2::new(0.0, 1.2));

    let vertices = [
        shell.add_vertex(v0),
        shell.add_vertex(v1),
        shell.add_vertex(v2),
        shell.add_vertex(v3),
    ];

    let face = shell
        .add_face_with_surface(&vertices, FaceSurface::Conical(cone))
        .expect("append conical face");
    (shell, face, cone)
}

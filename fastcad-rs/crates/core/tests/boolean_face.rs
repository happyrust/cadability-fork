use fastcad_core::{
    boolean::{build_loops_from_segments, FaceProjection},
    math::{Point2, Point3, Vector3},
    tolerance::Tolerance,
    FaceHandle, Shell, Solid,
};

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

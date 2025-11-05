use fastcad_core::{brep::Solid, math::Point3, solid_to_obj, tolerance::Tolerance};

#[test]
fn axis_aligned_box_obj_matches_fixture() {
    let solid = Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0))
        .expect("failed to construct box");
    let obj = solid_to_obj(&solid, Tolerance::default());
    let expected = include_str!("fixtures/axis_box.obj");
    assert_eq!(obj.trim(), expected.trim());
}

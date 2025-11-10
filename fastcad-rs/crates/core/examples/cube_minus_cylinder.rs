use fastcad_core::{
    boolean::boolean_difference,
    brep::{FaceSurface, Shell, Solid},
    geometry::cylindrical::CylindricalSurface,
    math::{Point3, Vector3},
    mesh::solid_to_obj,
    tolerance::Tolerance,
    PlaneSurface,
};
use std::{fs, path::PathBuf};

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

    shell.thicken(0.0, thickness).expect("thicken cylinder")
}

fn main() {
    let tol = Tolerance::default();
    let cube = Solid::axis_aligned_box(Point3::new(-0.6, -0.6, -0.6), Point3::new(0.6, 0.6, 0.6))
        .expect("build cube");
    let cylinder = build_cylindrical_patch_solid(0.25, 1.6, std::f64::consts::PI * 0.95, 0.25);
    let mut result = boolean_difference(&cube, &cylinder, tol).expect("difference");
    if result.is_empty() {
        panic!("difference yielded no solid");
    }
    let solid = result.pop().unwrap();
    let obj = solid_to_obj(&solid, tol);
    let output = PathBuf::from("./cube_minus_cylinder.obj");
    fs::write(&output, obj).expect("write obj");
    println!("wrote cube minus cylinder OBJ to {}", output.display());
}

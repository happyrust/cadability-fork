use approx::assert_abs_diff_eq;
use fastcad_core::{
    brep::{FaceSurface, Shell, Solid},
    geometry::{conical::ConicalSurface, cylindrical::CylindricalSurface, plane::PlaneSurface},
    math::{Point3, Vector3},
    tolerance::Tolerance,
    FaceHandle, ParametricSurface, Point2,
};
use serde::{Deserialize, Serialize};
use std::{env, fs, path::PathBuf};

#[derive(Debug, Serialize, Deserialize, Clone)]
#[serde(rename_all = "snake_case")]
struct BrepFixture {
    shell: BrepShell,
    thickened: BrepSolid,
}

#[derive(Debug, Serialize, Deserialize, Clone)]
#[serde(rename_all = "snake_case")]
struct BrepShell {
    name: String,
    vertices: Vec<[f64; 3]>,
    faces: Vec<BrepFace>,
}

#[derive(Debug, Serialize, Deserialize, Clone)]
#[serde(rename_all = "snake_case")]
struct BrepSolid {
    name: String,
    vertices: Vec<[f64; 3]>,
    faces: Vec<BrepFace>,
    expected: BrepExpected,
}

#[derive(Debug, Serialize, Deserialize, Clone)]
#[serde(rename_all = "snake_case")]
struct BrepFace {
    label: String,
    surface: BrepSurface,
    orientation: String,
    outer: Vec<usize>,
    holes: Vec<Vec<usize>>,
}

#[derive(Debug, Serialize, Deserialize, Clone)]
#[serde(rename_all = "snake_case")]
struct BrepSurface {
    #[serde(rename = "type")]
    surface_type: String,
    origin: [f64; 3],
    axis_u: Option<[f64; 3]>,
    axis_v: Option<[f64; 3]>,
    axis_direction: Option<[f64; 3]>,
    radius: Option<f64>,
}

#[derive(Debug, Serialize, Deserialize, Clone)]
#[serde(rename_all = "snake_case")]
struct BrepExpected {
    bounding_box_min: [f64; 3],
    bounding_box_max: [f64; 3],
    face_count: usize,
    vertex_count: usize,
}

#[test]
fn cylindrical_patch_thicken_matches_fixture() {
    let shell = build_cylindrical_patch_shell(1.5, 1.0, std::f64::consts::FRAC_PI_3);
    let tol = Tolerance::default();

    // ensure shell contains a cylindrical face
    let first_face_surface = shell
        .faces()
        .next()
        .expect("cylindrical patch should have a face")
        .1
        .surface();
    assert!(
        matches!(first_face_surface, FaceSurface::Cylindrical(_)),
        "expected cylindrical surface"
    );

    // Ensure original shell has expected open edges (top & bottom loops)
    let mut open_edges = 0;
    for he in shell.half_edges() {
        if he.twin().is_none() {
            open_edges += 1;
        }
    }
    assert!(
        open_edges > 0,
        "cylindrical patch must be open for thickening"
    );

    let thickened = shell
        .thicken(0.0, 0.2)
        .expect("generic thickening over cylindrical patch");
    assert_eq!(thickened.shells().len(), 1);
    let primary = thickened.primary_shell();
    // shell must remain manifold (each half edge should have twin)
    assert!(primary.half_edges().iter().all(|he| he.twin().is_some()));

    let fixture_shell = shell_to_fixture("cylindrical_patch", &shell, tol.clone());
    let fixture_solid = solid_to_fixture("thickened_patch", &thickened, tol);

    let solids = BrepFixture {
        shell: fixture_shell,
        thickened: fixture_solid,
    };

    let path = fixture_path("cylindrical_patch_thicken.json");
    if env::var("FASTCAD_UPDATE_BASELINES").is_ok() {
        let json = serde_json::to_string_pretty(&solids).expect("serialize cylindrical fixture");
        fs::write(&path, json).expect("write cylindrical fixture");
    } else {
        let json = fs::read_to_string(&path).unwrap_or_else(|_| {
            panic!(
                "missing fixture {:?}, run with FASTCAD_UPDATE_BASELINES=1",
                path
            )
        });
        let expected: BrepFixture = serde_json::from_str(&json).expect("parse cylindrical fixture");
        assert_shell_equals(&expected.shell, &solids.shell);
        assert_fixture_equals(&expected.thickened, &solids.thickened);
    }
}

#[test]
fn conical_patch_thicken_matches_fixture() {
    let shell = build_conical_patch_shell(
        1.25,
        0.9,
        std::f64::consts::FRAC_PI_4,
        std::f64::consts::FRAC_PI_6,
    );
    let tol = Tolerance::default();

    let first_face_surface = shell
        .faces()
        .next()
        .expect("conical patch should have a face")
        .1
        .surface();
    assert!(
        matches!(first_face_surface, FaceSurface::Conical(_)),
        "expected conical surface"
    );

    let thickened = shell
        .thicken(0.0, 0.15)
        .expect("generic thickening over conical patch");
    let primary = thickened.primary_shell();
    assert!(primary.half_edges().iter().all(|he| he.twin().is_some()));

    let fixture_shell = shell_to_fixture("conical_patch", &shell, tol.clone());
    let fixture_solid = solid_to_fixture("thickened_conical_patch", &thickened, tol);

    let solids = BrepFixture {
        shell: fixture_shell,
        thickened: fixture_solid,
    };

    let path = fixture_path("conical_patch_thicken.json");
    if env::var("FASTCAD_UPDATE_BASELINES").is_ok() {
        let json = serde_json::to_string_pretty(&solids).expect("serialize conical fixture");
        fs::write(&path, json).expect("write conical fixture");
    } else {
        let json = fs::read_to_string(&path).unwrap_or_else(|_| {
            panic!(
                "missing fixture {:?}, run with FASTCAD_UPDATE_BASELINES=1",
                path
            )
        });
        let expected: BrepFixture = serde_json::from_str(&json).expect("parse conical fixture");
        assert_shell_equals(&expected.shell, &solids.shell);
        assert_fixture_equals(&expected.thickened, &solids.thickened);
    }
}

fn build_cylindrical_patch_shell(radius: f64, height: f64, angle: f64) -> Shell {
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
}

fn build_conical_patch_shell(radius: f64, height: f64, angle: f64, semi_angle: f64) -> Shell {
    let mut shell = Shell::new();
    let apex = Point3::new(0.0, 0.0, -height * 0.5);
    let axis = Vector3::Z;
    let base_plane = PlaneSurface::new(apex + axis * 0.25, Vector3::X, Vector3::Y).unwrap();
    let surface = ConicalSurface::new(apex, axis, base_plane, semi_angle).expect("conical surface");

    let sin_a = semi_angle.sin();
    let cos_a = semi_angle.cos();
    let v1 = radius / sin_a;
    let mut v0 = v1 - height / cos_a;
    if v0 <= 1e-3 {
        v0 = 1e-3;
    }

    let top_start = surface.evaluate(Point2::new(0.0, v1));
    let top_end = surface.evaluate(Point2::new(angle, v1));
    let bottom_end = surface.evaluate(Point2::new(angle, v0));
    let bottom_start = surface.evaluate(Point2::new(0.0, v0));

    let vs = [
        shell.add_vertex(top_start),
        shell.add_vertex(top_end),
        shell.add_vertex(bottom_end),
        shell.add_vertex(bottom_start),
    ];

    shell
        .add_face_with_surface(&vs, FaceSurface::Conical(surface))
        .expect("create conical patch face");

    shell
}

fn shell_to_fixture(name: &str, shell: &Shell, _tol: Tolerance) -> BrepShell {
    let vertices: Vec<[f64; 3]> = shell
        .vertices()
        .iter()
        .map(|v| [v.position().x, v.position().y, v.position().z])
        .collect();

    let mut faces: Vec<BrepFace> = shell
        .faces()
        .map(|(handle, face)| {
            let mut outer = collect_face_loop(shell, handle);
            rotate_to_minimum(&mut outer);
            Some(BrepFace {
                label: surface_label(face.surface()),
                surface: surface_to_fixture(face.surface()),
                orientation: "forward".into(),
                outer,
                holes: Vec::new(),
            })
        })
        .flatten()
        .collect();

    faces.sort_by(|l, r| l.label.cmp(&r.label));

    BrepShell {
        name: name.to_string(),
        vertices,
        faces,
    }
}

fn solid_to_fixture(name: &str, solid: &Solid, _tol: Tolerance) -> BrepSolid {
    let shell = solid.primary_shell();
    let vertices: Vec<[f64; 3]> = shell
        .vertices()
        .iter()
        .map(|v| [v.position().x, v.position().y, v.position().z])
        .collect();

    let (bbox_min, bbox_max) = solid.bounding_box();
    let mut faces: Vec<BrepFace> = shell
        .faces()
        .map(|(handle, face)| {
            let mut outer = collect_face_loop(shell, handle);
            rotate_to_minimum(&mut outer);
            Some(BrepFace {
                label: surface_label(face.surface()),
                surface: surface_to_fixture(face.surface()),
                orientation: "forward".into(),
                outer,
                holes: Vec::new(),
            })
        })
        .flatten()
        .collect();

    faces.sort_by(|l, r| l.label.cmp(&r.label));

    BrepSolid {
        name: name.to_string(),
        vertices,
        faces,
        expected: BrepExpected {
            bounding_box_min: [bbox_min.x, bbox_min.y, bbox_min.z],
            bounding_box_max: [bbox_max.x, bbox_max.y, bbox_max.z],
            face_count: shell.face_count(),
            vertex_count: shell.vertex_count(),
        },
    }
}

fn surface_label(surface: &FaceSurface) -> String {
    match surface {
        FaceSurface::Plane(plane) => {
            let normal = plane.normal();
            if normal.z > 0.9 {
                "top".into()
            } else if normal.z < -0.9 {
                "bottom".into()
            } else if normal.x > 0.9 {
                "positive_x".into()
            } else if normal.x < -0.9 {
                "negative_x".into()
            } else if normal.y > 0.9 {
                "positive_y".into()
            } else if normal.y < -0.9 {
                "negative_y".into()
            } else {
                "planar".into()
            }
        }
        FaceSurface::Cylindrical(_) => "cylindrical".into(),
        FaceSurface::Conical(_) => "conical".into(),
        FaceSurface::Bspline(_) => "bspline".into(),
    }
}

fn surface_to_fixture(surface: &FaceSurface) -> BrepSurface {
    match surface {
        FaceSurface::Plane(plane) => BrepSurface {
            surface_type: "plane".into(),
            origin: [plane.origin().x, plane.origin().y, plane.origin().z],
            axis_u: Some([plane.u_axis().x, plane.u_axis().y, plane.u_axis().z]),
            axis_v: Some([plane.v_axis().x, plane.v_axis().y, plane.v_axis().z]),
            axis_direction: None,
            radius: None,
        },
        FaceSurface::Cylindrical(surface) => {
            let base = surface.base_plane();
            BrepSurface {
                surface_type: "cylindrical".into(),
                origin: [base.origin().x, base.origin().y, base.origin().z],
                axis_u: Some([base.u_axis().x, base.u_axis().y, base.u_axis().z]),
                axis_v: Some([base.v_axis().x, base.v_axis().y, base.v_axis().z]),
                axis_direction: Some([
                    surface.axis_direction().x,
                    surface.axis_direction().y,
                    surface.axis_direction().z,
                ]),
                radius: Some(surface.radius()),
            }
        }
        FaceSurface::Conical(surface) => {
            let base = surface.base_plane();
            BrepSurface {
                surface_type: "conical".into(),
                origin: [base.origin().x, base.origin().y, base.origin().z],
                axis_u: Some([base.u_axis().x, base.u_axis().y, base.u_axis().z]),
                axis_v: Some([base.v_axis().x, base.v_axis().y, base.v_axis().z]),
                axis_direction: Some([
                    surface.axis_direction().x,
                    surface.axis_direction().y,
                    surface.axis_direction().z,
                ]),
                radius: None,
            }
        }
        FaceSurface::Bspline(_) => BrepSurface {
            surface_type: "bspline".into(),
            origin: [0.0, 0.0, 0.0],
            axis_u: None,
            axis_v: None,
            axis_direction: None,
            radius: None,
        },
    }
}

fn assert_shell_equals(expected: &BrepShell, actual: &BrepShell) {
    assert_eq!(expected.name, actual.name);
    assert_eq!(expected.vertices.len(), actual.vertices.len());
    let mut exp_vertices = expected.vertices.clone();
    let mut act_vertices = actual.vertices.clone();
    exp_vertices.sort_by(|a, b| compare_vertex(a, b));
    act_vertices.sort_by(|a, b| compare_vertex(a, b));
    for (idx, (ev, av)) in exp_vertices.iter().zip(&act_vertices).enumerate() {
        for dim in 0..3 {
            assert!(
                (ev[dim] - av[dim]).abs() <= 1e-9,
                "vertex {} component {} mismatch ({} vs {})",
                idx,
                dim,
                ev[dim],
                av[dim]
            );
        }
    }
    assert_eq!(expected.faces.len(), actual.faces.len());
}

fn assert_fixture_equals(expected: &BrepSolid, actual: &BrepSolid) {
    assert_eq!(expected.name, actual.name);
    assert_eq!(expected.vertices.len(), actual.vertices.len());
    let mut exp_vertices = expected.vertices.clone();
    let mut act_vertices = actual.vertices.clone();
    exp_vertices.sort_by(|a, b| compare_vertex(a, b));
    act_vertices.sort_by(|a, b| compare_vertex(a, b));
    for (idx, (ev, av)) in exp_vertices.iter().zip(&act_vertices).enumerate() {
        for dim in 0..3 {
            assert!(
                (ev[dim] - av[dim]).abs() <= 1e-9,
                "vertex {} component {} mismatch ({} vs {})",
                idx,
                dim,
                ev[dim],
                av[dim]
            );
        }
    }
    assert_eq!(expected.faces.len(), actual.faces.len());
    assert_eq!(expected.expected.face_count, actual.expected.face_count);
    assert_eq!(expected.expected.vertex_count, actual.expected.vertex_count);
    for dim in 0..3 {
        assert_abs_diff_eq!(
            expected.expected.bounding_box_min[dim],
            actual.expected.bounding_box_min[dim],
            epsilon = 1e-9
        );
        assert_abs_diff_eq!(
            expected.expected.bounding_box_max[dim],
            actual.expected.bounding_box_max[dim],
            epsilon = 1e-9
        );
    }
}

fn rotate_to_minimum(loop_indices: &mut Vec<usize>) {
    if loop_indices.is_empty() {
        return;
    }
    let mut best = 0usize;
    for i in 1..loop_indices.len() {
        if loop_indices[i] < loop_indices[best] {
            best = i;
        }
    }
    loop_indices.rotate_left(best);
}

fn collect_face_loop(shell: &Shell, face: FaceHandle) -> Vec<usize> {
    let start = shell.face(face).half_edge();
    let mut result = Vec::new();
    let mut current = start;
    loop {
        let he = shell.half_edge(current);
        result.push(he.origin().0);
        current = he.next();
        if current == start {
            break;
        }
    }
    result
}

fn compare_vertex(lhs: &[f64; 3], rhs: &[f64; 3]) -> std::cmp::Ordering {
    lhs[0]
        .partial_cmp(&rhs[0])
        .unwrap_or(std::cmp::Ordering::Equal)
        .then_with(|| {
            lhs[1]
                .partial_cmp(&rhs[1])
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .then_with(|| {
            lhs[2]
                .partial_cmp(&rhs[2])
                .unwrap_or(std::cmp::Ordering::Equal)
        })
}

fn fixture_path(file: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../tests/fixtures")
        .join(file)
}

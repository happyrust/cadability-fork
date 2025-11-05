use fastcad_core::{
    brep::{FaceHandle, Shell, Solid},
    math::{Matrix3, Point3, Vector3},
    tolerance::Tolerance,
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeSet, HashMap};
use std::env;
use std::fs;
use std::path::PathBuf;

#[derive(Debug, Serialize, Deserialize, Clone)]
#[serde(rename_all = "snake_case")]
struct BrepFixture {
    solids: Vec<BrepSolid>,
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
    axis_u: [f64; 3],
    axis_v: [f64; 3],
}

#[derive(Debug, Serialize, Deserialize, Clone)]
#[serde(rename_all = "snake_case")]
struct BrepExpected {
    bounding_box_min: [f64; 3],
    bounding_box_max: [f64; 3],
}

#[test]
fn rotated_boxes_intersection_matches_fixture() {
    let tol = Tolerance::default();
    let base = Solid::axis_aligned_box(Point3::new(-0.5, -0.5, -0.5), Point3::new(0.5, 0.5, 0.5))
        .expect("base");

    let mut box_a = base.clone();
    box_a.transform(
        Matrix3::from_rotation_z(0.35) * Matrix3::from_rotation_y(-0.25),
        Vector3::new(-0.35, 0.1, 0.2),
    );

    let mut box_b = base.clone();
    box_b.transform(
        Matrix3::from_rotation_x(0.4) * Matrix3::from_rotation_z(-0.5),
        Vector3::new(0.4, 0.05, -0.2),
    );

    let intersection = fastcad_core::boolean::intersect_polyhedral(&box_a, &box_b, tol)
        .expect("intersection solid");
    let difference_ab = fastcad_core::boolean::subtract_polyhedral(&box_a, &box_b, tol);
    let difference_ba = fastcad_core::boolean::subtract_polyhedral(&box_b, &box_a, tol);
    let union_parts = fastcad_core::boolean::union_polyhedral(&box_a, &box_b, tol);

    let mut solids = vec![
        solid_to_fixture("box_a", &box_a),
        solid_to_fixture("box_b", &box_b),
        solid_to_fixture("intersection", &intersection),
    ];
    solids.extend(solids_from_collection("difference_a_b", &difference_ab));
    solids.extend(solids_from_collection("difference_b_a", &difference_ba));
    solids.extend(solids_from_collection("union_fragment", &union_parts));

    let path = fixtures_path();
    if env::var("FASTCAD_UPDATE_BASELINES").is_ok() {
        let fixture = BrepFixture {
            solids: solids.clone(),
        };
        let json = serde_json::to_string_pretty(&fixture).expect("serialize fixture");
        fs::write(&path, json).expect("write fixture");
    } else {
        let json = fs::read_to_string(&path).unwrap_or_else(|_| {
            panic!(
                "missing fixture {:?}, run with FASTCAD_UPDATE_BASELINES=1",
                path
            )
        });
        let expected: BrepFixture = serde_json::from_str(&json).expect("parse brep fixture");
        assert_fixture_equals(&expected.solids, &solids);
    }
}

#[test]
fn planar_face_intersection_axis_aligned() {
    let tol = Tolerance::default();
    let box_a =
        Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0)).unwrap();
    let box_b =
        Solid::axis_aligned_box(Point3::new(0.5, -0.5, 0.0), Point3::new(1.5, 0.5, 1.0)).unwrap();

    let shell_a = box_a.primary_shell();
    let shell_b = box_b.primary_shell();

    let face_a = find_face_with_normal(shell_a, Vector3::new(1.0, 0.0, 0.0));
    let face_b = find_face_with_normal(shell_b, Vector3::new(0.0, 1.0, 0.0));

    let segments =
        fastcad_core::boolean::intersect_planar_faces(shell_a, face_a, shell_b, face_b, tol)
            .expect("expected single segment");
    assert_eq!(segments.len(), 1);
    let (start, end) = segments[0];
    assert!((start.x - 1.0).abs() <= 1e-9);
    assert!((start.y - 0.5).abs() <= 1e-9);
    assert!((start.z - 0.0).abs() <= 1e-9);
    assert!((end.x - 1.0).abs() <= 1e-9);
    assert!((end.y - 0.5).abs() <= 1e-9);
    assert!((end.z - 1.0).abs() <= 1e-9);
}

fn find_face_with_normal(shell: &Shell, normal: Vector3) -> FaceHandle {
    let mut best = None;
    for (handle, face) in shell.faces() {
        let plane = face.plane();
        if (plane.normal().normalize() - normal.normalize()).length() <= 1e-6 {
            best = Some(handle);
            break;
        }
    }
    best.expect("face with normal not found")
}

fn solid_to_fixture(name: &str, solid: &Solid) -> BrepSolid {
    let shell = solid.primary_shell();
    let vertices: Vec<[f64; 3]> = shell
        .vertices()
        .iter()
        .map(|v| to_array(v.position()))
        .collect();
    let (bbox_min, bbox_max) = solid.bounding_box();
    let mut faces: Vec<BrepFace> = shell
        .faces()
        .map(|(handle, face)| {
            let plane = face.plane();
            let loops = shell.face_loops_indices(handle, 1e-9);
            let mut outlines = loops.outlines;
            assert!(!outlines.is_empty(), "face missing outline");
            for outline in &mut outlines {
                rotate_to_minimum(outline);
            }
            let mut outer = outlines.remove(0);
            rotate_to_minimum(&mut outer);
            let mut holes = loops.holes;
            for hole in &mut holes {
                rotate_to_minimum(hole);
            }
            holes.extend(outlines);
            BrepFace {
                label: label_from_normal(plane.normal()).to_string(),
                surface: BrepSurface {
                    surface_type: "plane".to_string(),
                    origin: to_array(plane.origin()),
                    axis_u: to_array(plane.u_axis()),
                    axis_v: to_array(plane.v_axis()),
                },
                orientation: "forward".to_string(),
                outer,
                holes,
            }
        })
        .collect();
    faces.sort_by(|lhs, rhs| lhs.label.cmp(&rhs.label));

    BrepSolid {
        name: name.to_string(),
        vertices,
        faces,
        expected: BrepExpected {
            bounding_box_min: to_array(bbox_min),
            bounding_box_max: to_array(bbox_max),
        },
    }
}

fn solids_from_collection(prefix: &str, solids: &[Solid]) -> Vec<BrepSolid> {
    solids
        .iter()
        .enumerate()
        .map(|(idx, solid)| solid_to_fixture(&format!("{}_{}", prefix, idx), solid))
        .collect()
}

fn fixtures_path() -> PathBuf {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    root.join("../../tests/fixtures/brep_rotated_boolean.json")
}

fn to_array(point: Point3) -> [f64; 3] {
    [point.x, point.y, point.z]
}

fn rotate_to_minimum(loop_indices: &mut Vec<usize>) {
    if loop_indices.is_empty() {
        return;
    }
    let mut best_idx = 0;
    for i in 1..loop_indices.len() {
        if loop_indices[i] < loop_indices[best_idx] {
            best_idx = i;
        }
    }
    loop_indices.rotate_left(best_idx);
}

fn label_from_normal(normal: Vector3) -> &'static str {
    let n = normal.normalize();
    let ax = n.x.abs();
    let ay = n.y.abs();
    let az = n.z.abs();
    if az >= ax && az >= ay {
        if n.z > 0.0 {
            "top"
        } else {
            "bottom"
        }
    } else if ax >= ay {
        if n.x > 0.0 {
            "right"
        } else {
            "left"
        }
    } else if n.y > 0.0 {
        "back"
    } else {
        "front"
    }
}

fn assert_fixture_equals(expected: &[BrepSolid], actual: &[BrepSolid]) {
    let mut expected_map = BTreeSet::new();
    for solid in expected {
        expected_map.insert(&solid.name);
    }
    let mut actual_map = BTreeSet::new();
    for solid in actual {
        actual_map.insert(&solid.name);
    }
    assert_eq!(expected_map, actual_map, "solid names differ");

    let mut expected_lookup = HashMap::new();
    for solid in expected {
        expected_lookup.insert(solid.name.as_str(), solid);
    }
    for solid in actual {
        let expected_solid = expected_lookup
            .get(solid.name.as_str())
            .expect("missing solid");
        assert_eq!(
            expected_solid.vertices.len(),
            solid.vertices.len(),
            "vertex count mismatch for {}",
            solid.name
        );
        for (idx, (e, a)) in expected_solid
            .vertices
            .iter()
            .zip(solid.vertices.iter())
            .enumerate()
        {
            assert!(
                (e[0] - a[0]).abs() <= 1e-9
                    && (e[1] - a[1]).abs() <= 1e-9
                    && (e[2] - a[2]).abs() <= 1e-9,
                "{} vertex {} mismatch",
                solid.name,
                idx
            );
        }
        assert_eq!(
            expected_solid.faces.len(),
            solid.faces.len(),
            "face count mismatch for {}",
            solid.name
        );
        let mut expected_faces = expected_solid.faces.clone();
        expected_faces.sort_by(|lhs, rhs| lhs.label.cmp(&rhs.label));
        let mut actual_faces = solid.faces.clone();
        actual_faces.sort_by(|lhs, rhs| lhs.label.cmp(&rhs.label));
        for (ef, af) in expected_faces.iter().zip(actual_faces.iter()) {
            assert_eq!(ef.label, af.label, "face label mismatch for {}", solid.name);
            assert_eq!(
                ef.orientation, af.orientation,
                "orientation mismatch for {}",
                solid.name
            );
            assert_eq!(
                ef.outer, af.outer,
                "outer loop mismatch for {} {}",
                solid.name, ef.label
            );
            assert_eq!(
                ef.holes, af.holes,
                "hole mismatch for {} {}",
                solid.name, ef.label
            );
            for (idx, (e, a)) in ef
                .surface
                .origin
                .iter()
                .zip(af.surface.origin.iter())
                .enumerate()
            {
                assert!(
                    (e - a).abs() <= 1e-9,
                    "{} {} origin mismatch {}",
                    solid.name,
                    ef.label,
                    idx
                );
            }
        }
    }
}

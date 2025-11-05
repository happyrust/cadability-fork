use fastcad_core::{
    boolean::subtract_polyhedral,
    brep::{Shell, Solid},
    math::{Point3, Vector3},
    tolerance::Tolerance,
};
use serde::{Deserialize, Serialize};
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
fn box_difference_with_through_hole_matches_fixture() {
    let tol = Tolerance::default();
    let outer = Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(2.0, 2.0, 1.0))
        .expect("outer box");
    let cutter = Solid::axis_aligned_box(Point3::new(0.5, 0.5, 0.0), Point3::new(1.5, 1.5, 1.0))
        .expect("cutter box");

    let mut difference = subtract_polyhedral(&outer, &cutter, tol.clone());
    assert_eq!(1, difference.len(), "expect single solid after subtraction");
    let result = difference.remove(0);

    assert_face_with_hole_exists(result.primary_shell(), tol.clone());

    let solids = vec![
        solid_to_fixture("outer_box", &outer),
        solid_to_fixture("cutter_box", &cutter),
        solid_to_fixture("difference_outer_cutter", &result),
    ];

    let path = fixtures_path();
    if env::var("FASTCAD_UPDATE_BASELINES").is_ok() {
        let fixture = BrepFixture {
            solids: solids.clone(),
        };
        let json = serde_json::to_string_pretty(&fixture).expect("serialize fixture");
        fs::write(path, json).expect("write fixture");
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

fn assert_face_with_hole_exists(shell: &Shell, tol: Tolerance) {
    let mut found = false;
    for (handle, _) in shell.faces() {
        let loops = shell.face_loops_indices(handle, tol.distance);
        if !loops.holes.is_empty() {
            assert_eq!(
                1,
                loops.outlines.len(),
                "hole face must have single outer loop"
            );
            found = true;
            break;
        }
    }
    assert!(found, "expected at least one face containing a hole loop");
}

fn solid_to_fixture(name: &str, solid: &Solid) -> BrepSolid {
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
            let plane = face.plane();
            let loops = shell.face_loops_indices(handle, 1e-9);
            let mut outlines = loops.outlines;
            if outlines.is_empty() {
                return None;
            }
            for outline in &mut outlines {
                rotate_to_minimum(outline);
            }
            let outer = outlines.remove(0);

            let mut holes = loops.holes;
            for hole in &mut holes {
                rotate_to_minimum(hole);
            }
            Some(BrepFace {
                label: label_from_normal(plane.normal()).to_string(),
                surface: BrepSurface {
                    surface_type: "plane".to_string(),
                    origin: [plane.origin().x, plane.origin().y, plane.origin().z],
                    axis_u: [plane.u_axis().x, plane.u_axis().y, plane.u_axis().z],
                    axis_v: [plane.v_axis().x, plane.v_axis().y, plane.v_axis().z],
                },
                orientation: "forward".to_string(),
                outer,
                holes,
            })
        })
        .flatten()
        .collect();

    faces.sort_by(|lhs, rhs| lhs.label.cmp(&rhs.label));

    BrepSolid {
        name: name.to_string(),
        vertices,
        faces,
        expected: BrepExpected {
            bounding_box_min: [bbox_min.x, bbox_min.y, bbox_min.z],
            bounding_box_max: [bbox_max.x, bbox_max.y, bbox_max.z],
        },
    }
}

fn fixtures_path() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures/brep_hole_boolean.json")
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
    assert_eq!(expected.len(), actual.len(), "fixture solid count mismatch");
    for (e, a) in expected.iter().zip(actual.iter()) {
        assert_eq!(e.name, a.name, "solid name mismatch");
        assert_eq!(
            e.vertices.len(),
            a.vertices.len(),
            "vertex count mismatch for {}",
            e.name
        );
        for (idx, (ev, av)) in e.vertices.iter().zip(a.vertices.iter()).enumerate() {
            for dim in 0..3 {
                assert!(
                    (ev[dim] - av[dim]).abs() <= 1e-9,
                    "{} vertex {} component {} mismatch ({} vs {})",
                    e.name,
                    idx,
                    dim,
                    ev[dim],
                    av[dim]
                );
            }
        }
        assert_eq!(
            e.faces.len(),
            a.faces.len(),
            "face count mismatch for {}",
            e.name
        );
        for (ef, af) in e.faces.iter().zip(a.faces.iter()) {
            assert_eq!(ef.label, af.label, "face label mismatch for {}", e.name);
            assert_eq!(
                ef.holes.len(),
                af.holes.len(),
                "hole count mismatch for {} {}",
                e.name,
                ef.label
            );
        }
    }
}

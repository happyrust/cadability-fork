use fastcad_core::{
    brep::Solid,
    math::{Matrix3, Point3, Vector3},
};
use pretty_assertions::assert_eq;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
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
fn transformed_boxes_match_fixture() {
    let base =
        Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 2.0)).unwrap();

    let mut rotated = base.clone();
    let rotation = Matrix3::from_rotation_y(std::f64::consts::FRAC_PI_4);
    rotated.transform(rotation, Vector3::new(0.5, 0.0, 0.0));

    let mut tilted = base.clone();
    let rotation = Matrix3::from_rotation_z(0.7) * Matrix3::from_rotation_x(0.4);
    tilted.transform(rotation, Vector3::new(-0.25, 1.0, 0.5));

    let solids = vec![
        solid_to_fixture("base_box", &base),
        solid_to_fixture("rotated_box", &rotated),
        solid_to_fixture("tilted_box", &tilted),
    ];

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

fn label_from_normal(normal: fastcad_core::math::Vector3) -> &'static str {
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

fn to_array(point: Point3) -> [f64; 3] {
    [point.x, point.y, point.z]
}

fn fixtures_path() -> PathBuf {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    root.join("../../tests/fixtures/brep_transforms.json")
}

fn assert_fixture_equals(expected: &[BrepSolid], actual: &[BrepSolid]) {
    let mut expected_map = BTreeMap::new();
    for solid in expected {
        expected_map.insert(solid.name.clone(), solid);
    }
    let mut actual_map = BTreeMap::new();
    for solid in actual {
        actual_map.insert(solid.name.clone(), solid);
    }
    assert_eq!(
        expected_map.keys().collect::<Vec<_>>(),
        actual_map.keys().collect::<Vec<_>>(),
        "solid names differ"
    );

    for (name, expected_solid) in expected_map {
        let actual_solid = actual_map.get(&name).unwrap();
        assert_eq!(
            expected_solid.vertices.len(),
            actual_solid.vertices.len(),
            "vertex count mismatch for {}",
            name
        );
        for (idx, (e, a)) in expected_solid
            .vertices
            .iter()
            .zip(actual_solid.vertices.iter())
            .enumerate()
        {
            assert!(
                (e[0] - a[0]).abs() <= 1e-9
                    && (e[1] - a[1]).abs() <= 1e-9
                    && (e[2] - a[2]).abs() <= 1e-9,
                "{} vertex {} mismatch",
                name,
                idx
            );
        }

        assert_eq!(
            expected_solid.faces.len(),
            actual_solid.faces.len(),
            "face count mismatch for {}",
            name
        );
        let mut expected_faces = expected_solid.faces.clone();
        expected_faces.sort_by(|lhs, rhs| lhs.label.cmp(&rhs.label));
        let mut actual_faces = actual_solid.faces.clone();
        actual_faces.sort_by(|lhs, rhs| lhs.label.cmp(&rhs.label));
        for (ef, af) in expected_faces.iter().zip(actual_faces.iter()) {
            assert_eq!(ef.label, af.label, "face label mismatch for {}", name);
            assert_eq!(
                ef.orientation, af.orientation,
                "orientation mismatch for {}",
                name
            );
            assert_eq!(
                ef.outer, af.outer,
                "loop mismatch for {} {}",
                name, ef.label
            );
            assert_eq!(
                ef.holes, af.holes,
                "holes mismatch for {} {}",
                name, ef.label
            );
            for (expected_axis, actual_axis, label) in [
                (&ef.surface.origin, &af.surface.origin, "origin"),
                (&ef.surface.axis_u, &af.surface.axis_u, "axis_u"),
                (&ef.surface.axis_v, &af.surface.axis_v, "axis_v"),
            ] {
                for (e, a) in expected_axis.iter().zip(actual_axis.iter()) {
                    assert!(
                        (e - a).abs() <= 1e-9,
                        "{} {} {} mismatch",
                        name,
                        ef.label,
                        label
                    );
                }
            }
        }

        for (idx, (emin, amin)) in expected_solid
            .expected
            .bounding_box_min
            .iter()
            .zip(actual_solid.expected.bounding_box_min.iter())
            .enumerate()
        {
            assert!(
                (emin - amin).abs() <= 1e-9,
                "{} bbox min {} mismatch",
                name,
                idx
            );
        }
        for (idx, (emax, amax)) in expected_solid
            .expected
            .bounding_box_max
            .iter()
            .zip(actual_solid.expected.bounding_box_max.iter())
            .enumerate()
        {
            assert!(
                (emax - amax).abs() <= 1e-9,
                "{} bbox max {} mismatch",
                name,
                idx
            );
        }
    }
}

use fastcad_core::{
    boolean::{
        intersect_axis_aligned, intersect_solids, subtract_axis_aligned, union_axis_aligned,
        union_axis_aligned_solids,
    },
    brep::{FaceHandle, Solid},
    math::Point3,
    tolerance::Tolerance,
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
fn boolean_intersection_matches_fixture() {
    let tol = Tolerance::default();
    let unit_box = Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0))
        .expect("unit box");
    let offset_box =
        Solid::axis_aligned_box(Point3::new(0.25, 0.25, 0.25), Point3::new(1.25, 1.25, 0.75))
            .expect("offset box");

    let intersection =
        intersect_axis_aligned(&unit_box, &offset_box, tol).expect("boxes should intersect");
    let solid_intersection = intersect_solids(&unit_box, &offset_box, tol);
    assert_eq!(1, solid_intersection.len());
    assert_eq!(
        intersection.bounding_box(),
        solid_intersection[0].bounding_box()
    );

    let union_parts = union_axis_aligned_solids(&unit_box, &offset_box, tol);
    let union_volume: f64 = union_parts.iter().map(box_volume).sum();
    let expected_union_volume =
        box_volume(&unit_box) + box_volume(&offset_box) - box_volume(&intersection);
    assert!((union_volume - expected_union_volume).abs() <= 1e-9);

    let union_combined = union_axis_aligned(&unit_box, &offset_box, tol).expect("union");
    assert_eq!(1, union_combined.shells().len());

    let mut difference = subtract_axis_aligned(&unit_box, &offset_box, tol);
    difference.sort_by(|lhs, rhs| {
        let (lmin, lmax) = lhs.bounding_box();
        let (rmin, rmax) = rhs.bounding_box();
        lmin.x
            .partial_cmp(&rmin.x)
            .unwrap()
            .then(lmin.y.partial_cmp(&rmin.y).unwrap())
            .then(lmin.z.partial_cmp(&rmin.z).unwrap())
            .then(lmax.x.partial_cmp(&rmax.x).unwrap())
            .then(lmax.y.partial_cmp(&rmax.y).unwrap())
            .then(lmax.z.partial_cmp(&rmax.z).unwrap())
    });

    let mut computed = vec![
        solid_to_fixture("unit_box", &unit_box),
        solid_to_fixture("box_intersection", &intersection),
    ];
    for (index, part) in union_parts.iter().enumerate() {
        computed.push(solid_to_fixture(
            &format!("box_union_fragment_{}", index),
            part,
        ));
    }
    computed.push(solid_to_fixture("box_union_combined", &union_combined));
    for (index, part) in difference.iter().enumerate() {
        let name = format!("box_difference_{}", index);
        computed.push(solid_to_fixture(&name, part));
    }

    let path = fixtures_path();
    if env::var("FASTCAD_UPDATE_BASELINES").is_ok() {
        let fixture = BrepFixture {
            solids: computed.clone(),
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
        assert_fixture_equals(&expected.solids, &computed);
    }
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
            assert_f64_slice_close(e, a, 1e-9, &format!("{} vertex {}", name, idx));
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
            assert_f64_slice_close(
                &ef.surface.origin,
                &af.surface.origin,
                1e-9,
                &format!("{} {} origin", name, ef.label),
            );
            assert_f64_slice_close(
                &ef.surface.axis_u,
                &af.surface.axis_u,
                1e-9,
                &format!("{} {} axis_u", name, ef.label),
            );
            assert_f64_slice_close(
                &ef.surface.axis_v,
                &af.surface.axis_v,
                1e-9,
                &format!("{} {} axis_v", name, ef.label),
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
        }

        assert_f64_slice_close(
            &expected_solid.expected.bounding_box_min,
            &actual_solid.expected.bounding_box_min,
            1e-9,
            &format!("{} bbox min", name),
        );
        assert_f64_slice_close(
            &expected_solid.expected.bounding_box_max,
            &actual_solid.expected.bounding_box_max,
            1e-9,
            &format!("{} bbox max", name),
        );
    }
}

fn assert_f64_slice_close(expected: &[f64; 3], actual: &[f64; 3], eps: f64, label: &str) {
    for i in 0..3 {
        let diff = (expected[i] - actual[i]).abs();
        assert!(
            diff <= eps,
            "{} component {} diff {} > {}",
            label,
            i,
            diff,
            eps
        );
    }
}

#[test]
fn box_face_loops() {
    let tol = Tolerance::default();
    let solid = Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0))
        .expect("unit box");
    let shell = solid.primary_shell();
    let loops = shell.face_loops_indices(FaceHandle(0), tol.distance);
    assert_eq!(1, loops.outlines.len());
    assert!(loops.holes.is_empty());
    assert_eq!(4, loops.outlines[0].len());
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
            let orientation = "forward".to_string();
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
                orientation,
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
    root.join("../../tests/fixtures/brep_solids.json")
}

fn box_volume(solid: &Solid) -> f64 {
    let (min, max) = solid.bounding_box();
    (max.x - min.x) * (max.y - min.y) * (max.z - min.z)
}

use fastcad_core::{
    boolean::subtract_polyhedral,
    brep::{Shell, Solid},
    math::{Point3, Vector3},
    tolerance::Tolerance,
};
use serde::{Deserialize, Serialize};
use std::{env, fs, path::PathBuf};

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
    face_count: usize,
    vertex_count: usize,
}

#[test]
fn thickened_plate_with_cutouts_matches_fixture() {
    let tol = Tolerance::default();
    let mut plate_shell = Shell::new();
    let v0 = plate_shell.add_vertex(Point3::new(-0.5, -0.5, 0.0));
    let v1 = plate_shell.add_vertex(Point3::new(0.5, -0.5, 0.0));
    let v2 = plate_shell.add_vertex(Point3::new(0.5, 0.5, 0.0));
    let v3 = plate_shell.add_vertex(Point3::new(-0.5, 0.5, 0.0));
    let plane =
        fastcad_core::geometry::plane::PlaneSurface::new(Point3::new(0.0, 0.0, 0.0), Vector3::X, Vector3::Y)
            .expect("plane");
    plate_shell
        .add_face_from_loop(&[v0, v1, v2, v3], plane)
        .expect("add plate face");

    let plate_solid = plate_shell
        .thicken_planar(-0.05, 0.05)
        .expect("thickened plate");

    let box1 =
        Solid::axis_aligned_box(Point3::new(-0.25, -0.05, -0.1), Point3::new(-0.05, 0.05, 0.1))
            .expect("box1");
    let box2 =
        Solid::axis_aligned_box(Point3::new(0.05, -0.05, -0.1), Point3::new(0.25, 0.05, 0.1))
            .expect("box2");

    let mut solids_after_first = subtract_polyhedral(&plate_solid, &box1, tol.clone());
    assert_eq!(
        solids_after_first.len(),
        1,
        "expect single solid after slot subtraction"
    );
    let intermediate = solids_after_first.remove(0);

    let mut solids_after_second = subtract_polyhedral(&plate_solid, &box2, tol.clone());
    assert_eq!(
        solids_after_second.len(),
        1,
        "expect single solid after mirrored slot subtraction"
    );
    let mirrored = solids_after_second.remove(0);

    let solids = vec![
        solid_to_fixture("thickened_plate", &plate_solid),
        solid_to_fixture("thickened_plate_slot_negative_x", &intermediate),
        solid_to_fixture("thickened_plate_slot_positive_x", &mirrored),
    ];

    let path = fixtures_path();
    if env::var("FASTCAD_UPDATE_BASELINES").is_ok() {
        let fixture = BrepFixture {
            solids: solids.clone(),
        };
        let json =
            serde_json::to_string_pretty(&fixture).expect("serialize fixture");
        fs::write(&path, json).expect("write fixture");
    } else {
        let json = fs::read_to_string(&path).unwrap_or_else(|_| {
            panic!(
                "missing fixture {:?}, run with FASTCAD_UPDATE_BASELINES=1",
                path
            )
        });
        let expected: BrepFixture =
            serde_json::from_str(&json).expect("parse fixture");
        assert_fixture_equals(&expected.solids, &solids);
    }
}

fn solid_to_fixture(name: &str, solid: &Solid) -> BrepSolid {
    let shell = solid.primary_shell();
    let mut indexed_vertices: Vec<(usize, [f64; 3])> = shell
        .vertices()
        .iter()
        .enumerate()
        .map(|(idx, v)| {
            (
                idx,
                [v.position().x, v.position().y, v.position().z],
            )
        })
        .collect();

    indexed_vertices.sort_by(|a, b| {
        a.1[0]
            .partial_cmp(&b.1[0])
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(
                a.1[1]
                    .partial_cmp(&b.1[1])
                    .unwrap_or(std::cmp::Ordering::Equal),
            )
            .then(
                a.1[2]
                    .partial_cmp(&b.1[2])
                    .unwrap_or(std::cmp::Ordering::Equal),
            )
    });

    let mut remap = vec![0usize; indexed_vertices.len()];
    let vertices: Vec<[f64; 3]> = indexed_vertices
        .iter()
        .enumerate()
        .map(|(new_idx, (old_idx, coords))| {
            remap[*old_idx] = new_idx;
            *coords
        })
        .collect();

    let (bbox_min, bbox_max) = solid.bounding_box();
    let mut faces: Vec<BrepFace> = shell
        .faces()
        .map(|(handle, face)| {
            let plane = face.surface().plane()?;
            let loops = shell.face_loops_indices(handle, 1e-9);
            if loops.outlines.is_empty() {
                return None;
            }
            let mut outlines = loops.outlines;
            for outline in &mut outlines {
                for idx in outline.iter_mut() {
                    *idx = remap[*idx];
                }
                rotate_to_minimum(outline);
            }
            let outer = outlines.remove(0);

            let mut holes = loops.holes;
            for hole in &mut holes {
                for idx in hole.iter_mut() {
                    *idx = remap[*idx];
                }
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
            face_count: shell.face_count(),
            vertex_count: shell.vertex_count(),
        },
    }
}

fn fixtures_path() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures/thickened_plate.json")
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
        assert_eq!(
            e.expected.face_count,
            a.expected.face_count,
            "face count expectation mismatch for {}",
            e.name
        );
        assert_eq!(
            e.expected.vertex_count,
            a.expected.vertex_count,
            "vertex count expectation mismatch for {}",
            e.name
        );
        for dim in 0..3 {
            assert!(
                (e.expected.bounding_box_min[dim] - a.expected.bounding_box_min[dim]).abs()
                    <= 1e-9,
                "{} bounding box min component {} mismatch ({} vs {})",
                e.name,
                dim,
                e.expected.bounding_box_min[dim],
                a.expected.bounding_box_min[dim]
            );
            assert!(
                (e.expected.bounding_box_max[dim] - a.expected.bounding_box_max[dim]).abs()
                    <= 1e-9,
                "{} bounding box max component {} mismatch ({} vs {})",
                e.name,
                dim,
                e.expected.bounding_box_max[dim],
                a.expected.bounding_box_max[dim]
            );
        }
    }
}

use bevy::prelude::*;
use bevy_asset::RenderAssetUsages;
use bevy_mesh::{Indices, Mesh, PrimitiveTopology};
use fastcad_core::brep::{Shell, Solid};
use fastcad_core::{
    geometry::plane::PlaneSurface,
    math::{Matrix3, Point3, Vector3},
    mesh::solid_to_trimesh,
    tolerance::Tolerance,
};
use serde::Deserialize;

fn main() {
    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "FastCAD Bevy Viewer".into(),
                ..default()
            }),
            ..default()
        }))
        .add_systems(Startup, setup)
        .run();
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    commands.spawn((
        Camera3d::default(),
        Transform::from_xyz(6.0, 6.0, 6.0).looking_at(Vec3::new(0.0, 0.5, 0.0), Vec3::Y),
    ));

    commands.spawn((
        PointLight {
            intensity: 3000.0,
            shadows_enabled: true,
            ..default()
        },
        Transform::from_xyz(4.0, 8.0, 4.0),
    ));

    for (solid, color) in demo_solids() {
        let mesh = solid_to_mesh(&solid);
        let mesh_handle = meshes.add(mesh);
        let material_handle = materials.add(StandardMaterial {
            base_color: color,
            metallic: 0.1,
            perceptual_roughness: 0.5,
            reflectance: 0.1,
            ..default()
        });
        commands.spawn((
            Mesh3d(mesh_handle),
            MeshMaterial3d(material_handle),
            Transform::default(),
        ));
    }
}

fn solid_to_mesh(solid: &Solid) -> Mesh {
    let tol = Tolerance::default();
    let tri_mesh = solid_to_trimesh(solid, tol);

    let positions: Vec<[f32; 3]> = tri_mesh
        .positions
        .iter()
        .map(|p| [p.x as f32, p.y as f32, p.z as f32])
        .collect();

    let normals: Vec<[f32; 3]> = tri_mesh
        .normals
        .iter()
        .map(|n| [n.x as f32, n.y as f32, n.z as f32])
        .collect();

    let indices: Vec<u32> = tri_mesh
        .indices
        .iter()
        .flat_map(|tri| tri.iter().map(|idx| *idx as u32))
        .collect();

    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    mesh.insert_attribute(
        Mesh::ATTRIBUTE_UV_0,
        vec![[0.0f32, 0.0f32]; mesh.count_vertices()],
    );
    mesh.insert_indices(Indices::U32(indices));
    mesh
}

fn demo_solids() -> Vec<(Solid, Color)> {
    let base = Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 2.0))
        .expect("build base box");
    let mut rotated = base.clone();
    rotated.transform(
        Matrix3::from_rotation_y(std::f64::consts::FRAC_PI_4),
        Vector3::new(1.5, 0.0, 0.0),
    );
    let mut tilted = base.clone();
    tilted.transform(
        Matrix3::from_rotation_z(0.7) * Matrix3::from_rotation_x(0.4),
        Vector3::new(-1.5, 0.8, 0.2),
    );

    let mut solids = vec![
        (base, Color::srgb(0.2, 0.7, 1.0)),
        (rotated, Color::srgb(0.8, 0.4, 0.2)),
        (tilted, Color::srgb(0.5, 0.9, 0.4)),
    ];

    solids.extend(load_fixture_solids());
    solids
}

fn load_fixture_solids() -> Vec<(Solid, Color)> {
    let data = include_str!("../../tests/fixtures/brep_rotated_boolean.json");
    let fixture: BrepFixture =
        serde_json::from_str(data).expect("parse brep_rotated_boolean fixture");

    fixture
        .solids
        .into_iter()
        .filter_map(|definition| match solid_from_fixture(&definition) {
            Some(solid) => {
                let color = color_from_name(&definition.name);
                Some((solid, color))
            }
            None => None,
        })
        .collect()
}

fn color_from_name(name: &str) -> Color {
    if name.contains("intersection") {
        Color::srgb(0.2, 0.85, 0.4)
    } else if name.contains("difference_a_b") {
        Color::srgb(0.9, 0.35, 0.3)
    } else if name.contains("difference_b_a") {
        Color::srgb(0.95, 0.75, 0.2)
    } else if name.contains("union") {
        Color::srgb(0.5, 0.6, 0.95)
    } else if name.contains("box_a") {
        Color::srgb(0.35, 0.65, 0.9)
    } else if name.contains("box_b") {
        Color::srgb(0.95, 0.45, 0.2)
    } else {
        Color::srgb(0.7, 0.7, 0.7)
    }
}

fn solid_from_fixture(definition: &BrepSolid) -> Option<Solid> {
    let mut shell = Shell::new();
    let vertex_handles: Vec<_> = definition
        .vertices
        .iter()
        .map(|coords| {
            shell.add_vertex(Point3::new(
                coords[0],
                coords[1],
                coords[2],
            ))
        })
        .collect();

    for face in &definition.faces {
        if face.surface.surface_type != "plane" {
            continue;
        }

        let plane = PlaneSurface::new(
            Point3::new(
                face.surface.origin[0],
                face.surface.origin[1],
                face.surface.origin[2],
            ),
            Vector3::new(
                face.surface.axis_u[0],
                face.surface.axis_u[1],
                face.surface.axis_u[2],
            ),
            Vector3::new(
                face.surface.axis_v[0],
                face.surface.axis_v[1],
                face.surface.axis_v[2],
            ),
        )?;

        let outer: Vec<_> = face
            .outer
            .iter()
            .map(|index| vertex_handles.get(*index).copied())
            .collect::<Option<Vec<_>>>()?;

        if face.holes.is_empty() {
            shell.add_face_from_loop(&outer, plane).ok()?;
        } else {
            let mut holes = Vec::new();
            for loop_indices in &face.holes {
                let converted: Option<Vec<_>> = loop_indices
                    .iter()
                    .map(|index| vertex_handles.get(*index).copied())
                    .collect();
                holes.push(converted?);
            }
            shell.add_face_with_loops(&outer, &holes, plane).ok()?;
        }
    }

    Solid::from_shell(shell).ok()
}

#[derive(Debug, Deserialize)]
struct BrepFixture {
    solids: Vec<BrepSolid>,
}

#[derive(Debug, Deserialize)]
struct BrepSolid {
    name: String,
    vertices: Vec<[f64; 3]>,
    faces: Vec<BrepFace>,
}

#[derive(Debug, Deserialize)]
struct BrepFace {
    surface: BrepSurface,
    outer: Vec<usize>,
    holes: Vec<Vec<usize>>,
}

#[derive(Debug, Deserialize)]
struct BrepSurface {
    #[serde(rename = "type")]
    surface_type: String,
    origin: [f64; 3],
    axis_u: [f64; 3],
    axis_v: [f64; 3],
}

use bevy::prelude::*;
use bevy_asset::RenderAssetUsages;
use bevy_mesh::{Indices, Mesh, PrimitiveTopology};
use fastcad_core::{
    brep::Solid,
    math::{Matrix3, Point3, Vector3},
    mesh::solid_to_trimesh,
    tolerance::Tolerance,
};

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
    // Camera
    commands.spawn((
        Camera3d::default(),
        Transform::from_xyz(6.0, 6.0, 6.0).looking_at(Vec3::new(0.0, 0.5, 0.0), Vec3::Y),
    ));

    // Light
    commands.spawn((
        PointLight {
            intensity: 3000.0,
            shadows_enabled: true,
            ..default()
        },
        Transform::from_xyz(4.0, 8.0, 4.0),
    ));

    // Build solids
    let base =
        Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 2.0)).unwrap();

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

    let solids = vec![
        (base, Color::srgb(0.2, 0.7, 1.0)),
        (rotated, Color::srgb(0.8, 0.4, 0.2)),
        (tilted, Color::srgb(0.5, 0.9, 0.4)),
    ];

    for (solid, color) in solids {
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

use bevy::prelude::*;
use bevy_asset::RenderAssetUsages;
use bevy_mesh::{Indices, Mesh, PrimitiveTopology};
use fastcad_core::brep::{Shell, Solid};
use fastcad_core::{
    geometry::plane::PlaneSurface,
    math::{Matrix3, Point3, Vector3},
    mesh::{face_to_trimesh, mesh_from_trimesh, normals_from_trimesh, TriMesh},
    tolerance::Tolerance,
};
use serde::Deserialize;
use std::collections::BTreeMap;

#[derive(Component)]
struct FixtureTag {
    name: String,
}

#[derive(Component)]
struct FixtureToggleButton {
    name: String,
}

#[derive(Component)]
struct NormalHelper;

#[derive(Component)]
struct NormalsToggleButton;

#[derive(Component)]
struct UVToggleButton;

#[derive(Component)]
struct FixtureUVLines {
    name: String,
}

#[derive(Component)]
struct MainCamera;

#[derive(Resource, Default)]
struct ViewerState {
    visibility: BTreeMap<String, bool>,
    show_normals: bool,
    show_uv_lines: bool,
    camera_target: Option<Vec3>,
    fixture_centers: BTreeMap<String, Vec3>,
}

fn main() {
    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "FastCAD Bevy Viewer".into(),
                ..default()
            }),
            ..default()
        }))
        .insert_resource(ViewerState::default())
        .add_systems(Startup, setup)
        .add_systems(Update, update_fixture_visibility)
        .add_systems(Update, fixture_button_system)
        .add_systems(Update, normals_toggle_system)
        .add_systems(Update, update_normal_visibility)
        .add_systems(Update, uv_toggle_system)
        .add_systems(Update, update_uv_visibility)
        .add_systems(Update, camera_focus_system)
        .run();
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut viewer_state: ResMut<ViewerState>,
) {
    commands.spawn((
        Camera3d::default(),
        Transform::from_xyz(6.0, 6.0, 6.0).looking_at(Vec3::new(0.0, 0.5, 0.0), Vec3::Y),
        MainCamera,
    ));

    commands.spawn((
        PointLight {
            intensity: 3000.0,
            shadows_enabled: true,
            ..default()
        },
        Transform::from_xyz(4.0, 8.0, 4.0),
    ));

    let tol = Tolerance::default();
    let mut fixture_names = Vec::new();
    for (solid, _color, fixture_name) in demo_solids() {
        if let Some(name) = fixture_name.clone() {
            let bbox = solid.bounding_box();
            let center = Vec3::new(
                ((bbox.0.x + bbox.1.x) * 0.5) as f32,
                ((bbox.0.y + bbox.1.y) * 0.5) as f32,
                ((bbox.0.z + bbox.1.z) * 0.5) as f32,
            );
            viewer_state
                .fixture_centers
                .entry(name.clone())
                .or_insert(center);
        }
        for shell in solid.shells() {
            for (face_handle, face) in shell.faces() {
                if let Some(tri_mesh) = face_to_trimesh(shell, face_handle, tol) {
                    let mesh = mesh_from_trimesh(&tri_mesh);
                    let normals_mesh = normals_from_trimesh(&tri_mesh);
                    let mesh_handle = meshes.add(mesh);
                    let normals_handle = meshes.add(normals_mesh);
                    let material_handle = materials.add(StandardMaterial {
                        base_color: color_for_surface(face.surface()),
                        metallic: 0.1,
                        perceptual_roughness: 0.6,
                        reflectance: 0.2,
                        ..default()
                    });
                    let mut mesh_entity = commands.spawn((
                        Mesh3d(mesh_handle),
                        MeshMaterial3d(material_handle),
                        Transform::default(),
                        Visibility::VISIBLE,
                    ));
                    let mut normals_entity = commands.spawn((
                        Mesh3d(normals_handle),
                        MeshMaterial3d(StandardMaterial {
                            base_color: Color::YELLOW,
                            emissive: Color::YELLOW,
                            unlit: true,
                            ..default()
                        }),
                        Transform::default(),
                        Visibility::VISIBLE,
                        NormalHelper,
                    ));
                    if let Some(name) = fixture_name.clone() {
                        mesh_entity.insert(FixtureTag(name.clone()));
                        normals_entity.insert(FixtureTag(name.clone()));
                        viewer_state.visibility.entry(name.clone()).or_insert(true);
                        if !fixture_names.contains(&name) {
                            fixture_names.push(name);
                        }
                    }
                    if let Some(uv_mesh) = uv_lines_for_face(shell, face_handle, tol) {
                        let uv_handle = meshes.add(uv_mesh);
                        let mut uv_entity = commands.spawn((
                            Mesh3d(uv_handle),
                            MeshMaterial3d(StandardMaterial {
                                base_color: Color::LIME,
                                emissive: Color::LIME,
                                unlit: true,
                                ..default()
                            }),
                            Transform::default(),
                            Visibility::VISIBLE,
                            FixtureUVLines {
                                name: fixture_name.clone().unwrap_or_default(),
                            },
                        ));
                        if let Some(name) = fixture_name.clone() {
                            uv_entity.insert(FixtureTag(name));
                        }
                    }
                }
            }
        }
    }
    if !fixture_names.is_empty() {
        commands
            .spawn(NodeBundle {
                style: Style {
                    position_type: PositionType::Absolute,
                    position: UiRect {
                        top: Val::Px(10.0),
                        right: Val::Px(10.0),
                        ..default()
                    },
                    flex_direction: FlexDirection::Column,
                    gap: Val::Px(5.0),
                    ..default()
                },
                background_color: Color::NONE.into(),
                ..default()
            })
            .with_children(|parent| {
                for name in fixture_names {
                    parent
                        .spawn((
                            ButtonBundle {
                                style: Style {
                                    size: Size::new(Val::Px(220.0), Val::Px(32.0)),
                                    justify_content: JustifyContent::Center,
                                    align_items: AlignItems::Center,
                                    ..default()
                                },
                                background_color: Color::GRAY.into(),
                                ..default()
                            },
                            FixtureToggleButton { name: name.clone() },
                        ))
                        .with_children(|btn| {
                            btn.spawn(TextBundle::from_section(
                                name.clone(),
                                TextStyle {
                                    font_size: 16.0,
                                    color: Color::WHITE,
                                    ..default()
                                },
                            ));
                        });
                }
                parent
                    .spawn((
                        ButtonBundle {
                            style: Style {
                                size: Size::new(Val::Px(220.0), Val::Px(32.0)),
                                justify_content: JustifyContent::Center,
                                align_items: AlignItems::Center,
                                ..default()
                            },
                            background_color: Color::GRAY.into(),
                            ..default()
                        },
                        NormalsToggleButton,
                    ))
                    .with_children(|btn| {
                        btn.spawn(TextBundle::from_section(
                            "Normals",
                            TextStyle {
                                font_size: 16.0,
                                color: Color::WHITE,
                                ..default()
                            },
                        ));
                    });
                parent
                    .spawn((
                        ButtonBundle {
                            style: Style {
                                size: Size::new(Val::Px(220.0), Val::Px(32.0)),
                                justify_content: JustifyContent::Center,
                                align_items: AlignItems::Center,
                                ..default()
                            },
                            background_color: Color::GRAY.into(),
                            ..default()
                        },
                        UVToggleButton,
                    ))
                    .with_children(|btn| {
                        btn.spawn(TextBundle::from_section(
                            "UV Lines",
                            TextStyle {
                                font_size: 16.0,
                                color: Color::WHITE,
                                ..default()
                            },
                        ));
                    });
            });
    }
}
fn mesh_from_trimesh(tri_mesh: &TriMesh) -> Mesh {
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

fn normals_from_trimesh(tri_mesh: &TriMesh) -> Mesh {
    let mut positions = Vec::with_capacity(tri_mesh.positions.len() * 2);
    let mut indices = Vec::with_capacity(tri_mesh.positions.len() * 2);
    let scale = 0.2;
    for (idx, (pos, norm)) in tri_mesh
        .positions
        .iter()
        .zip(tri_mesh.normals.iter())
        .enumerate()
    {
        let start = idx * 2;
        positions.push([pos.x as f32, pos.y as f32, pos.z as f32]);
        let tip = pos + (*norm * scale);
        positions.push([tip.x as f32, tip.y as f32, tip.z as f32]);
        indices.push(start as u32);
        indices.push((start + 1) as u32);
    }
    let mut mesh = Mesh::new(PrimitiveTopology::LineList, RenderAssetUsages::default());
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.set_indices(Some(Indices::U32(indices)));
    mesh
}

fn demo_solids() -> Vec<(Solid, Color, Option<String>)> {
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
        (base, Color::srgb(0.2, 0.7, 1.0), None),
        (rotated, Color::srgb(0.8, 0.4, 0.2), None),
        (tilted, Color::srgb(0.5, 0.9, 0.4), None),
    ];

    solids.extend(load_fixture_solids());
    solids
}

fn load_fixture_solids() -> Vec<(Solid, Color, Option<String>)> {
    load_fixture("brep_rotated_boolean.json")
        .into_iter()
        .chain(load_fixture("brep_hole_boolean.json").into_iter())
        .collect()
}

fn load_fixture(file_name: &str) -> Vec<(Solid, Color, Option<String>)> {
    let data = include_str!(concat!("../../../tests/fixtures/", file_name));
    let fixture: BrepFixture = serde_json::from_str(data).expect("parse brep fixture");
    fixture
        .solids
        .into_iter()
        .filter_map(|definition| {
            let solid = solid_from_fixture(&definition)?;
            let color = color_from_name(&definition.name);
            Some((solid, color, Some(definition.name)))
        })
        .collect()
}

fn fixture_button_system(
    mut interaction_query: Query<
        (&FixtureToggleButton, &Interaction, &mut BackgroundColor),
        (Changed<Interaction>, With<Button>),
    >,
    mut viewer_state: ResMut<ViewerState>,
) {
    for (tag, interaction, mut color) in interaction_query.iter_mut() {
        if matches!(*interaction, Interaction::Clicked) {
            let entry = viewer_state
                .visibility
                .entry(tag.name.clone())
                .or_insert(true);
            *entry = !*entry;
            *color = if *entry {
                Color::GREEN.into()
            } else {
                Color::GRAY.into()
            };
            if *entry {
                if let Some(center) = viewer_state.fixture_centers.get(&tag.name) {
                    viewer_state.camera_target = Some(*center);
                }
            }
        }
    }
}

fn normals_toggle_system(
    mut interaction_query: Query<
        (&NormalsToggleButton, &Interaction, &mut BackgroundColor),
        (Changed<Interaction>, With<Button>),
    >,
    mut viewer_state: ResMut<ViewerState>,
) {
    for (_tag, interaction, mut color) in interaction_query.iter_mut() {
        if matches!(*interaction, Interaction::Clicked) {
            viewer_state.show_normals = !viewer_state.show_normals;
            *color = if viewer_state.show_normals {
                Color::GREEN.into()
            } else {
                Color::GRAY.into()
            };
        }
    }
}

fn update_fixture_visibility(
    viewer_state: Res<ViewerState>,
    mut query: Query<(&FixtureTag, &mut Visibility)>,
) {
    for (tag, mut visibility) in query.iter_mut() {
        if let Some(show) = viewer_state.visibility.get(&tag.name) {
            visibility.is_visible = *show;
        }
    }
}

fn update_normal_visibility(
    viewer_state: Res<ViewerState>,
    mut query: Query<&mut Visibility, With<NormalHelper>>,
) {
    for mut visibility in query.iter_mut() {
        visibility.is_visible = viewer_state.show_normals;
    }
}

fn uv_toggle_system(
    mut interaction_query: Query<
        (&UVToggleButton, &Interaction, &mut BackgroundColor),
        (Changed<Interaction>, With<Button>),
    >,
    mut viewer_state: ResMut<ViewerState>,
) {
    for (_tag, interaction, mut color) in interaction_query.iter_mut() {
        if matches!(*interaction, Interaction::Clicked) {
            viewer_state.show_uv_lines = !viewer_state.show_uv_lines;
            *color = if viewer_state.show_uv_lines {
                Color::GREEN.into()
            } else {
                Color::GRAY.into()
            };
        }
    }
}

fn update_uv_visibility(
    viewer_state: Res<ViewerState>,
    mut query: Query<&mut Visibility, With<FixtureUVLines>>,
) {
    for mut visibility in query.iter_mut() {
        visibility.is_visible = viewer_state.show_uv_lines;
    }
}

fn camera_focus_system(
    mut viewer_state: ResMut<ViewerState>,
    mut query: Query<&mut Transform, With<MainCamera>>,
) {
    if let Some(target) = viewer_state.camera_target.take() {
        for mut transform in query.iter_mut() {
            transform.translation = target + Vec3::new(0.0, 2.5, 4.0);
            transform.look_at(target, Vec3::Y);
        }
    }
}

fn load_fixture_solids() -> Vec<(Solid, Color)> {
    let data = include_str!("../../../tests/fixtures/brep_rotated_boolean.json");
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
        .map(|coords| shell.add_vertex(Point3::new(coords[0], coords[1], coords[2])))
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

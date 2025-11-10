//! 基于 B-Rep 的三角化与 OBJ 导出工具。

use crate::{
    brep::{FaceHandle, Shell, Solid},
    math::{normalize_or_zero, Point3, Vector3},
    tolerance::Tolerance,
};
use earcutr::earcut;

/// 由 `Shell`/`Solid` 转换得到的三角网格。
#[derive(Debug, Clone)]
pub struct TriMesh {
    /// 顶点位置。
    pub positions: Vec<Point3>,
    /// 对应顶点法向量（已归一化）。
    pub normals: Vec<Vector3>,
    /// 三角面索引，基于顶点数组的 0 基索引。
    pub indices: Vec<[usize; 3]>,
}

impl TriMesh {
    /// 将网格转换为 OBJ 字符串表示。
    pub fn to_obj_string(&self) -> String {
        let mut obj = String::new();
        obj.push_str("# FastCAD OBJ export\n");
        obj.push_str(&format!("# vertices: {}\n", self.positions.len()));
        obj.push_str(&format!("# triangles: {}\n", self.indices.len()));

        for p in &self.positions {
            obj.push_str(&format!("v {:.6} {:.6} {:.6}\n", p.x, p.y, p.z));
        }
        for n in &self.normals {
            obj.push_str(&format!("vn {:.6} {:.6} {:.6}\n", n.x, n.y, n.z));
        }

        for tri in &self.indices {
            // OBJ 索引从 1 开始，且复用顶点索引作为法线索引。
            let i0 = tri[0] + 1;
            let i1 = tri[1] + 1;
            let i2 = tri[2] + 1;
            obj.push_str(&format!("f {0}//{0} {1}//{1} {2}//{2}\n", i0, i1, i2));
        }
        obj
    }
}

/// 将 `Shell` 转换为三角网格。
pub fn shell_to_trimesh(shell: &Shell, tol: Tolerance) -> TriMesh {
    let positions: Vec<Point3> = shell.vertices().iter().map(|v| v.position()).collect();
    let mut normals = vec![Vector3::ZERO; positions.len()];
    let mut triangles = Vec::new();

    for (handle, face) in shell.faces() {
        let loops = shell.face_loops_indices(handle, tol.distance);
        if loops.outlines.is_empty() {
            continue;
        }

        let plane = match face.surface().plane() {
            Some(p) => p,
            None => continue,
        };

        let mut coords = Vec::new();
        let mut index_map = Vec::new();
        let mut hole_indices = Vec::new();
        let mut vertex_count = 0usize;

        for outline in &loops.outlines {
            if outline.len() < 3 {
                continue;
            }
            for &idx in outline {
                let uv = plane.to_local(positions[idx]);
                coords.push(uv.x);
                coords.push(uv.y);
                index_map.push(idx);
                vertex_count += 1;
            }
        }
        for hole in &loops.holes {
            if hole.len() < 3 {
                continue;
            }
            hole_indices.push(vertex_count);
            for &idx in hole.iter().rev() {
                let uv = plane.to_local(positions[idx]);
                coords.push(uv.x);
                coords.push(uv.y);
                index_map.push(idx);
                vertex_count += 1;
            }
        }

        if vertex_count < 3 {
            continue;
        }

        let earcut_indices = match earcut(&coords, &hole_indices, 2) {
            Ok(indices) => indices,
            Err(_) => continue,
        };
        if earcut_indices.len() < 3 {
            continue;
        }

        for tri in earcut_indices.chunks(3) {
            let mapped = [index_map[tri[0]], index_map[tri[1]], index_map[tri[2]]];
            let p0 = positions[mapped[0]];
            let p1 = positions[mapped[1]];
            let p2 = positions[mapped[2]];
            let oriented = orient_triangle(mapped, p0, p1, p2, plane.normal());
            let (i0, i1, i2) = (oriented[0], oriented[1], oriented[2]);
            let o0 = positions[i0];
            let o1 = positions[i1];
            let o2 = positions[i2];
            let normal = (o1 - o0).cross(o2 - o0);
            normals[i0] += normal;
            normals[i1] += normal;
            normals[i2] += normal;
            triangles.push(oriented);
        }
    }

    let normals = normals.into_iter().map(|n| normalize_or_zero(n)).collect();

    TriMesh {
        positions,
        normals,
        indices: triangles,
    }
}

/// 三角化单个面并返回面网格。
pub fn face_to_trimesh(shell: &Shell, face: FaceHandle, tol: Tolerance) -> Option<TriMesh> {
    let face_ref = shell.face(face);
    let plane = face_ref.surface().plane()?;
    let loops = shell.face_loops_indices(face, tol.distance);

    if loops.outlines.is_empty() {
        return None;
    }

    let mut coords = Vec::new();
    let mut index_map = Vec::new();
    let mut hole_indices = Vec::new();
    let mut vertex_count = 0usize;
    let positions: Vec<Point3> = shell.vertices().iter().map(|v| v.position()).collect();

    for outline in &loops.outlines {
        if outline.len() < 3 {
            continue;
        }
        for &idx in outline {
            let uv = plane.to_local(positions[idx]);
            coords.push(uv.x);
            coords.push(uv.y);
            index_map.push(idx);
            vertex_count += 1;
        }
    }

    for hole in &loops.holes {
        if hole.len() < 3 {
            continue;
        }
        hole_indices.push(vertex_count);
        for &idx in hole.iter().rev() {
            let uv = plane.to_local(positions[idx]);
            coords.push(uv.x);
            coords.push(uv.y);
            index_map.push(idx);
            vertex_count += 1;
        }
    }

    if vertex_count < 3 {
        return None;
    }

    let earcut_indices = earcut(&coords, &hole_indices, 2).ok()?;
    if earcut_indices.len() < 3 {
        return None;
    }

    let mut normals = vec![Vector3::ZERO; positions.len()];
    let mut triangles = Vec::new();
    for tri in earcut_indices.chunks(3) {
        let mapped = [index_map[tri[0]], index_map[tri[1]], index_map[tri[2]]];
        let p0 = positions[mapped[0]];
        let p1 = positions[mapped[1]];
        let p2 = positions[mapped[2]];
        let oriented = orient_triangle(mapped, p0, p1, p2, plane.normal());
        let (i0, i1, i2) = (oriented[0], oriented[1], oriented[2]);
        let o0 = positions[i0];
        let o1 = positions[i1];
        let o2 = positions[i2];
        let normal = (o1 - o0).cross(o2 - o0);
        normals[i0] += normal;
        normals[i1] += normal;
        normals[i2] += normal;
        triangles.push(oriented);
    }

    let normals = normals.into_iter().map(|n| normalize_or_zero(n)).collect();

    Some(TriMesh {
        positions,
        normals,
        indices: triangles,
    })
}

fn orient_triangle(
    indices: [usize; 3],
    p0: Point3,
    p1: Point3,
    p2: Point3,
    face_normal: Vector3,
) -> [usize; 3] {
    let tri_normal = (p1 - p0).cross(p2 - p0);
    if face_normal.dot(tri_normal) < 0.0 {
        [indices[0], indices[2], indices[1]]
    } else {
        indices
    }
}

/// 将 `Solid` 中全部壳体转换为单一三角网格。
pub fn solid_to_trimesh(solid: &Solid, tol: Tolerance) -> TriMesh {
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut indices = Vec::new();
    let mut offset = 0usize;

    for shell in solid.shells() {
        let mesh = shell_to_trimesh(shell, tol);
        for tri in mesh.indices {
            indices.push([tri[0] + offset, tri[1] + offset, tri[2] + offset]);
        }
        offset += mesh.positions.len();
        positions.extend(mesh.positions);
        normals.extend(mesh.normals);
    }

    TriMesh {
        positions,
        normals,
        indices,
    }
}

/// 将实体直接导出为 OBJ 字符串。
pub fn solid_to_obj(solid: &Solid, tol: Tolerance) -> String {
    let mesh = solid_to_trimesh(solid, tol);
    mesh.to_obj_string()
}

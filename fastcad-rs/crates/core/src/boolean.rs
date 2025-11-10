//! 简化布尔运算原型（仅支持轴对齐盒体）。

use crate::{
    brep::{FaceHandle, FaceLoopResult, FaceSurface, HalfEdgeHandle, Shell, Solid, VertexHandle},
    error::KernelError,
    geometry::{
        bspline::BsplineSurface, conical::ConicalSurface, cylindrical::CylindricalSurface,
        line::Line, plane::PlaneSurface,
    },
    math::{normalize_or_zero, Point2, Point3, Vector3},
    tolerance::{SurfaceKind, Tolerance},
    ParametricSurface,
};
use std::collections::{HashMap, HashSet};
use std::f64::consts::TAU;

/// 盒体交集。
pub fn intersect_axis_aligned(a: &Solid, b: &Solid, tol: Tolerance) -> Option<Solid> {
    let (a_min, a_max) = a.bounding_box();
    let (b_min, b_max) = b.bounding_box();
    intersect_axis_aligned_box_bounds(a_min, a_max, b_min, b_max, tol)
}

/// 盒体并集（仅限其中一个完全包含另一个）。
pub fn union_axis_aligned(a: &Solid, b: &Solid, tol: Tolerance) -> Option<Solid> {
    let unions = union_axis_aligned_solids(a, b, tol);
    if unions.is_empty() {
        return None;
    }
    let tol_value = tol.distance;
    if let (Some(mut boxes_a), Some(mut boxes_b)) = (
        collect_axis_boxes(a, tol_value),
        collect_axis_boxes(b, tol_value),
    ) {
        boxes_a.append(&mut boxes_b);
        if let Ok(solid) = build_union_solid(&boxes_a, tol_value) {
            return Some(solid);
        }
    }
    let mut shells = Vec::new();
    for part in unions {
        shells.extend(part.into_shells());
    }
    Solid::from_shells(shells).ok()
}

/// 盒体差集 `a \ b`，可能返回多个碎片。
pub fn subtract_axis_aligned(a: &Solid, b: &Solid, tol: Tolerance) -> Vec<Solid> {
    let (a_min, a_max) = a.bounding_box();
    let (b_min, b_max) = b.bounding_box();
    let inter_min = component_max(a_min, b_min);
    let inter_max = component_min(a_max, b_max);
    if separated(inter_min, inter_max, tol) {
        return vec![a.clone()];
    }
    if contains(b_min, b_max, a_min, a_max, tol) {
        return Vec::new();
    }

    let xs = partition_axis(a_min.x, a_max.x, b_min.x, b_max.x, tol);
    let ys = partition_axis(a_min.y, a_max.y, b_min.y, b_max.y, tol);
    let zs = partition_axis(a_min.z, a_max.z, b_min.z, b_max.z, tol);

    let mut cells = Vec::new();
    for x_pair in xs.windows(2) {
        let x0 = x_pair[0];
        let x1 = x_pair[1];
        if (x1 - x0) <= tol.distance {
            continue;
        }
        for y_pair in ys.windows(2) {
            let y0 = y_pair[0];
            let y1 = y_pair[1];
            if (y1 - y0) <= tol.distance {
                continue;
            }
            for z_pair in zs.windows(2) {
                let z0 = z_pair[0];
                let z1 = z_pair[1];
                if (z1 - z0) <= tol.distance {
                    continue;
                }

                let min = Point3::new(x0, y0, z0);
                let max = Point3::new(x1, y1, z1);
                if !contains(a_min, a_max, min, max, tol) {
                    continue;
                }
                let center = Point3::new((x0 + x1) * 0.5, (y0 + y1) * 0.5, (z0 + z1) * 0.5);
                if inside_box(center, b_min, b_max, tol) {
                    continue;
                }
                cells.push(BoxRange { min, max });
            }
        }
    }

    let merged = merge_boxes(cells, tol.distance);
    merged
        .into_iter()
        .filter_map(|range| Solid::axis_aligned_box(range.min, range.max).ok())
        .collect()
}

/// 平面壳体交集（当前仅支持轴对齐盒体）。
pub fn intersect_solids(a: &Solid, b: &Solid, tol: Tolerance) -> Vec<Solid> {
    let mut results = Vec::new();
    for shell_a in a.shells() {
        if let Some((amin, amax)) = shell_a.as_axis_aligned_box(tol.distance) {
            for shell_b in b.shells() {
                if let Some((bmin, bmax)) = shell_b.as_axis_aligned_box(tol.distance) {
                    if let Some(sol) =
                        intersect_axis_aligned_box_bounds(amin, amax, bmin, bmax, tol)
                    {
                        results.push(sol);
                    }
                }
            }
        }
    }
    results
}

/// 盒体并集（返回碎片集合）。
pub fn union_axis_aligned_solids(a: &Solid, b: &Solid, tol: Tolerance) -> Vec<Solid> {
    let mut result = Vec::new();
    let mut add = |solids: Vec<Solid>| {
        for solid in solids {
            result.push(solid);
        }
    };
    add(subtract_axis_aligned(a, b, tol));
    add(subtract_axis_aligned(b, a, tol));
    add(intersect_solids(a, b, tol));
    result
}

fn component_max(a: Point3, b: Point3) -> Point3 {
    Point3::new(a.x.max(b.x), a.y.max(b.y), a.z.max(b.z))
}

fn component_min(a: Point3, b: Point3) -> Point3 {
    Point3::new(a.x.min(b.x), a.y.min(b.y), a.z.min(b.z))
}

fn separated(min: Point3, max: Point3, tol: Tolerance) -> bool {
    (max.x - min.x) <= tol.distance
        || (max.y - min.y) <= tol.distance
        || (max.z - min.z) <= tol.distance
}

fn contains(
    outer_min: Point3,
    outer_max: Point3,
    inner_min: Point3,
    inner_max: Point3,
    tol: Tolerance,
) -> bool {
    outer_min.x <= inner_min.x + tol.distance
        && outer_min.y <= inner_min.y + tol.distance
        && outer_min.z <= inner_min.z + tol.distance
        && outer_max.x + tol.distance >= inner_max.x
        && outer_max.y + tol.distance >= inner_max.y
        && outer_max.z + tol.distance >= inner_max.z
}

fn inside_box(point: Point3, min: Point3, max: Point3, tol: Tolerance) -> bool {
    point.x >= min.x - tol.distance
        && point.x <= max.x + tol.distance
        && point.y >= min.y - tol.distance
        && point.y <= max.y + tol.distance
        && point.z >= min.z - tol.distance
        && point.z <= max.z + tol.distance
}

fn partition_axis(a_min: f64, a_max: f64, b_min: f64, b_max: f64, tol: Tolerance) -> Vec<f64> {
    let mut values = vec![a_min, a_max];
    if b_min > a_min + tol.distance && b_min < a_max - tol.distance {
        values.push(b_min);
    }
    if b_max > a_min + tol.distance && b_max < a_max - tol.distance {
        values.push(b_max);
    }
    values.sort_by(|lhs, rhs| lhs.partial_cmp(rhs).unwrap());
    values.dedup_by(|lhs, rhs| (*lhs - *rhs).abs() <= tol.distance);
    values
}

#[derive(Clone)]
struct BoxRange {
    min: Point3,
    max: Point3,
}

fn collect_axis_boxes(solid: &Solid, tol: f64) -> Option<Vec<BoxRange>> {
    let mut result = Vec::new();
    for shell in solid.shells() {
        let (min, max) = shell.as_axis_aligned_box(tol)?;
        result.push(BoxRange { min, max });
    }
    Some(result)
}

fn build_union_solid(boxes: &[BoxRange], tol: f64) -> Result<Solid, KernelError> {
    if boxes.is_empty() {
        return Err(KernelError::Topology("union requires at least one box"));
    }

    let mut xs = Vec::new();
    let mut ys = Vec::new();
    let mut zs = Vec::new();
    for range in boxes {
        xs.push(range.min.x);
        xs.push(range.max.x);
        ys.push(range.min.y);
        ys.push(range.max.y);
        zs.push(range.min.z);
        zs.push(range.max.z);
    }

    let xs = unique_axis_values(xs, tol);
    let ys = unique_axis_values(ys, tol);
    let zs = unique_axis_values(zs, tol);
    if xs.len() < 2 || ys.len() < 2 || zs.len() < 2 {
        return Err(KernelError::Topology("degenerate union grid"));
    }

    let nx = xs.len() - 1;
    let ny = ys.len() - 1;
    let nz = zs.len() - 1;
    let mut filled = vec![false; nx * ny * nz];

    for i in 0..nx {
        let x0 = xs[i];
        let x1 = xs[i + 1];
        if (x1 - x0) <= tol {
            continue;
        }
        for j in 0..ny {
            let y0 = ys[j];
            let y1 = ys[j + 1];
            if (y1 - y0) <= tol {
                continue;
            }
            for k in 0..nz {
                let z0 = zs[k];
                let z1 = zs[k + 1];
                if (z1 - z0) <= tol {
                    continue;
                }
                let center = Point3::new((x0 + x1) * 0.5, (y0 + y1) * 0.5, (z0 + z1) * 0.5);
                filled[cell_index(i, j, k, ny, nz)] = boxes.iter().any(|range| {
                    center.x >= range.min.x - tol
                        && center.x <= range.max.x + tol
                        && center.y >= range.min.y - tol
                        && center.y <= range.max.y + tol
                        && center.z >= range.min.z - tol
                        && center.z <= range.max.z + tol
                });
            }
        }
    }

    if !filled.iter().any(|value| *value) {
        return Err(KernelError::Topology("union produced empty volume"));
    }

    let mut shell = Shell::new();
    let mut vertex_cache: HashMap<(usize, usize, usize), VertexHandle> = HashMap::new();

    for i in 0..nx {
        let x0 = xs[i];
        let x1 = xs[i + 1];
        for j in 0..ny {
            let y0 = ys[j];
            let y1 = ys[j + 1];
            for k in 0..nz {
                let z0 = zs[k];
                let z1 = zs[k + 1];
                if !filled[cell_index(i, j, k, ny, nz)] {
                    continue;
                }
                if (x1 - x0) <= tol || (y1 - y0) <= tol || (z1 - z0) <= tol {
                    continue;
                }

                // -X face
                if i == 0 || !filled[cell_index(i - 1, j, k, ny, nz)] {
                    add_face(
                        &mut shell,
                        &mut vertex_cache,
                        [(i, j, k), (i, j, k + 1), (i, j + 1, k + 1), (i, j + 1, k)],
                        Point3::new(x0, y0, z0),
                        Vector3::new(0.0, 0.0, z1 - z0),
                        Vector3::new(0.0, y1 - y0, 0.0),
                        &xs,
                        &ys,
                        &zs,
                    )?;
                }
                // +X face
                if i + 1 == nx || !filled[cell_index(i + 1, j, k, ny, nz)] {
                    add_face(
                        &mut shell,
                        &mut vertex_cache,
                        [
                            (i + 1, j, k),
                            (i + 1, j + 1, k),
                            (i + 1, j + 1, k + 1),
                            (i + 1, j, k + 1),
                        ],
                        Point3::new(x1, y0, z0),
                        Vector3::new(0.0, y1 - y0, 0.0),
                        Vector3::new(0.0, 0.0, z1 - z0),
                        &xs,
                        &ys,
                        &zs,
                    )?;
                }
                // -Y face
                if j == 0 || !filled[cell_index(i, j - 1, k, ny, nz)] {
                    add_face(
                        &mut shell,
                        &mut vertex_cache,
                        [(i, j, k), (i + 1, j, k), (i + 1, j, k + 1), (i, j, k + 1)],
                        Point3::new(x0, y0, z0),
                        Vector3::new(x1 - x0, 0.0, 0.0),
                        Vector3::new(0.0, 0.0, z1 - z0),
                        &xs,
                        &ys,
                        &zs,
                    )?;
                }
                // +Y face
                if j + 1 == ny || !filled[cell_index(i, j + 1, k, ny, nz)] {
                    add_face(
                        &mut shell,
                        &mut vertex_cache,
                        [
                            (i, j + 1, k),
                            (i, j + 1, k + 1),
                            (i + 1, j + 1, k + 1),
                            (i + 1, j + 1, k),
                        ],
                        Point3::new(x0, y1, z0),
                        Vector3::new(0.0, 0.0, z1 - z0),
                        Vector3::new(x1 - x0, 0.0, 0.0),
                        &xs,
                        &ys,
                        &zs,
                    )?;
                }
                // -Z face
                if k == 0 || !filled[cell_index(i, j, k - 1, ny, nz)] {
                    add_face(
                        &mut shell,
                        &mut vertex_cache,
                        [(i, j + 1, k), (i + 1, j + 1, k), (i + 1, j, k), (i, j, k)],
                        Point3::new(x0, y1, z0),
                        Vector3::new(x1 - x0, 0.0, 0.0),
                        Vector3::new(0.0, y0 - y1, 0.0),
                        &xs,
                        &ys,
                        &zs,
                    )?;
                }
                // +Z face
                if k + 1 == nz || !filled[cell_index(i, j, k + 1, ny, nz)] {
                    add_face(
                        &mut shell,
                        &mut vertex_cache,
                        [
                            (i, j, k + 1),
                            (i + 1, j, k + 1),
                            (i + 1, j + 1, k + 1),
                            (i, j + 1, k + 1),
                        ],
                        Point3::new(x0, y0, z1),
                        Vector3::new(x1 - x0, 0.0, 0.0),
                        Vector3::new(0.0, y1 - y0, 0.0),
                        &xs,
                        &ys,
                        &zs,
                    )?;
                }
            }
        }
    }

    if shell.face_count() == 0 {
        return Err(KernelError::Topology("union produced no faces"));
    }

    Solid::from_shell(shell)
}

fn unique_axis_values(mut values: Vec<f64>, tol: f64) -> Vec<f64> {
    values.sort_by(|lhs, rhs| lhs.partial_cmp(rhs).unwrap());
    values.dedup_by(|lhs, rhs| (*lhs - *rhs).abs() <= tol);
    values
}

fn cell_index(i: usize, j: usize, k: usize, ny: usize, nz: usize) -> usize {
    (i * ny + j) * nz + k
}

fn get_vertex(
    shell: &mut Shell,
    cache: &mut HashMap<(usize, usize, usize), VertexHandle>,
    xi: usize,
    yi: usize,
    zi: usize,
    xs: &[f64],
    ys: &[f64],
    zs: &[f64],
) -> VertexHandle {
    let key = (xi, yi, zi);
    if let Some(handle) = cache.get(&key) {
        *handle
    } else {
        let position = Point3::new(xs[xi], ys[yi], zs[zi]);
        let handle = shell.add_vertex(position);
        cache.insert(key, handle);
        handle
    }
}

fn add_face(
    shell: &mut Shell,
    cache: &mut HashMap<(usize, usize, usize), VertexHandle>,
    vertices: [(usize, usize, usize); 4],
    origin: Point3,
    axis_u: Vector3,
    axis_v: Vector3,
    xs: &[f64],
    ys: &[f64],
    zs: &[f64],
) -> Result<(), KernelError> {
    let plane = PlaneSurface::new(origin, axis_u, axis_v)
        .ok_or(KernelError::Topology("degenerate face axes"))?;
    let loop_vertices: Vec<VertexHandle> = vertices
        .iter()
        .map(|&(xi, yi, zi)| get_vertex(shell, cache, xi, yi, zi, xs, ys, zs))
        .collect();
    shell.add_face_from_loop(&loop_vertices, plane)?;
    Ok(())
}

fn intersect_axis_aligned_box_bounds(
    a_min: Point3,
    a_max: Point3,
    b_min: Point3,
    b_max: Point3,
    tol: Tolerance,
) -> Option<Solid> {
    let min = component_max(a_min, b_min);
    let max = component_min(a_max, b_max);
    if separated(min, max, tol) {
        None
    } else {
        Solid::axis_aligned_box(min, max).ok()
    }
}

fn merge_boxes(mut boxes: Vec<BoxRange>, tol: f64) -> Vec<BoxRange> {
    if boxes.is_empty() {
        return boxes;
    }
    let mut changed = true;
    while changed {
        changed = false;
        for axis in 0..3 {
            let before = boxes.len();
            boxes = merge_axis(boxes, axis, tol);
            if boxes.len() < before {
                changed = true;
            }
        }
    }
    boxes
}

fn merge_axis(boxes: Vec<BoxRange>, axis: usize, tol: f64) -> Vec<BoxRange> {
    use std::collections::BTreeMap;

    fn quantize(value: f64, tol: f64) -> i64 {
        (value / tol).round() as i64
    }

    fn key_for(range: &BoxRange, axis: usize, tol: f64) -> (i64, i64, i64, i64) {
        match axis {
            0 => (
                quantize(range.min.y, tol),
                quantize(range.max.y, tol),
                quantize(range.min.z, tol),
                quantize(range.max.z, tol),
            ),
            1 => (
                quantize(range.min.x, tol),
                quantize(range.max.x, tol),
                quantize(range.min.z, tol),
                quantize(range.max.z, tol),
            ),
            _ => (
                quantize(range.min.x, tol),
                quantize(range.max.x, tol),
                quantize(range.min.y, tol),
                quantize(range.max.y, tol),
            ),
        }
    }

    fn component(point: &Point3, axis: usize) -> f64 {
        match axis {
            0 => point.x,
            1 => point.y,
            _ => point.z,
        }
    }

    fn set_component(point: &mut Point3, axis: usize, value: f64) {
        match axis {
            0 => point.x = value,
            1 => point.y = value,
            _ => point.z = value,
        }
    }

    fn approx_eq(a: f64, b: f64, tol: f64) -> bool {
        (a - b).abs() <= tol
    }

    let mut grouped: BTreeMap<(i64, i64, i64, i64), Vec<BoxRange>> = BTreeMap::new();
    for range in boxes {
        grouped
            .entry(key_for(&range, axis, tol))
            .or_default()
            .push(range);
    }

    let mut merged = Vec::new();
    for mut list in grouped.into_values() {
        list.sort_by(|lhs, rhs| {
            component(&lhs.min, axis)
                .partial_cmp(&component(&rhs.min, axis))
                .unwrap()
        });
        let mut current = list.remove(0);
        for next in list {
            if approx_eq(
                component(&current.max, axis),
                component(&next.min, axis),
                tol,
            ) {
                let next_max = component(&next.max, axis);
                set_component(&mut current.max, axis, next_max);
            } else {
                merged.push(current);
                current = next;
            }
        }
        merged.push(current);
    }

    merged
}

/// 导出壳体作为顶点数组和面环，供基线写出。
pub fn shell_vertices_faces(shell: &Shell) -> (Vec<Point3>, Vec<Vec<usize>>) {
    let vertices: Vec<Point3> = shell.vertices().iter().map(|v| v.position()).collect();
    let mut faces = Vec::new();
    for (handle, _) in shell.faces() {
        let loop_indices = shell
            .face_loop(handle)
            .into_iter()
            .map(|he| shell.half_edge(he).origin().0)
            .collect();
        faces.push(loop_indices);
    }
    (vertices, faces)
}

/// 两个面的交线段（支持平面与参数曲面）。
pub fn intersect_planar_faces(
    shell_a: &Shell,
    face_a: crate::brep::FaceHandle,
    shell_b: &Shell,
    face_b: crate::brep::FaceHandle,
    tol: Tolerance,
) -> Option<Vec<(Point3, Point3)>> {
    let surface_a = shell_a.face(face_a).surface();
    let surface_b = shell_b.face(face_b).surface();

    // 处理平面与平面的情况
    if let (Some(plane_a), Some(plane_b)) = (surface_a.plane(), surface_b.plane()) {
        return intersect_two_planes(plane_a, plane_b, shell_a, face_a, shell_b, face_b, tol);
    }

    // 处理平面与参数曲面的情况
    if let Some(plane) = surface_a.plane() {
        return intersect_plane_with_parametric_surface(
            plane, shell_a, face_a, shell_b, face_b, tol,
        );
    }

    if let Some(plane) = surface_b.plane() {
        return intersect_plane_with_parametric_surface(
            plane, shell_b, face_b, shell_a, face_a, tol,
        );
    }

    // 其他情况暂不支持
    None
}

/// 线段与面的交点（当前支持平面面片）。
pub fn intersect_line_with_face(
    shell: &Shell,
    face_handle: FaceHandle,
    line: &Line,
    tol: Tolerance,
) -> Vec<Point3> {
    let face = shell.face(face_handle);
    match face.surface() {
        FaceSurface::Plane(plane) => {
            let plane = *plane;
            if let Some(polygon) = face_polygon(shell, face_handle, tol.distance) {
                intersect_line_with_planar_face(&plane, &polygon, line, tol.distance)
                    .into_iter()
                    .map(|(point, _)| point)
                    .collect()
            } else {
                Vec::new()
            }
        }
        FaceSurface::Cylindrical(cylinder) => {
            intersect_line_with_cylindrical_face(shell, face_handle, cylinder, line, tol)
        }
        FaceSurface::Conical(cone) => {
            intersect_line_with_conical_face(shell, face_handle, cone, line, tol)
        }
        _ => Vec::new(),
    }
}

/// 通用面面求交封装，优先处理平面组合，必要时回退到基于边界取样的线段结果。
pub fn intersect_faces(
    shell_a: &Shell,
    face_a: FaceHandle,
    shell_b: &Shell,
    face_b: FaceHandle,
    tol: Tolerance,
) -> Option<Vec<(Point3, Point3)>> {
    let segments = intersect_faces_segments(shell_a, face_a, shell_b, face_b, tol);
    if segments.is_empty() {
        None
    } else {
        Some(segments)
    }
}

/// 面面求交并返回每条闭合曲线的采样点序列。
pub fn intersect_faces_loops(
    shell_a: &Shell,
    face_a: FaceHandle,
    shell_b: &Shell,
    face_b: FaceHandle,
    tol: Tolerance,
) -> Option<Vec<Vec<Point3>>> {
    let segments = intersect_faces_segments(shell_a, face_a, shell_b, face_b, tol);
    if segments.is_empty() {
        return None;
    }
    let loops = segments_to_loops(&segments, tol.distance);
    if loops.is_empty() {
        None
    } else {
        Some(loops)
    }
}

/// 交线环（相对于 `face_a` 判定外轮廓/孔洞）。
pub fn intersect_face_loops_classified(
    shell_a: &Shell,
    face_a: FaceHandle,
    shell_b: &Shell,
    face_b: FaceHandle,
    tol: Tolerance,
) -> Option<Vec<FaceIntersectionLoop>> {
    let loops3d = intersect_faces_loops(shell_a, face_a, shell_b, face_b, tol)?;
    classify_loops_for_face(&loops3d, shell_a, face_a, tol)
}

/// 同时返回两面的交线环分类结果。
pub fn intersect_faces_loops_classified(
    shell_a: &Shell,
    face_a: FaceHandle,
    shell_b: &Shell,
    face_b: FaceHandle,
    tol: Tolerance,
) -> Option<(Vec<FaceIntersectionLoop>, Vec<FaceIntersectionLoop>)> {
    let loops3d = intersect_faces_loops(shell_a, face_a, shell_b, face_b, tol)?;
    if loops3d.is_empty() {
        return None;
    }
    let loops_a = classify_loops_for_face(&loops3d, shell_a, face_a, tol).unwrap_or_default();
    let loops_b = classify_loops_for_face(&loops3d, shell_b, face_b, tol).unwrap_or_default();
    if loops_a.is_empty() && loops_b.is_empty() {
        None
    } else {
        Some((loops_a, loops_b))
    }
}

/// 返回交线段及两面环分类的完整结果。
pub fn intersect_faces_detail(
    shell_a: &Shell,
    face_a: FaceHandle,
    shell_b: &Shell,
    face_b: FaceHandle,
    tol: Tolerance,
) -> Option<FaceIntersectionDetail> {
    let segments = intersect_faces_segments(shell_a, face_a, shell_b, face_b, tol);
    if segments.is_empty() {
        return None;
    }
    let loops3d = segments_to_loops(&segments, tol.distance);
    eprintln!(
        "segments loops count {} segments length {}",
        loops3d.len(),
        segments.len()
    );
    let mut fallback_loops = build_face_loops_from_segments(&segments, tol.distance);
    dedup_face_loops(&mut fallback_loops, tol.distance);
    let face_a_tol = tolerance_for_face(shell_a.face(face_a).surface(), tol);
    let face_b_tol = tolerance_for_face(shell_b.face(face_b).surface(), tol);
    let initial_loops_a =
        classify_loops_for_face(&loops3d, shell_a, face_a, face_a_tol).unwrap_or_default();
    let initial_loops_b =
        classify_loops_for_face(&loops3d, shell_b, face_b, face_b_tol).unwrap_or_default();
    let loops_on_face_a = if initial_loops_a.is_empty() {
        fallback_loops.clone()
    } else {
        initial_loops_a
    };
    let mut loops_on_face_a = loops_on_face_a;
    dedup_face_loops(&mut loops_on_face_a, face_a_tol.distance);
    let loops_on_face_b = if initial_loops_b.is_empty() {
        fallback_loops
    } else {
        initial_loops_b
    };
    let loops_on_face_a =
        filter_loops_against_boundary(loops_on_face_a, shell_a, face_a, face_a_tol.distance);
    let loops_on_face_b =
        filter_loops_against_boundary(loops_on_face_b, shell_b, face_b, face_b_tol.distance);
    let mut loops_on_face_b = loops_on_face_b;
    dedup_face_loops(&mut loops_on_face_b, face_b_tol.distance);
    let projection_face_a =
        face_projection_with_intersections(shell_a, face_a, &loops_on_face_a, face_a_tol);
    let projection_face_b =
        face_projection_with_intersections(shell_b, face_b, &loops_on_face_b, face_b_tol);
    Some(FaceIntersectionDetail {
        segments,
        loops_on_face_a,
        loops_on_face_b,
        projection_face_a,
        projection_face_b,
    })
}

/// 构建包含交线环的面投影。
pub fn face_projection_with_intersections(
    shell: &Shell,
    face: FaceHandle,
    loops: &[FaceIntersectionLoop],
    tol: Tolerance,
) -> Option<FaceProjection> {
    let mut projection = FaceProjection::from_face(shell, face, tol)?;
    projection.add_intersection_loops(loops, tol.distance);
    Some(projection)
}

/// 将平面面片根据交线裁剪并在壳体中生成新面片（不会删除原面）。
pub fn clip_plane_face_to_shell(
    shell: &mut Shell,
    face: FaceHandle,
    loops: &[FaceIntersectionLoop],
    mode: FaceClipMode,
    tol: Tolerance,
) -> Result<Vec<FaceHandle>, KernelError> {
    let plane = match shell.face(face).surface() {
        FaceSurface::Plane(pl) => *pl,
        _ => {
            return Err(KernelError::Topology(
                "clip_plane_face_to_shell currently supports plane faces only",
            ))
        }
    };
    let projection = face_projection_with_intersections(shell, face, loops, tol)
        .ok_or(KernelError::Topology("failed to build face projection"))?;
    let world_loops = projection
        .clipped_world_loops(loops, mode, tol.distance)
        .ok_or(KernelError::Topology("no loops after clipping"))?;
    create_plane_faces_from_loops(shell, plane, &world_loops, tol.distance, None)
}

/// 将裁剪记录转换为世界坐标环集合。
pub fn build_world_loops_from_split(
    shell: &Shell,
    split: &FaceSplitRecord,
    mode: FaceClipMode,
    tol: Tolerance,
) -> Option<Vec<(Vec<Point3>, bool)>> {
    if let Some(projection) = split
        .projection
        .clone()
        .or_else(|| FaceProjection::from_face(shell, split.face, tol))
    {
        projection.clipped_world_loops(&split.loops, mode, tol.distance)
    } else if !split.loops.is_empty() {
        Some(
            split
                .loops
                .iter()
                .map(|loop_info| (loop_info.points.clone(), loop_info.is_hole))
                .collect(),
        )
    } else {
        None
    }
}

fn intersect_faces_segments(
    shell_a: &Shell,
    face_a: FaceHandle,
    shell_b: &Shell,
    face_b: FaceHandle,
    tol: Tolerance,
) -> Vec<(Point3, Point3)> {
    if let Some(segments) = intersect_planar_faces(shell_a, face_a, shell_b, face_b, tol) {
        if !segments.is_empty() {
            return segments;
        }
    }

    let mut points = collect_edge_face_intersections(shell_a, face_a, shell_b, face_b, tol);
    if points.len() < 2 {
        points = collect_edge_face_intersections(shell_b, face_b, shell_a, face_a, tol);
    }

    if points.len() < 2 {
        return Vec::new();
    }

    segments_from_points(&points, tol.distance)
}

fn operation_clip_mode(
    operation: BooleanOperation,
    is_face_from_first: bool,
    _is_plane: bool,
) -> Option<FaceClipMode> {
    match operation {
        BooleanOperation::Union => Some(FaceClipMode::Merge),
        BooleanOperation::Intersection => Some(FaceClipMode::ReplaceWithIntersections),
        BooleanOperation::Difference => {
            if is_face_from_first {
                Some(FaceClipMode::ReplaceWithIntersections)
            } else {
                None
            }
        }
    }
}

fn tolerance_for_face(surface: &FaceSurface, base: Tolerance) -> Tolerance {
    let kind = match surface {
        FaceSurface::Plane(_) => SurfaceKind::Plane,
        FaceSurface::Cylindrical(_) => SurfaceKind::Cylindrical,
        FaceSurface::Conical(_) => SurfaceKind::Conical,
        FaceSurface::Bspline(_) => SurfaceKind::Bspline,
    };
    let preset = Tolerance::for_surface_kind(kind);
    Tolerance::with_values(
        preset.distance.max(base.distance),
        preset.angle.max(base.angle),
    )
}

/// 收集两个壳体之间平面面片的交线细节。
pub fn collect_plane_face_intersections(
    shell_a: &Shell,
    shell_b: &Shell,
    tol: Tolerance,
) -> Vec<FaceIntersectionPair> {
    let mut results = Vec::new();
    for (face_a_handle, face_a) in shell_a.faces() {
        if !matches!(face_a.surface(), FaceSurface::Plane(_)) {
            continue;
        }
        for (face_b_handle, _face_b) in shell_b.faces() {
            if let Some(detail) =
                intersect_faces_detail(shell_a, face_a_handle, shell_b, face_b_handle, tol)
            {
                if !detail.segments.is_empty() {
                    results.push(FaceIntersectionPair {
                        face_a: face_a_handle,
                        face_b: face_b_handle,
                        detail,
                    });
                }
            }
        }
    }
    dedup_intersection_pairs(results, tol.distance)
}

fn collect_plane_split_requests(
    plane_pairs: &[FaceIntersectionPair],
    operation: BooleanOperation,
    on_first_shell: bool,
    tol: f64,
) -> Vec<(FaceSplitRecord, FaceClipMode)> {
    let mut splits = Vec::new();
    for pair in plane_pairs {
        let is_face_from_first = on_first_shell;
        let face_handle = if on_first_shell {
            pair.face_a
        } else {
            pair.face_b
        };
        if let Some(mode) = operation_clip_mode(operation, is_face_from_first, true) {
            eprintln!(
                "plane pair {:?} segments {}, loopsA {}, loopsB {}",
                face_handle,
                pair.detail.segments.len(),
                pair.detail.loops_on_face_a.len(),
                pair.detail.loops_on_face_b.len()
            );
            let split = FaceSplitRecord::from_detail(face_handle, &pair.detail, on_first_shell);
            let split = if split.loops.is_empty() {
                let fallback_loops = build_face_loops_from_segments(&pair.detail.segments, tol);
                if fallback_loops.is_empty() {
                    split
                } else {
                    FaceSplitRecord {
                        loops: fallback_loops,
                        ..split
                    }
                }
            } else {
                split
            };
            if split.loops.is_empty() {
                eprintln!(
                    "plane split request still has no loops for face {:?}",
                    face_handle
                );
            }
            if !split.loops.is_empty() {
                splits.push((split, mode));
            }
        }
    }
    splits
}

fn rebuild_shell_from_plane_pairs(
    shell: &Shell,
    plane_pairs: &[FaceIntersectionPair],
    operation: BooleanOperation,
    on_first_shell: bool,
    tol: Tolerance,
) -> Result<Option<Shell>, KernelError> {
    if plane_pairs.is_empty() {
        return Ok(None);
    }
    let split_requests =
        collect_plane_split_requests(plane_pairs, operation, on_first_shell, tol.distance);
    if split_requests.is_empty() {
        return Ok(None);
    }
    rebuild_shell_from_splits(shell, &split_requests, tol).map(Some)
}

/// 两个平面的交线段（仅支持无孔平面）。
fn intersect_two_planes(
    plane_a: PlaneSurface,
    plane_b: PlaneSurface,
    shell_a: &Shell,
    face_a: crate::brep::FaceHandle,
    shell_b: &Shell,
    face_b: crate::brep::FaceHandle,
    tol: Tolerance,
) -> Option<Vec<(Point3, Point3)>> {
    let (line_point, line_dir) = plane_a.intersection_line(&plane_b, tol.distance)?;

    let poly_a = face_polygon(shell_a, face_a, tol.distance)?;
    let poly_b = face_polygon(shell_b, face_b, tol.distance)?;

    let intervals_a = clip_line_with_polygon(&plane_a, line_point, line_dir, &poly_a, tol.distance);
    let intervals_b = clip_line_with_polygon(&plane_b, line_point, line_dir, &poly_b, tol.distance);

    if intervals_a.is_empty() || intervals_b.is_empty() {
        return None;
    }

    let overlaps = intersect_intervals(&intervals_a, &intervals_b, tol.distance);
    if overlaps.is_empty() {
        return None;
    }

    let mut segments = Vec::new();
    for (t0, t1) in overlaps {
        if t1 - t0 <= tol.distance {
            continue;
        }
        let start = line_point + line_dir * t0;
        let end = line_point + line_dir * t1;
        segments.push((start, end));
    }
    if segments.is_empty() {
        None
    } else {
        Some(segments)
    }
}

/// 平面与参数曲面的交线。
fn intersect_plane_with_parametric_surface(
    plane: PlaneSurface,
    plane_shell: &Shell,
    plane_face: crate::brep::FaceHandle,
    surface_shell: &Shell,
    surface_face: crate::brep::FaceHandle,
    tol: Tolerance,
) -> Option<Vec<(Point3, Point3)>> {
    // 尝试类型转换以使用特殊算法
    let face_surface = surface_shell.face(surface_face).surface();

    // 平面与圆柱的交线
    if let FaceSurface::Cylindrical(cylinder) = face_surface {
        return intersect_plane_cylinder(plane, cylinder, plane_shell, plane_face, tol);
    }

    // 平面与圆锥的交线
    if let FaceSurface::Conical(cone) = face_surface {
        return intersect_plane_cone(plane, cone, plane_shell, plane_face, tol);
    }

    // 通用方法：采样曲面上的点，找到与平面的交点
    // 这是一个简化实现，对于复杂曲面可能需要更精确的方法
    None
}

/// 平面与圆柱的交线。
fn intersect_plane_cylinder(
    plane: PlaneSurface,
    cylinder: &CylindricalSurface,
    plane_shell: &Shell,
    plane_face: crate::brep::FaceHandle,
    tol: Tolerance,
) -> Option<Vec<(Point3, Point3)>> {
    let plane_normal = plane.normal();
    let cylinder_axis = cylinder.axis_direction();
    let dot_product = plane_normal.dot(cylinder_axis).abs();

    // 检查平面是否平行于圆柱轴线
    if dot_product < tol.distance {
        // 平面平行于轴线：结果是两条直线
        // 计算平面与圆柱中心线的交点
        let center_line_origin = cylinder.center_line_origin();
        let plane_proj = plane.project(center_line_origin);
        let distance_to_center = plane_proj.distance;

        if distance_to_center.abs() > cylinder.radius() + tol.distance {
            return None; // 不相交
        }

        if (distance_to_center.abs() - cylinder.radius()).abs() < tol.distance {
            // 相切：一条直线
            let radius_vec = cylinder.base_plane().u_axis() * cylinder.radius();
            let point_on_cylinder = center_line_origin + radius_vec;

            // 投影到平面
            let proj = plane.project(point_on_cylinder);
            let line_point = point_on_cylinder - plane_normal * proj.distance;

            // 沿轴线方向延伸
            let v_range = cylinder.v_range();
            let start = line_point + cylinder_axis * v_range.min;
            let end = line_point + cylinder_axis * v_range.max;

            return Some(vec![(start, end)]);
        }

        // 两条平行线
        let perp = normalize_or_zero(plane_normal.cross(cylinder_axis));
        let radius_vec = cylinder.base_plane().u_axis() * cylinder.radius();
        let offset = (cylinder.radius() * cylinder.radius()
            - distance_to_center * distance_to_center)
            .sqrt();

        let mut segments = Vec::new();
        let v_range = cylinder.v_range();

        // 第一条线
        let point1 = center_line_origin + radius_vec + perp * offset;
        let proj1 = plane.project(point1);
        let line1_point = point1 - plane_normal * proj1.distance;
        segments.push((
            line1_point + cylinder_axis * v_range.min,
            line1_point + cylinder_axis * v_range.max,
        ));

        // 第二条线
        let point2 = center_line_origin + radius_vec - perp * offset;
        let proj2 = plane.project(point2);
        let line2_point = point2 - plane_normal * proj2.distance;
        segments.push((
            line2_point + cylinder_axis * v_range.min,
            line2_point + cylinder_axis * v_range.max,
        ));

        return Some(segments);
    } else {
        // 平面不平行于轴线：结果是椭圆或圆
        // 计算平面与圆柱轴线的交点
        let center_line_origin = cylinder.center_line_origin();
        let center_proj = plane.project(center_line_origin);
        let center_on_plane = center_line_origin - plane_normal * center_proj.distance;

        // 计算平面法向与圆柱轴线的夹角
        let cos_angle = plane_normal.dot(cylinder_axis).abs();
        let sin_angle = (1.0 - cos_angle * cos_angle).sqrt();

        if sin_angle < tol.distance {
            // 平面垂直于轴线：结果是圆
            let radius = cylinder.radius();
            let circle_center = center_on_plane;

            // 在平面内生成圆的采样点
            let num_samples = 32;
            let mut segments = Vec::new();
            let poly_world = face_polygon(plane_shell, plane_face, tol.distance)?;
            let poly_local: Vec<_> = poly_world.iter().map(|p| plane.to_local(*p)).collect();

            for i in 0..num_samples {
                let u1 = 2.0 * std::f64::consts::PI * (i as f64) / (num_samples as f64);
                let u2 = 2.0 * std::f64::consts::PI * ((i + 1) as f64) / (num_samples as f64);

                let p1 = circle_center
                    + plane.u_axis() * (radius * u1.cos())
                    + plane.v_axis() * (radius * u1.sin());
                let p2 = circle_center
                    + plane.u_axis() * (radius * u2.cos())
                    + plane.v_axis() * (radius * u2.sin());

                if point_in_polygon_2d(&plane.to_local(p1), &poly_local, tol.distance) {
                    segments.push((p1, p2));
                }
            }

            return if segments.is_empty() {
                None
            } else {
                Some(segments)
            };
        }

        // 椭圆情况：椭圆长轴半径 = 圆柱半径 / sin(夹角)
        let major_radius = cylinder.radius() / sin_angle;
        // 椭圆短轴半径 = 圆柱半径（当平面倾斜时）
        let minor_radius = cylinder.radius();

        // 计算椭圆的方向
        // 长轴方向：平面法向与圆柱轴线的叉积（在平面内）
        let minor_axis_dir = normalize_or_zero(plane_normal.cross(cylinder_axis));
        // 长轴方向：垂直于短轴方向（在平面内）
        let major_axis_dir = normalize_or_zero(plane_normal.cross(minor_axis_dir));

        // 采样椭圆上的点，生成线段
        let num_samples = 32;
        let mut segments = Vec::new();
        let poly_world = face_polygon(plane_shell, plane_face, tol.distance)?;
        let poly_local: Vec<_> = poly_world.iter().map(|p| plane.to_local(*p)).collect();

        for i in 0..num_samples {
            let u1 = 2.0 * std::f64::consts::PI * (i as f64) / (num_samples as f64);
            let u2 = 2.0 * std::f64::consts::PI * ((i + 1) as f64) / (num_samples as f64);

            let p1 = center_on_plane
                + major_axis_dir * (major_radius * u1.cos())
                + minor_axis_dir * (minor_radius * u1.sin());
            let p2 = center_on_plane
                + major_axis_dir * (major_radius * u2.cos())
                + minor_axis_dir * (minor_radius * u2.sin());

            // 检查点是否在平面多边形内
            if point_in_polygon_2d(&plane.to_local(p1), &poly_local, tol.distance) {
                segments.push((p1, p2));
            }
        }

        if segments.is_empty() {
            None
        } else {
            Some(segments)
        }
    }
}

/// 平面与圆锥的交线（简化实现）。
fn intersect_plane_cone(
    plane: PlaneSurface,
    cone: &crate::geometry::conical::ConicalSurface,
    plane_shell: &Shell,
    plane_face: crate::brep::FaceHandle,
    tol: Tolerance,
) -> Option<Vec<(Point3, Point3)>> {
    let plane_normal = plane.normal();
    let cone_axis = cone.axis_direction();
    let apex = cone.apex();

    // 检查平面是否通过顶点
    let apex_proj = plane.project(apex);
    let apex_distance = apex_proj.distance.abs();

    if apex_distance < tol.distance {
        // 平面通过顶点：结果是两条直线
        return intersect_plane_through_apex(plane, cone, plane_shell, plane_face, tol);
    }

    // 平面不通过顶点：计算交线（通常是椭圆、抛物线或双曲线）
    // 计算平面法向与圆锥轴线的夹角
    let cos_angle = plane_normal.dot(cone_axis).abs();
    let semi_angle = cone.semi_angle();

    // 计算平面与圆锥轴线的夹角
    let plane_angle = cos_angle.acos();

    // 如果平面角度接近圆锥半角，结果是抛物线
    // 如果平面角度小于圆锥半角，结果是椭圆
    // 如果平面角度大于圆锥半角，结果是双曲线

    if plane_angle < semi_angle - tol.distance {
        // 椭圆情况：这是最常见的情况
        return intersect_plane_cone_ellipse(plane, cone, plane_shell, plane_face, tol);
    } else if (plane_angle - semi_angle).abs() < tol.distance {
        // 抛物线情况：简化处理，采样生成点
        return intersect_plane_cone_parabola(plane, cone, plane_shell, plane_face, tol);
    } else {
        // 双曲线情况：简化处理，采样生成点
        return intersect_plane_cone_hyperbola(plane, cone, plane_shell, plane_face, tol);
    }
}

/// 平面通过圆锥顶点时的交线（两条直线）。
fn intersect_plane_through_apex(
    plane: PlaneSurface,
    cone: &crate::geometry::conical::ConicalSurface,
    plane_shell: &Shell,
    plane_face: crate::brep::FaceHandle,
    tol: Tolerance,
) -> Option<Vec<(Point3, Point3)>> {
    let plane_normal = plane.normal();
    let cone_axis = cone.axis_direction();
    let apex = cone.apex();

    // 计算平面与圆锥的交线方向
    // 这两条线在平面内，通过顶点，并且与圆锥轴线的夹角等于圆锥半角
    let perp = normalize_or_zero(plane_normal.cross(cone_axis));
    if perp.length_squared() < 1e-24 {
        return None; // 平面平行于轴线，不相交
    }

    // 在平面内生成两条线
    let semi_angle = cone.semi_angle();
    let tan_angle = semi_angle.tan();

    // 计算两条线的方向（在平面内）
    let base_u = plane.u_axis();
    let base_v = plane.v_axis();

    // 第一条线：在平面内，与轴线投影的夹角等于半角
    let v_range = cone.v_range();
    let v_max = v_range.max.min(100.0); // 限制范围

    // 简化：生成两条从顶点出发的直线
    let dir1 = normalize_or_zero(base_u + base_v * tan_angle);
    let dir2 = normalize_or_zero(base_u - base_v * tan_angle);

    let mut segments = Vec::new();
    let poly = face_polygon(plane_shell, plane_face, tol.distance)?;
    let poly_local: Vec<_> = poly.iter().map(|p| plane.to_local(*p)).collect();

    // 第一条线
    let p1_start = apex;
    let p1_end = apex + dir1 * v_max;
    if point_in_polygon_2d(&plane.to_local(p1_end), &poly_local, tol.distance) {
        segments.push((p1_start, p1_end));
    }

    // 第二条线
    let p2_start = apex;
    let p2_end = apex + dir2 * v_max;
    if point_in_polygon_2d(&plane.to_local(p2_end), &poly_local, tol.distance) {
        segments.push((p2_start, p2_end));
    }

    if segments.is_empty() {
        None
    } else {
        Some(segments)
    }
}

/// 平面与圆锥的交线（椭圆情况）。
fn intersect_plane_cone_ellipse(
    plane: PlaneSurface,
    cone: &crate::geometry::conical::ConicalSurface,
    plane_shell: &Shell,
    plane_face: crate::brep::FaceHandle,
    tol: Tolerance,
) -> Option<Vec<(Point3, Point3)>> {
    let plane_normal = plane.normal();
    let cone_axis = cone.axis_direction();
    let apex = cone.apex();
    let semi_angle = cone.semi_angle();

    // 椭圆的长轴和短轴半径（简化计算）
    // 这需要求解圆锥方程与平面方程的交线
    // 简化：采样圆锥上的点，找到与平面的交点

    let num_samples = 64;
    let mut intersection_points = Vec::new();

    // 在圆锥上采样点
    for i in 0..num_samples {
        let u = 2.0 * std::f64::consts::PI * (i as f64) / (num_samples as f64);

        // 尝试找到这条母线（u固定）与平面的交点
        // 圆锥上的点：apex + v * (sin(半角) * 径向方向 + cos(半角) * 轴线方向)
        let radial_dir =
            cone.base_plane().u_axis() * u.cos() + cone.base_plane().v_axis() * u.sin();
        let sin_a = semi_angle.sin();
        let cos_a = semi_angle.cos();

        // 母线方向
        let gen_dir = sin_a * radial_dir + cos_a * cone_axis;

        // 求解：apex + t * gen_dir 在平面上
        // 平面方程：(p - plane.origin) · plane.normal = 0
        let v_to_plane = plane.origin() - apex;
        let denom = gen_dir.dot(plane_normal);

        if denom.abs() > tol.distance {
            let t = v_to_plane.dot(plane_normal) / denom;
            if t > 0.0 {
                let point = apex + gen_dir * t;
                let uv = plane.to_local(point);
                intersection_points.push((point, uv));
            }
        }
    }

    if intersection_points.len() < 3 {
        return None;
    }

    // 对交点排序，生成线段
    let poly = face_polygon(plane_shell, plane_face, tol.distance)?;
    let poly_local: Vec<_> = poly.iter().map(|p| plane.to_local(*p)).collect();
    let mut segments = Vec::new();

    for i in 0..intersection_points.len() {
        let j = (i + 1) % intersection_points.len();
        let (p1, uv1) = &intersection_points[i];
        let (p2, _uv2) = &intersection_points[j];

        if point_in_polygon_2d(uv1, &poly_local, tol.distance) {
            segments.push((*p1, *p2));
        }
    }

    if segments.is_empty() {
        None
    } else {
        Some(segments)
    }
}

/// 平面与圆锥的交线（抛物线情况）。
fn intersect_plane_cone_parabola(
    plane: PlaneSurface,
    cone: &crate::geometry::conical::ConicalSurface,
    plane_shell: &Shell,
    plane_face: crate::brep::FaceHandle,
    tol: Tolerance,
) -> Option<Vec<(Point3, Point3)>> {
    // 抛物线情况：简化实现，采样生成点
    // 这需要更精确的数学计算，暂时使用采样方法
    intersect_plane_cone_ellipse(plane, cone, plane_shell, plane_face, tol)
}

/// 平面与圆锥的交线（双曲线情况）。
fn intersect_plane_cone_hyperbola(
    plane: PlaneSurface,
    cone: &crate::geometry::conical::ConicalSurface,
    plane_shell: &Shell,
    plane_face: crate::brep::FaceHandle,
    tol: Tolerance,
) -> Option<Vec<(Point3, Point3)>> {
    // 双曲线情况：简化实现，采样生成点
    // 这需要更精确的数学计算，暂时使用采样方法
    intersect_plane_cone_ellipse(plane, cone, plane_shell, plane_face, tol)
}

/// 检查点是否在多边形内（2D）。
fn point_in_polygon_2d(point: &Point2, polygon: &[Point2], tol: f64) -> bool {
    if polygon.len() < 3 {
        return false;
    }
    // 若点与多边形顶点或边界距离在容差内，视作内部
    for i in 0..polygon.len() {
        let a = polygon[i];
        let b = polygon[(i + 1) % polygon.len()];
        if (a - *point).length() <= tol {
            return true;
        }
        let edge = b - a;
        let edge_len_sq = edge.length_squared();
        if edge_len_sq > tol * tol {
            let proj = (*point - a).dot(edge) / edge_len_sq;
            let clamped = proj.clamp(0.0, 1.0);
            let closest = a + edge * clamped;
            if (closest - *point).length() <= tol {
                return true;
            }
        }
    }

    let mut inside = false;
    let mut j = polygon.len() - 1;

    for i in 0..polygon.len() {
        let pi = polygon[i];
        let pj = polygon[j];

        if ((pi.y > point.y) != (pj.y > point.y))
            && (point.x < (pj.x - pi.x) * (point.y - pi.y) / (pj.y - pi.y) + pi.x)
        {
            inside = !inside;
        }
        j = i;
    }

    inside
}

fn face_polygon(shell: &Shell, face: crate::brep::FaceHandle, tol: f64) -> Option<Vec<Point3>> {
    let loops = shell.face_loops_indices(face, tol);
    if loops.outlines.is_empty() {
        return None;
    }
    let indices = &loops.outlines[0];
    if indices.len() < 3 {
        return None;
    }
    let mut result = Vec::with_capacity(indices.len());
    for &idx in indices {
        result.push(shell.vertices()[idx].position());
    }
    Some(result)
}

fn clip_line_with_polygon(
    plane: &PlaneSurface,
    line_point: Point3,
    line_dir: Vector3,
    polygon: &[Point3],
    tol: f64,
) -> Vec<(f64, f64)> {
    if polygon.len() < 3 {
        return Vec::new();
    }

    let lp2 = plane.to_local(line_point);
    let lp_dir_pt = line_point + line_dir;
    let dir2_pt = plane.to_local(lp_dir_pt);
    let line_dir2 = Point2::new(dir2_pt.x - lp2.x, dir2_pt.y - lp2.y);
    if line_dir2.length_squared() <= tol * tol {
        return Vec::new();
    }

    let mut polygon2: Vec<Point2> = polygon.iter().map(|p| plane.to_local(*p)).collect();
    if polygon2.last() == polygon2.first() {
        polygon2.pop();
    }

    let mut ts = Vec::new();
    let mut prev = polygon2.last().cloned().unwrap();
    for curr in &polygon2 {
        if let Some(t) = intersect_line_segment(lp2, line_dir2, prev, *curr, tol) {
            ts.push(t);
        }
        prev = *curr;
    }

    if ts.is_empty() {
        return Vec::new();
    }
    ts.sort_by(|a, b| a.partial_cmp(b).unwrap());
    ts.dedup_by(|a, b| (*a - *b).abs() <= tol);

    let mut intervals = Vec::new();
    for pair in ts.windows(2) {
        let start = pair[0];
        let end = pair[1];
        let mid = (start + end) * 0.5;
        let mid_point = lp2 + line_dir2 * mid;
        if point_in_polygon(&polygon2, mid_point, tol) {
            intervals.push((start, end));
        }
    }
    intervals
}

fn intersect_line_with_planar_face(
    plane: &PlaneSurface,
    polygon: &[Point3],
    line: &Line,
    tol: f64,
) -> Vec<(Point3, f64)> {
    if polygon.len() < 3 {
        return Vec::new();
    }
    let start = line.start();
    let end = line.end();
    let dir = end - start;
    let normal = plane.normal();
    let mut result: Vec<(Point3, f64)> = Vec::new();

    let denom = dir.dot(normal);
    if denom.abs() > tol {
        let diff = plane.origin() - start;
        let t = diff.dot(normal) / denom;
        if t >= -tol && t <= 1.0 + tol {
            let point = start + dir * t;
            let uv = plane.to_local(point);
            let polygon_uv: Vec<Point2> = polygon.iter().map(|p| plane.to_local(*p)).collect();
            if point_in_polygon(&polygon_uv, uv, tol) {
                push_unique_point_with_param(&mut result, point, t, tol);
            }
        }
        return result;
    }

    // 线段与平面平行：若线段落在平面上，则裁剪至多边形范围
    let start_proj = plane.project(start);
    let end_proj = plane.project(end);
    if start_proj.distance.abs() > tol || end_proj.distance.abs() > tol {
        return result;
    }

    let polygon_uv: Vec<Point2> = polygon.iter().map(|p| plane.to_local(*p)).collect();
    let seg_start = start_proj.uv;
    let seg_end = end_proj.uv;
    let mut ts = Vec::new();
    if point_in_polygon(&polygon_uv, seg_start, tol) {
        ts.push(0.0);
    }
    if point_in_polygon(&polygon_uv, seg_end, tol) {
        ts.push(1.0);
    }

    for i in 0..polygon_uv.len() {
        let a = polygon_uv[i];
        let b = polygon_uv[(i + 1) % polygon_uv.len()];
        for t in segment_segment_intersections(seg_start, seg_end, a, b, tol) {
            ts.push(t);
        }
    }

    if ts.is_empty() {
        return result;
    }

    ts.sort_by(|a, b| a.partial_cmp(b).unwrap());
    ts.dedup_by(|a, b| (*a - *b).abs() <= tol);

    let mut intervals = Vec::new();
    for pair in ts.windows(2) {
        let t0 = pair[0];
        let t1 = pair[1];
        if (t1 - t0) <= tol {
            continue;
        }
        let mid = (t0 + t1) * 0.5;
        let mid_uv = Point2::new(
            seg_start.x + (seg_end.x - seg_start.x) * mid,
            seg_start.y + (seg_end.y - seg_start.y) * mid,
        );
        if point_in_polygon(&polygon_uv, mid_uv, tol) {
            intervals.push((t0.clamp(0.0, 1.0), t1.clamp(0.0, 1.0)));
        }
    }

    if intervals.is_empty() {
        return result;
    }

    for (t0, t1) in intervals {
        let p0 = start + dir * t0;
        let p1 = start + dir * t1;
        push_unique_point_with_param(&mut result, p0, t0, tol);
        push_unique_point_with_param(&mut result, p1, t1, tol);
    }
    result
}

fn intersect_line_with_cylindrical_face(
    shell: &Shell,
    face_handle: FaceHandle,
    cylinder: &CylindricalSurface,
    line: &Line,
    tol: Tolerance,
) -> Vec<Point3> {
    let projection = match FaceProjection::from_face(shell, face_handle, tol) {
        Some(proj) => proj,
        None => return Vec::new(),
    };
    let tol_value = tol.distance;
    let start = line.start();
    let end = line.end();
    let dir = end - start;
    if dir.length_squared() <= tol_value * tol_value {
        return Vec::new();
    }

    let origin = cylinder.center_line_origin();
    let axis = cylinder.axis_direction();
    let base_plane = cylinder.base_plane();
    let u_axis = base_plane.u_axis();
    let v_axis = base_plane.v_axis();
    let radius = cylinder.radius();

    let start_rel = start - origin;
    let dx = dir.dot(u_axis);
    let dy = dir.dot(v_axis);
    let x0 = start_rel.dot(u_axis);
    let y0 = start_rel.dot(v_axis);

    let mut params = Vec::new();
    let a = dx * dx + dy * dy;
    let b = 2.0 * (x0 * dx + y0 * dy);
    let c = x0 * x0 + y0 * y0 - radius * radius;

    if a.abs() <= tol_value {
        if b.abs() <= tol_value {
            let dist_sq = x0 * x0 + y0 * y0;
            if (dist_sq - radius * radius).abs() <= tol_value * (radius.abs() + 1.0) {
                params.push(0.0);
                params.push(1.0);
            }
        } else {
            params.push(-c / b);
        }
    } else {
        let discriminant = b * b - 4.0 * a * c;
        if discriminant >= -tol_value {
            let sqrt_disc = if discriminant < 0.0 {
                0.0
            } else {
                discriminant.sqrt()
            };
            params.push((-b - sqrt_disc) / (2.0 * a));
            params.push((-b + sqrt_disc) / (2.0 * a));
        }
    }
    params.push(0.0);
    params.push(1.0);

    let mut result = Vec::new();
    for t in params {
        if t < -tol_value || t > 1.0 + tol_value {
            continue;
        }
        let t_clamped = t.clamp(0.0, 1.0);
        let point = start + dir * t_clamped;
        let rel = point - origin;
        let radial = rel - axis * rel.dot(axis);
        let radial_sq = radial.length_squared();
        if (radial_sq - radius * radius).abs() > tol_value * (radius.abs() + 1.0) {
            continue;
        }
        if let Some(uv) = project_point_to_cylinder(cylinder, point, tol_value) {
            if uv_inside_projection(&projection, uv, tol_value) {
                push_unique_point(&mut result, point, tol_value);
            }
        }
    }
    result
}

fn intersect_line_with_conical_face(
    shell: &Shell,
    face_handle: FaceHandle,
    cone: &ConicalSurface,
    line: &Line,
    tol: Tolerance,
) -> Vec<Point3> {
    let projection = match FaceProjection::from_face(shell, face_handle, tol) {
        Some(proj) => proj,
        None => return Vec::new(),
    };
    let tol_value = tol.distance;
    let start = line.start();
    let end = line.end();
    let dir = end - start;
    if dir.length_squared() <= tol_value * tol_value {
        return Vec::new();
    }

    let apex = cone.apex();
    let axis = cone.axis_direction();
    let tan_a = cone.semi_angle().tan();
    let tan_sq = tan_a * tan_a;

    let x0_vec = start - apex;
    let dx_vec = dir;
    let xa = x0_vec.dot(axis);
    let da = dx_vec.dot(axis);
    let xr = x0_vec - axis * xa;
    let dr = dx_vec - axis * da;

    let a = dr.length_squared() - tan_sq * da * da;
    let b = 2.0 * (xr.dot(dr) - tan_sq * xa * da);
    let c = xr.length_squared() - tan_sq * xa * xa;

    let mut params = Vec::new();
    if a.abs() <= tol_value {
        if b.abs() <= tol_value {
            if c.abs() <= tol_value {
                params.push(0.0);
                params.push(1.0);
            }
        } else {
            params.push(-c / b);
        }
    } else {
        let discriminant = b * b - 4.0 * a * c;
        if discriminant >= -tol_value {
            let sqrt_disc = if discriminant < 0.0 {
                0.0
            } else {
                discriminant.sqrt()
            };
            params.push((-b - sqrt_disc) / (2.0 * a));
            params.push((-b + sqrt_disc) / (2.0 * a));
        }
    }
    params.push(0.0);
    params.push(1.0);

    let mut result = Vec::new();
    for t in params {
        if t < -tol_value || t > 1.0 + tol_value {
            continue;
        }
        let t_clamped = t.clamp(0.0, 1.0);
        let point = start + dir * t_clamped;
        let vec = point - apex;
        let m = vec.dot(axis);
        if m < -tol_value {
            continue;
        }
        let radial = vec - axis * m;
        let residual = radial.length_squared() - tan_sq * m * m;
        if residual.abs() > tol_value * (m.abs() + 1.0) {
            continue;
        }
        if let Some(uv) = project_point_to_cone(cone, point, tol_value) {
            if uv_inside_projection(&projection, uv, tol_value) {
                push_unique_point(&mut result, point, tol_value);
            }
        }
    }
    result
}

fn segment_segment_intersections(
    seg_start: Point2,
    seg_end: Point2,
    edge_start: Point2,
    edge_end: Point2,
    tol: f64,
) -> Vec<f64> {
    let seg_dir = Point2::new(seg_end.x - seg_start.x, seg_end.y - seg_start.y);
    let edge_dir = Point2::new(edge_end.x - edge_start.x, edge_end.y - edge_start.y);
    let denom = seg_dir.x * edge_dir.y - seg_dir.y * edge_dir.x;
    let diff = Point2::new(edge_start.x - seg_start.x, edge_start.y - seg_start.y);

    if denom.abs() <= tol {
        // 共线处理：取重叠区间端点
        let cross = diff.x * seg_dir.y - diff.y * seg_dir.x;
        if cross.abs() > tol {
            return Vec::new();
        }
        let axis = if seg_dir.x.abs() >= seg_dir.y.abs() {
            (seg_start.x, seg_end.x, edge_start.x, edge_end.x)
        } else {
            (seg_start.y, seg_end.y, edge_start.y, edge_end.y)
        };
        let (s0, s1) = (axis.0.min(axis.1), axis.0.max(axis.1));
        let (e0, e1) = (axis.2.min(axis.3), axis.2.max(axis.3));
        let overlap_start = s0.max(e0);
        let overlap_end = s1.min(e1);
        if overlap_end < overlap_start - tol {
            return Vec::new();
        }
        let t_candidates = [overlap_start, overlap_end];
        let seg_length = (seg_dir.x.powi(2) + seg_dir.y.powi(2)).sqrt();
        if seg_length <= tol {
            return Vec::new();
        }
        let mut hits = Vec::new();
        for value in t_candidates.iter() {
            let t = if seg_dir.x.abs() >= seg_dir.y.abs() {
                if seg_dir.x.abs() <= tol {
                    continue;
                }
                (value - seg_start.x) / seg_dir.x
            } else {
                if seg_dir.y.abs() <= tol {
                    continue;
                }
                (value - seg_start.y) / seg_dir.y
            };
            if t >= -tol && t <= 1.0 + tol {
                hits.push(t);
            }
        }
        return hits;
    }

    let t = (diff.x * edge_dir.y - diff.y * edge_dir.x) / denom;
    let u = (diff.x * seg_dir.y - diff.y * seg_dir.x) / denom;
    if t >= -tol && t <= 1.0 + tol && u >= -tol && u <= 1.0 + tol {
        vec![t]
    } else {
        Vec::new()
    }
}

fn push_unique_point_with_param(
    points: &mut Vec<(Point3, f64)>,
    candidate: Point3,
    parameter: f64,
    tol: f64,
) {
    if points
        .iter()
        .any(|(p, _)| (*p - candidate).length_squared() <= tol * tol)
    {
        return;
    }
    points.push((candidate, parameter));
}

fn push_unique_point(points: &mut Vec<Point3>, candidate: Point3, tol: f64) {
    if points
        .iter()
        .any(|p| (*p - candidate).length_squared() <= tol * tol)
    {
        return;
    }
    points.push(candidate);
}

fn uv_inside_projection(projection: &FaceProjection, uv: Point2, tol: f64) -> bool {
    let eval_tol = tol.max(1e-7);
    let angles = [uv.x, uv.x + TAU, uv.x - TAU];
    for angle in angles {
        let test_uv = Point2::new(angle, uv.y);
        let mut inside_outer = false;
        let mut inside_hole = false;
        for loop_data in &projection.loops {
            if point_on_polygon_edges(&loop_data.points, test_uv, eval_tol) {
                if loop_data.is_hole {
                    inside_hole = true;
                    break;
                } else {
                    inside_outer = true;
                    continue;
                }
            }
            if point_in_polygon(&loop_data.points, test_uv, eval_tol) {
                if loop_data.is_hole {
                    inside_hole = true;
                    break;
                } else {
                    inside_outer = true;
                }
            }
        }
        if inside_outer && !inside_hole {
            return true;
        }
    }
    false
}

fn collect_edge_face_intersections(
    shell_a: &Shell,
    face_a: FaceHandle,
    shell_b: &Shell,
    face_b: FaceHandle,
    tol: Tolerance,
) -> Vec<Point3> {
    let tol_value = tol.distance;
    let loops = shell_a.face_loops_indices(face_a, tol_value);
    let mut points = Vec::new();

    let mut process_loop = |indices: &[usize]| {
        if indices.len() < 2 {
            return;
        }
        for i in 0..indices.len() {
            let start_idx = indices[i];
            let end_idx = indices[(i + 1) % indices.len()];
            if start_idx == end_idx {
                continue;
            }
            let start = shell_a.vertex_position(VertexHandle(start_idx));
            let end = shell_a.vertex_position(VertexHandle(end_idx));
            if (start - end).length_squared() <= tol_value * tol_value {
                continue;
            }
            let edge_line = Line::new(start, end);
            let hits = intersect_line_with_face(shell_b, face_b, &edge_line, tol);
            for hit in hits {
                push_unique_point(&mut points, hit, tol_value);
            }
        }
    };

    for indices in loops.outlines.iter() {
        process_loop(indices);
    }
    for indices in loops.holes.iter() {
        process_loop(indices);
    }
    points
}

fn point_on_polygon_edges(polygon: &[Point2], point: Point2, tol: f64) -> bool {
    if polygon.is_empty() {
        return false;
    }
    let mut prev = *polygon.last().unwrap();
    for &curr in polygon {
        if point_on_segment(prev, curr, point, tol) {
            return true;
        }
        prev = curr;
    }
    false
}

fn point_on_segment(start: Point2, end: Point2, point: Point2, tol: f64) -> bool {
    let seg = Point2::new(end.x - start.x, end.y - start.y);
    let seg_len_sq = seg.x * seg.x + seg.y * seg.y;
    if seg_len_sq <= tol * tol {
        let dx = point.x - start.x;
        let dy = point.y - start.y;
        return dx * dx + dy * dy <= tol * tol;
    }
    let t = ((point.x - start.x) * seg.x + (point.y - start.y) * seg.y) / seg_len_sq;
    if t < -tol || t > 1.0 + tol {
        return false;
    }
    let clamped = t.clamp(0.0, 1.0);
    let closest = Point2::new(start.x + seg.x * clamped, start.y + seg.y * clamped);
    let dx = point.x - closest.x;
    let dy = point.y - closest.y;
    dx * dx + dy * dy <= tol * tol
}

fn segments_from_points(points: &[Point3], tol: f64) -> Vec<(Point3, Point3)> {
    if points.len() < 2 {
        return Vec::new();
    }
    let (origin, direction) = match principal_direction(points, tol) {
        Some(value) => value,
        None => return Vec::new(),
    };

    let mut projected: Vec<(f64, Point3)> = points
        .iter()
        .map(|p| (((*p - origin).dot(direction)), *p))
        .collect();
    projected.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));

    let mut cleaned: Vec<(f64, Point3)> = Vec::new();
    let tol_sq = tol * tol;
    for (t, point) in projected {
        if let Some((prev_t, prev_point)) = cleaned.last() {
            if (t - *prev_t).abs() <= tol && (*prev_point - point).length_squared() <= tol_sq {
                continue;
            }
        }
        cleaned.push((t, point));
    }

    if cleaned.len() < 2 {
        return Vec::new();
    }

    let gap_tol = (tol * 10.0).max(tol);
    let mut groups: Vec<Vec<(f64, Point3)>> = Vec::new();
    let mut current = Vec::new();
    let mut prev_t: Option<f64> = None;
    for (t, point) in cleaned {
        if let Some(prev) = prev_t {
            if (t - prev).abs() > gap_tol {
                if !current.is_empty() {
                    groups.push(current);
                    current = Vec::new();
                }
            }
        }
        current.push((t, point));
        prev_t = Some(t);
    }
    if !current.is_empty() {
        groups.push(current);
    }

    let mut segments = Vec::new();
    for mut group in groups {
        if group.len() < 2 {
            continue;
        }
        if group.len() % 2 != 0 {
            group.pop();
        }
        for pair in group.chunks(2) {
            if pair.len() != 2 {
                continue;
            }
            if (pair[1].0 - pair[0].0).abs() <= tol {
                continue;
            }
            segments.push((pair[0].1, pair[1].1));
        }
    }
    segments
}

fn principal_direction(points: &[Point3], tol: f64) -> Option<(Point3, Vector3)> {
    if points.len() < 2 {
        return None;
    }
    let origin = points[0];
    let mut farthest = origin;
    let mut max_dist = 0.0;
    for &point in points.iter().skip(1) {
        let diff = point - origin;
        let dist = diff.length_squared();
        if dist > max_dist {
            max_dist = dist;
            farthest = point;
        }
    }
    if max_dist <= tol * tol {
        return None;
    }
    let dir = (farthest - origin).normalize();
    if dir.length_squared() <= tol * tol {
        None
    } else {
        Some((origin, dir))
    }
}

fn segments_to_loops(segments: &[(Point3, Point3)], tol: f64) -> Vec<Vec<Point3>> {
    if segments.is_empty() {
        return Vec::new();
    }
    let tol_sq = tol * tol;
    let mut nodes: Vec<Point3> = Vec::new();
    let mut find_or_insert = |point: Point3| {
        for (idx, existing) in nodes.iter().enumerate() {
            if (*existing - point).length_squared() <= tol_sq {
                return idx;
            }
        }
        nodes.push(point);
        nodes.len() - 1
    };

    #[derive(Clone)]
    struct Edge {
        a: usize,
        b: usize,
        used: bool,
    }

    let mut edges: Vec<Edge> = Vec::with_capacity(segments.len());
    let mut adjacency: Vec<Vec<usize>> = Vec::new();

    for &(p0, p1) in segments {
        let a_idx = find_or_insert(p0);
        let b_idx = find_or_insert(p1);
        if a_idx == b_idx {
            continue;
        }
        let edge_idx = edges.len();
        edges.push(Edge {
            a: a_idx,
            b: b_idx,
            used: false,
        });
        if adjacency.len() <= a_idx {
            adjacency.resize_with(a_idx + 1, Vec::new);
        }
        if adjacency.len() <= b_idx {
            adjacency.resize_with(b_idx + 1, Vec::new);
        }
        adjacency[a_idx].push(edge_idx);
        adjacency[b_idx].push(edge_idx);
    }

    let mut loops = Vec::new();
    for edge_index in 0..edges.len() {
        if edges[edge_index].used {
            continue;
        }
        let mut loop_points = Vec::new();
        let start_edge = edge_index;
        let start_node = edges[start_edge].a;
        let mut current_node = edges[start_edge].b;
        edges[start_edge].used = true;
        loop_points.push(nodes[start_node]);
        loop_points.push(nodes[current_node]);

        loop {
            let mut next_edge = None;
            for &candidate in &adjacency[current_node] {
                if edges[candidate].used {
                    continue;
                }
                let edge = &edges[candidate];
                let other_node = if edge.a == current_node {
                    edge.b
                } else {
                    edge.a
                };
                if loop_points.len() > 1 {
                    let prev_point = loop_points[loop_points.len() - 2];
                    let current_point = loop_points[loop_points.len() - 1];
                    let prospective = nodes[other_node];
                    let v1 = (current_point - prev_point).normalize();
                    let v2 = (prospective - current_point).normalize();
                    if v1.length_squared() > 0.0
                        && v2.length_squared() > 0.0
                        && (v1 - v2).length_squared() <= tol_sq
                    {
                        // Prefer continuing roughly straight when possible
                        next_edge = Some(candidate);
                        break;
                    }
                }
                next_edge.get_or_insert(candidate);
            }

            let selected = match next_edge {
                Some(idx) => idx,
                None => break,
            };
            edges[selected].used = true;
            let edge = edges[selected].clone();
            let next_node = if edge.a == current_node {
                edge.b
            } else {
                edge.a
            };
            loop_points.push(nodes[next_node]);
            current_node = next_node;
            if current_node == start_node {
                break;
            }
        }

        if current_node == start_node && loop_points.len() > 3 {
            if (loop_points.first().unwrap() - loop_points.last().unwrap()).length_squared()
                > tol_sq
            {
                loop_points.push(loop_points[0]);
            }
            loops.push(loop_points);
        }
    }
    loops
}

fn point_on_segment_3d(point: Point3, start: Point3, end: Point3, tol: f64) -> bool {
    let seg = end - start;
    let seg_len_sq = seg.length_squared();
    if seg_len_sq <= tol * tol {
        return (point - start).length_squared() <= tol * tol;
    }
    let proj = (point - start).dot(seg) / seg_len_sq;
    if proj < -tol || proj > 1.0 + tol {
        return false;
    }
    let closest = start + seg * proj.max(0.0).min(1.0);
    (point - closest).length_squared() <= tol * tol
}

fn face_has_vertex_at(
    shell: &Shell,
    face: FaceHandle,
    point: Point3,
    tol: Tolerance,
) -> Option<VertexHandle> {
    for he in shell.face_loop(face) {
        let vertex = shell.half_edge(he).origin();
        if tol.is_equal_points(shell.vertex_position(vertex), point) {
            return Some(vertex);
        }
    }
    None
}

fn split_face_edge_at_point(
    shell: &mut Shell,
    face: FaceHandle,
    position: Point3,
    tol: Tolerance,
) -> Option<VertexHandle> {
    if let Some(existing) = face_has_vertex_at(shell, face, position, tol) {
        return Some(existing);
    }
    let handles = shell.face_loop(face);
    for he_handle in handles {
        let start = shell.vertex_position(shell.half_edge(he_handle).origin());
        let next_handle = shell.half_edge(he_handle).next();
        let end = shell.vertex_position(shell.half_edge(next_handle).origin());
        if point_on_segment_3d(position, start, end, tol.distance) {
            if let Ok((vertex, _, _)) = shell.split_half_edge(he_handle, position, tol) {
                return Some(vertex);
            }
        }
    }
    None
}

fn split_face_edges_at_segments(
    shell: &mut Shell,
    face: FaceHandle,
    segments: &[(Point3, Point3)],
    tol: f64,
) -> Vec<FaceIntersectionLoop> {
    let tolerance = Tolerance::with_values(tol, tol);
    let mut loops = Vec::new();
    for &(start, end) in segments {
        let start_vertex = split_face_edge_at_point(shell, face, start, tolerance);
        let end_vertex = split_face_edge_at_point(shell, face, end, tolerance);
        let mut pts = Vec::new();
        if let Some(v) = start_vertex {
            pts.push(shell.vertex_position(v));
        } else {
            pts.push(start);
        }
        if let Some(v) = end_vertex {
            pts.push(shell.vertex_position(v));
        } else {
            pts.push(end);
        }
        if (pts.first().unwrap() - pts.last().unwrap()).length() > tol {
            pts.push(pts[0]);
        }
        loops.push(FaceIntersectionLoop {
            points: pts,
            is_hole: false,
        });
    }
    loops
}

fn build_face_loops_from_segments(
    segments: &[(Point3, Point3)],
    tol: f64,
) -> Vec<FaceIntersectionLoop> {
    let tol_sq = tol * tol;
    segments_to_loops(segments, tol)
        .into_iter()
        .filter_map(|loop_points| {
            if loop_points.len() < 3 {
                return None;
            }
            let mut deduped: Vec<Point3> = Vec::with_capacity(loop_points.len());
            for point in loop_points {
                let should_push = match deduped.last() {
                    Some(last) => (point - *last).length_squared() > tol_sq,
                    None => true,
                };
                if should_push {
                    deduped.push(point);
                }
            }
            while deduped.len() > 1 {
                if let (Some(first), Some(last)) = (deduped.first(), deduped.last()) {
                    if (first - last).length_squared() <= tol_sq {
                        deduped.pop();
                        continue;
                    }
                }
                break;
            }
            if deduped.len() < 3 {
                return None;
            }
            let first = *deduped.first().unwrap();
            if (deduped.last().unwrap() - first).length_squared() > tol_sq {
                deduped.push(first);
            } else {
                *deduped.last_mut().unwrap() = first;
            }
            Some(FaceIntersectionLoop {
                points: deduped,
                is_hole: false,
            })
        })
        .collect()
}

fn project_point_to_surface_uv(
    surface: &FaceSurface,
    point: Point3,
    tol: f64,
    hint: Option<Point2>,
) -> Option<Point2> {
    match surface {
        FaceSurface::Plane(plane) => Some(plane.to_local(point)),
        FaceSurface::Cylindrical(cylinder) => project_point_to_cylinder(cylinder, point, tol),
        FaceSurface::Conical(cone) => project_point_to_cone(cone, point, tol),
        FaceSurface::Bspline(surface) => project_point_to_bspline(surface, point, tol, hint),
    }
}

fn loops_equal(loop_a: &[Point2], loop_b: &[Point2], tol: f64) -> bool {
    if loop_a.len() != loop_b.len() {
        return false;
    }
    let tol_sq = tol * tol;
    for (a, b) in loop_a.iter().zip(loop_b.iter()) {
        if (*a - *b).length_squared() > tol_sq {
            return false;
        }
    }
    true
}

fn classify_loops_for_face(
    loops3d: &[Vec<Point3>],
    shell: &Shell,
    face: FaceHandle,
    tol: Tolerance,
) -> Option<Vec<FaceIntersectionLoop>> {
    if loops3d.is_empty() {
        return None;
    }
    let surface = shell.face(face).surface();
    let tol_value = tol.distance;
    let mut uv_pairs: Vec<(Vec<Point2>, Vec<Point3>)> = Vec::new();
    for loop3d in loops3d {
        if loop3d.len() < 3 {
            continue;
        }
        let mut uv_loop = Vec::with_capacity(loop3d.len());
        let mut world_loop = Vec::new();
        let mut prev_hint = None;
        for point in loop3d {
            let uv = project_point_to_surface_uv(surface, *point, tol_value, prev_hint)
                .or_else(|| project_point_to_surface_uv(surface, *point, tol_value, None));
            if let Some(uv_val) = uv {
                prev_hint = Some(uv_val);
                uv_loop.push(uv_val);
                world_loop.push(*point);
            }
        }
        if uv_loop.len() < 3 {
            continue;
        }
        if (world_loop.first().unwrap() - world_loop.last().unwrap()).length() <= tol_value {
            world_loop.pop();
            uv_loop.pop();
        }
        uv_pairs.push((uv_loop, world_loop));
    }
    if uv_pairs.is_empty() {
        return None;
    }

    let classified = classify_uv_loops(
        uv_pairs.iter().map(|(uv, _)| uv.clone()).collect(),
        tol_value,
    );
    if classified.is_empty() {
        return None;
    }
    let mut result = Vec::new();
    for (uv_loop, is_hole) in classified {
        if let Some((_, world_loop)) = uv_pairs
            .iter()
            .find(|(orig_uv, _)| loops_equal(&uv_loop, orig_uv, tol_value))
        {
            if world_loop.len() < 3 {
                continue;
            }
            let mut pts = world_loop.clone();
            if (pts.first().unwrap() - pts.last().unwrap()).length() > tol_value {
                pts.push(*pts.first().unwrap());
            }
            result.push(FaceIntersectionLoop {
                points: pts,
                is_hole,
            });
        }
    }
    if result.is_empty() {
        None
    } else {
        Some(result)
    }
}

fn convert_intersection_loops_to_uv(
    surface: &FaceSurface,
    loops3d: &[FaceIntersectionLoop],
    tol: f64,
) -> Vec<FaceLoop2D> {
    let mut result = Vec::new();
    for loop3d in loops3d {
        if loop3d.points.len() < 3 {
            continue;
        }
        let mut uv_loop = Vec::with_capacity(loop3d.points.len());
        let mut hint = None;
        for point in &loop3d.points {
            let uv = project_point_to_surface_uv(surface, *point, tol, hint)
                .or_else(|| project_point_to_surface_uv(surface, *point, tol, None));
            if let Some(uv_val) = uv {
                hint = Some(uv_val);
                uv_loop.push(uv_val);
            }
        }
        if uv_loop.len() < 3 {
            continue;
        }
        if (uv_loop.first().unwrap() - uv_loop.last().unwrap()).length() <= tol {
            uv_loop.pop();
        }
        dedup_uv_loop(&mut uv_loop, tol);
        simplify_collinear(&mut uv_loop, tol);
        if uv_loop.len() < 3 {
            continue;
        }
        result.push(FaceLoop2D {
            points: uv_loop,
            is_hole: loop3d.is_hole,
        });
    }
    result
}

fn project_point_to_bspline(
    surface: &BsplineSurface,
    point: Point3,
    tol: f64,
    hint: Option<Point2>,
) -> Option<Point2> {
    project_point_to_param_surface(surface, point, tol, hint, 6)
}

fn project_point_to_param_surface(
    surface: &dyn ParametricSurface,
    point: Point3,
    tol: f64,
    hint: Option<Point2>,
    samples: usize,
) -> Option<Point2> {
    let u_range = surface.u_range();
    let v_range = surface.v_range();
    if let Some(guess) = hint {
        if let Some(uv) = newton_project_parametric(surface, point, guess, tol, 16) {
            return Some(uv);
        }
    }
    let mid_guess = Point2::new(
        (u_range.min + u_range.max) * 0.5,
        (v_range.min + v_range.max) * 0.5,
    );
    if let Some(uv) = newton_project_parametric(surface, point, mid_guess, tol, 20) {
        return Some(uv);
    }
    let samples = samples.max(2);
    let mut best: Option<(f64, Point2)> = None;
    for i in 0..=samples {
        let u = u_range.min + (u_range.max - u_range.min) * (i as f64 / samples as f64);
        for j in 0..=samples {
            let v = v_range.min + (v_range.max - v_range.min) * (j as f64 / samples as f64);
            let uv = Point2::new(u, v);
            let eval = surface.evaluate(uv);
            let dist = (eval - point).length_squared();
            if !dist.is_finite() {
                continue;
            }
            if let Some((best_dist, _)) = &best {
                if dist < *best_dist {
                    best = Some((dist, uv));
                }
            } else {
                best = Some((dist, uv));
            }
        }
    }
    if let Some((_, guess)) = best {
        newton_project_parametric(surface, point, guess, tol, 30)
    } else {
        None
    }
}

fn newton_project_parametric(
    surface: &dyn ParametricSurface,
    point: Point3,
    mut uv: Point2,
    tol: f64,
    max_iter: usize,
) -> Option<Point2> {
    let tol_sq = tol * tol;
    let u_range = surface.u_range();
    let v_range = surface.v_range();
    let mut prev_res_sq = f64::INFINITY;
    for _ in 0..max_iter {
        let s = surface.evaluate(uv);
        let residual = s - point;
        let res_sq = residual.length_squared();
        if res_sq <= tol_sq {
            return Some(uv);
        }
        let derivs = surface.derivatives(uv);
        let du = derivs.du;
        let dv = derivs.dv;
        let a11 = du.dot(du);
        let a12 = du.dot(dv);
        let a22 = dv.dot(dv);
        if a11.abs() <= 1e-18 || a22.abs() <= 1e-18 {
            return None;
        }
        let det = a11 * a22 - a12 * a12;
        if det.abs() <= 1e-18 {
            return None;
        }
        let b1 = du.dot(residual);
        let b2 = dv.dot(residual);
        let delta_u = (a12 * b2 - a22 * b1) / det;
        let delta_v = (a12 * b1 - a11 * b2) / det;
        if !delta_u.is_finite() || !delta_v.is_finite() {
            return None;
        }
        let mut scale = 1.0;
        let mut accepted = None;
        while scale > 1e-3 {
            let cand_u = (uv.x - delta_u * scale).clamp(u_range.min, u_range.max);
            let cand_v = (uv.y - delta_v * scale).clamp(v_range.min, v_range.max);
            let cand_point = surface.evaluate(Point2::new(cand_u, cand_v));
            let cand_res_sq = (cand_point - point).length_squared();
            if cand_res_sq < res_sq || (res_sq - cand_res_sq).abs() <= tol_sq * 1e-6 {
                accepted = Some((cand_u, cand_v, cand_res_sq));
                break;
            }
            scale *= 0.5;
        }
        let (new_u, new_v, new_res_sq) = match accepted {
            Some(val) => val,
            None => return None,
        };
        uv.x = new_u;
        uv.y = new_v;
        if new_res_sq <= tol_sq {
            return Some(uv);
        }
        if prev_res_sq.is_finite() && (prev_res_sq - new_res_sq).abs() <= tol_sq * 1e-6 {
            break;
        }
        prev_res_sq = new_res_sq;
    }
    None
}

fn intersect_line_segment(
    line_point: Point2,
    line_dir: Point2,
    seg_start: Point2,
    seg_end: Point2,
    tol: f64,
) -> Option<f64> {
    let seg_dir = Point2::new(seg_end.x - seg_start.x, seg_end.y - seg_start.y);
    let det = line_dir.x * (-seg_dir.y) - line_dir.y * (-seg_dir.x);
    if det.abs() <= tol {
        return None;
    }
    let rhs = Point2::new(seg_start.x - line_point.x, seg_start.y - line_point.y);
    let t = (rhs.x * (-seg_dir.y) - rhs.y * (-seg_dir.x)) / det;
    let u = (line_dir.x * rhs.y - line_dir.y * rhs.x) / det;
    if u >= -tol && u <= 1.0 + tol {
        Some(t)
    } else {
        None
    }
}

fn point_in_polygon(polygon: &[Point2], point: Point2, tol: f64) -> bool {
    let mut winding = 0i32;
    let mut prev = polygon.last().cloned().unwrap();
    for curr in polygon {
        let is_up = curr.y > prev.y;
        let edge_cross =
            (curr.y - prev.y) * (point.x - prev.x) - (curr.x - prev.x) * (point.y - prev.y);
        let is_crossing = ((prev.y <= point.y + tol) && (curr.y > point.y + tol))
            || ((prev.y > point.y + tol) && (curr.y <= point.y + tol));
        if is_crossing {
            let x_intersect = prev.x + (point.y - prev.y) * (curr.x - prev.x) / (curr.y - prev.y);
            if x_intersect > point.x - tol {
                winding += if is_up { 1 } else { -1 };
            }
        } else if edge_cross.abs() <= tol
            && (point.x >= prev.x.min(curr.x) - tol
                && point.x <= prev.x.max(curr.x) + tol
                && point.y >= prev.y.min(curr.y) - tol
                && point.y <= prev.y.max(curr.y) + tol)
        {
            return true;
        }
        prev = *curr;
    }
    winding != 0
}

fn intersect_intervals(a: &[(f64, f64)], b: &[(f64, f64)], tol: f64) -> Vec<(f64, f64)> {
    let mut result = Vec::new();
    for &(a_start, a_end) in a {
        for &(b_start, b_end) in b {
            let start = a_start.max(b_start);
            let end = a_end.min(b_end);
            if end - start > tol {
                result.push((start, end));
            }
        }
    }
    result
}

/// 面的 UV 环。
#[derive(Debug, Clone)]
pub struct FaceLoop2D {
    /// 环上的 UV 顶点（首尾不重复，按顺序排列）。
    pub points: Vec<Point2>,
    /// 是否为孔洞（true 表示孔洞，false 表示外轮廓）。
    pub is_hole: bool,
}

/// 面在平面坐标系下的投影信息。
#[derive(Debug, Clone)]
pub struct FaceProjection {
    /// 面的支撑曲面。
    pub surface: FaceSurface,
    /// 面的所有环，包含外轮廓与孔洞。
    pub loops: Vec<FaceLoop2D>,
}

/// 交线环（带孔洞标记）。
#[derive(Debug, Clone)]
pub struct FaceIntersectionLoop {
    /// 三维点序列，建议首尾重合。
    pub points: Vec<Point3>,
    /// `true` 表示孔洞，`false` 表示外轮廓。
    pub is_hole: bool,
}

/// 面裁剪模式，决定交线环如何影响原面区域。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FaceClipMode {
    /// 保留原始面，忽略交线。
    KeepOriginal,
    /// 使用交线结果完全替换原面。
    ReplaceWithIntersections,
    /// 合并原面与交线结果（默认）。
    Merge,
}

/// 平面面片之间的交线结果。
#[derive(Debug, Clone)]
pub struct FaceIntersectionPair {
    /// `shell_a` 中的面句柄。
    pub face_a: FaceHandle,
    /// `shell_b` 中的面句柄。
    pub face_b: FaceHandle,
    /// 交线详情（含线段、环及投影）。
    pub detail: FaceIntersectionDetail,
}

/// 单个面的裁剪记录。
#[derive(Debug, Clone)]
pub struct FaceSplitRecord {
    /// 原壳体中的面句柄。
    pub face: FaceHandle,
    /// 该面上的交线环集合。
    pub loops: Vec<FaceIntersectionLoop>,
    /// 可选：带交线环的面投影，可用于生成 UV/3D 环。
    pub projection: Option<FaceProjection>,
    /// 原始交线段（可供重新拆分面用）。
    pub segments: Vec<(Point3, Point3)>,
}

impl FaceSplitRecord {
    /// 由交线详情构建裁剪记录。
    pub fn from_detail(face: FaceHandle, detail: &FaceIntersectionDetail, on_first: bool) -> Self {
        let loops = if on_first {
            detail.loops_on_face_a.clone()
        } else {
            detail.loops_on_face_b.clone()
        };
        let projection = if on_first {
            detail.projection_face_a.clone()
        } else {
            detail.projection_face_b.clone()
        };
        let segments = if on_first {
            detail.segments.clone()
        } else {
            detail.segments.clone()
        };
        FaceSplitRecord {
            face,
            loops,
            projection,
            segments,
        }
    }
}

/// 面面交线详尽信息，包括交线段与两个面上的环分类。
#[derive(Debug, Clone)]
pub struct FaceIntersectionDetail {
    /// 3D 交线段集合。
    pub segments: Vec<(Point3, Point3)>,
    /// 相对于第一个面的环集合。
    pub loops_on_face_a: Vec<FaceIntersectionLoop>,
    /// 相对于第二个面的环集合。
    pub loops_on_face_b: Vec<FaceIntersectionLoop>,
    /// 包含交线环的面投影 (face_a)。
    pub projection_face_a: Option<FaceProjection>,
    /// 包含交线环的面投影 (face_b)。
    pub projection_face_b: Option<FaceProjection>,
}

impl FaceIntersectionDetail {
    /// 返回交换两面角色后的交线详情（face_a/b 及相应投影互换）。
    pub fn swapped(&self) -> Self {
        FaceIntersectionDetail {
            segments: self.segments.clone(),
            loops_on_face_a: self.loops_on_face_b.clone(),
            loops_on_face_b: self.loops_on_face_a.clone(),
            projection_face_a: self.projection_face_b.clone(),
            projection_face_b: self.projection_face_a.clone(),
        }
    }
}

impl FaceProjection {
    /// 从面生成 UV 投影。
    pub fn from_face(shell: &Shell, face: FaceHandle, tol: Tolerance) -> Option<Self> {
        let face_ref = shell.face(face);
        match face_ref.surface() {
            FaceSurface::Plane(plane) => {
                let loops = shell.face_loops_indices(face, tol.distance);
                if loops.outlines.is_empty() {
                    return None;
                }
                let plane = *plane;
                let mut all_loops = Vec::new();
                for indices in &loops.outlines {
                    if let Some(points) = project_loop(shell, &plane, indices, tol.distance) {
                        all_loops.push(FaceLoop2D {
                            points,
                            is_hole: false,
                        });
                    }
                }
                for indices in &loops.holes {
                    if let Some(mut points) = project_loop(shell, &plane, indices, tol.distance) {
                        points.reverse();
                        all_loops.push(FaceLoop2D {
                            points,
                            is_hole: true,
                        });
                    }
                }
                Some(Self {
                    surface: FaceSurface::Plane(plane),
                    loops: all_loops,
                })
            }
            FaceSurface::Bspline(surface) => {
                let loops = shell.face_loops_indices(face, tol.distance);
                let fallback_plane = plane_from_face_loops(shell, &loops, tol.distance);
                let mut uv_loops = Vec::new();
                let mut push_loop = |indices: &[usize], is_hole: bool| {
                    if let Some(mut points) = project_loop_parametric(
                        shell,
                        &FaceSurface::Bspline(surface.clone()),
                        indices,
                        tol.distance,
                    ) {
                        if is_hole {
                            points.reverse();
                        }
                        uv_loops.push(FaceLoop2D { points, is_hole });
                        return;
                    }
                    if let Some(plane) = &fallback_plane {
                        if let Some(mut points) = project_loop(shell, plane, indices, tol.distance)
                        {
                            if is_hole {
                                points.reverse();
                            }
                            uv_loops.push(FaceLoop2D { points, is_hole });
                        }
                    }
                };
                for indices in &loops.outlines {
                    push_loop(indices, false);
                }
                for indices in &loops.holes {
                    push_loop(indices, true);
                }
                if uv_loops.is_empty() {
                    None
                } else {
                    Some(Self {
                        surface: FaceSurface::Bspline(surface.clone()),
                        loops: uv_loops,
                    })
                }
            }
            FaceSurface::Cylindrical(cylinder) => {
                let vertex_loops = collect_face_vertex_loops(shell, face);
                if vertex_loops.is_empty() {
                    return None;
                }
                let mut all_loops = Vec::new();
                let mut reference_sign: Option<bool> = None;
                for indices in vertex_loops {
                    if let Some(points) =
                        project_loop_to_cylinder(shell, cylinder, &indices, tol.distance)
                    {
                        let area = polygon_area_2d(&points);
                        if area.abs() <= tol.distance * tol.distance {
                            continue;
                        }
                        let sign = area.is_sign_positive();
                        if reference_sign.is_none() {
                            reference_sign = Some(sign);
                        }
                        let mut pts = points;
                        let is_hole = reference_sign
                            .map(|ref_sign| sign != ref_sign)
                            .unwrap_or(false);
                        if is_hole {
                            pts.reverse();
                        }
                        all_loops.push(FaceLoop2D {
                            points: pts,
                            is_hole,
                        });
                    }
                }
                if all_loops.is_empty() {
                    None
                } else {
                    Some(Self {
                        surface: FaceSurface::Cylindrical(*cylinder),
                        loops: all_loops,
                    })
                }
            }
            FaceSurface::Conical(cone) => {
                let vertex_loops = collect_face_vertex_loops(shell, face);
                if vertex_loops.is_empty() {
                    return None;
                }
                let mut all_loops = Vec::new();
                let mut reference_sign: Option<bool> = None;
                for indices in vertex_loops {
                    if let Some(points) = project_loop_to_cone(shell, cone, &indices, tol.distance)
                    {
                        let area = polygon_area_2d(&points);
                        if area.abs() <= tol.distance * tol.distance {
                            continue;
                        }
                        let sign = area.is_sign_positive();
                        if reference_sign.is_none() {
                            reference_sign = Some(sign);
                        }
                        let mut pts = points;
                        let is_hole = reference_sign
                            .map(|ref_sign| sign != ref_sign)
                            .unwrap_or(false);
                        if is_hole {
                            pts.reverse();
                        }
                        all_loops.push(FaceLoop2D {
                            points: pts,
                            is_hole,
                        });
                    }
                }
                if all_loops.is_empty() {
                    None
                } else {
                    Some(Self {
                        surface: FaceSurface::Conical(*cone),
                        loops: all_loops,
                    })
                }
            }
        }
    }

    /// 将 UV 坐标转换为三维点。
    pub fn to_world(&self, uv: Point2) -> Point3 {
        match &self.surface {
            FaceSurface::Plane(plane) => plane.to_world(uv),
            FaceSurface::Bspline(surface) => surface.evaluate(uv),
            FaceSurface::Cylindrical(surface) => surface.evaluate(uv),
            FaceSurface::Conical(surface) => surface.evaluate(uv),
        }
    }

    /// 将一条 UV 多边形环转换为三维顶点。
    pub fn to_world_loop(&self, loop_points: &[Point2]) -> Vec<Point3> {
        loop_points.iter().map(|uv| self.to_world(*uv)).collect()
    }

    /// 将交线环（3D 点序列）映射为当前面参数域并附加到内部 loops 列表。
    pub fn add_intersection_loops(&mut self, loops3d: &[FaceIntersectionLoop], tol: f64) {
        let uv_loops = convert_intersection_loops_to_uv(&self.surface, loops3d, tol);
        self.loops.extend(uv_loops);
    }

    /// 根据交线环裁剪当前面并返回新的 UV 环集合。
    pub fn clip_with_intersections(
        &self,
        loops3d: &[FaceIntersectionLoop],
        mode: FaceClipMode,
        tol: f64,
    ) -> Option<Vec<FaceLoop2D>> {
        match mode {
            FaceClipMode::KeepOriginal => return Some(self.loops.clone()),
            FaceClipMode::ReplaceWithIntersections => {
                let uv_loops = convert_intersection_loops_to_uv(&self.surface, loops3d, tol);
                return if uv_loops.is_empty() {
                    None
                } else {
                    Some(uv_loops)
                };
            }
            FaceClipMode::Merge => {}
        }
        if loops3d.is_empty() {
            return Some(self.loops.clone());
        }
        let mut projection = self.clone();
        projection.add_intersection_loops(loops3d, tol);
        let classified = classify_uv_loops(
            projection.loops.iter().map(|l| l.points.clone()).collect(),
            tol,
        );
        if classified.is_empty() {
            return None;
        }
        let mut result = Vec::new();
        for (points, is_hole) in classified {
            result.push(FaceLoop2D { points, is_hole });
        }
        Some(result)
    }

    /// 将 UV 环转换为 3D 外轮廓/孔洞点序列。
    pub fn build_world_loops(&self, loops: &[FaceLoop2D]) -> Vec<(Vec<Point3>, bool)> {
        let mut world_loops = Vec::with_capacity(loops.len());
        for l in loops {
            let mut pts = self.to_world_loop(&l.points);
            if pts.len() >= 3 {
                if (pts.first().unwrap() - pts.last().unwrap()).length() > 1e-9 {
                    pts.push(*pts.first().unwrap());
                }
                world_loops.push((pts, l.is_hole));
            }
        }
        world_loops
    }

    /// 综合裁剪流程：返回裁剪后 3D 环集合。
    pub fn clipped_world_loops(
        &self,
        loops3d: &[FaceIntersectionLoop],
        mode: FaceClipMode,
        tol: f64,
    ) -> Option<Vec<(Vec<Point3>, bool)>> {
        let clipped = self.clip_with_intersections(loops3d, mode, tol)?;
        let world = self.build_world_loops(&clipped);
        if world.is_empty() {
            None
        } else {
            Some(world)
        }
    }
}

/// 根据世界坐标环在壳体上重建平面面片，返回新建的面句柄集合。
pub fn create_plane_faces_from_loops(
    shell: &mut Shell,
    plane: PlaneSurface,
    loops: &[(Vec<Point3>, bool)],
    tol: f64,
    existing_vertices: Option<&[(Point3, VertexHandle)]>,
) -> Result<Vec<FaceHandle>, KernelError> {
    let mut faces = Vec::new();
    let mut current_outer: Option<Vec<VertexHandle>> = None;
    let mut current_holes: Vec<Vec<VertexHandle>> = Vec::new();
    let mut outer_signatures = HashSet::new();
    let mut hole_signatures = HashSet::new();
    let mut vertex_handles: Vec<(Point3, VertexHandle)> = existing_vertices
        .map(|entries| entries.to_vec())
        .unwrap_or_default();

    let mut get_handle = |pt: Point3, shell: &mut Shell| {
        for (existing_pt, handle) in &vertex_handles {
            if (*existing_pt - pt).length_squared() <= tol * tol {
                return *handle;
            }
        }
        let handle = shell.add_vertex(pt);
        vertex_handles.push((pt, handle));
        handle
    };

    for (points, is_hole) in loops {
        if points.len() < 4 {
            continue;
        }
        let signature = loop_signature(points, tol);
        let mut handles = Vec::new();
        for pt in points.iter().take(points.len() - 1) {
            let handle = get_handle(*pt, shell);
            handles.push(handle);
        }
        if handles.len() < 3 {
            continue;
        }
        if *is_hole {
            if !hole_signatures.insert(signature) {
                continue;
            }
            current_holes.push(handles);
        } else {
            if !outer_signatures.insert(signature) {
                continue;
            }
            if let Some(outer) = current_outer.take() {
                let face = shell.add_face_with_loops(&outer, &current_holes, plane)?;
                faces.push(face);
                current_holes = Vec::new();
            }
            current_outer = Some(handles);
        }
    }

    if let Some(outer) = current_outer.take() {
        let face = shell.add_face_with_loops(&outer, &current_holes, plane)?;
        faces.push(face);
    }

    Ok(faces)
}

fn create_curved_faces_from_loops(
    shell: &mut Shell,
    surface: &FaceSurface,
    loops: &[(Vec<Point3>, bool)],
    tol: f64,
    existing_vertices: Option<&[(Point3, VertexHandle)]>,
) -> Result<Vec<FaceHandle>, KernelError> {
    let mut faces = Vec::new();
    let mut outer_signatures = HashSet::new();
    let mut vertex_handles: Vec<(Point3, VertexHandle)> = existing_vertices
        .map(|entries| entries.to_vec())
        .unwrap_or_default();

    let mut get_handle = |pt: Point3, shell: &mut Shell| {
        for (existing_pt, handle) in &vertex_handles {
            if (*existing_pt - pt).length_squared() <= tol * tol {
                return *handle;
            }
        }
        let handle = shell.add_vertex(pt);
        vertex_handles.push((pt, handle));
        handle
    };

    for (points, is_hole) in loops {
        if *is_hole {
            continue;
        }
        if points.len() < 4 {
            continue;
        }
        let signature = loop_signature(points, tol);
        if !outer_signatures.insert(signature) {
            continue;
        }
        let mut handles = Vec::new();
        for pt in points.iter().take(points.len() - 1) {
            let handle = get_handle(*pt, shell);
            handles.push(handle);
        }
        if handles.len() < 3 {
            continue;
        }
        let face = shell.add_face_with_surface(&handles, surface.clone())?;
        faces.push(face);
    }

    Ok(faces)
}

fn collect_face_boundary_vertices(
    shell: &Shell,
    face: FaceHandle,
    vertex_map: &[VertexHandle],
) -> Vec<(Point3, VertexHandle)> {
    let mut seen = HashSet::new();
    let mut result = Vec::new();
    for loop_indices in collect_face_vertex_loops(shell, face) {
        for idx in loop_indices {
            if seen.insert(idx) {
                let position = shell.vertices()[idx].position();
                result.push((position, vertex_map[idx]));
            }
        }
    }
    result
}

fn copy_planar_face(
    src_shell: &Shell,
    dst_shell: &mut Shell,
    face_handle: FaceHandle,
    plane: PlaneSurface,
    vertex_map: &[VertexHandle],
    tol: Tolerance,
) -> Result<(), KernelError> {
    let loops = src_shell.face_loops_indices(face_handle, tol.distance);
    if loops.outlines.is_empty() {
        return Ok(());
    }
    let map_loop = |indices: Vec<usize>| -> Vec<VertexHandle> {
        indices.into_iter().map(|idx| vertex_map[idx]).collect()
    };
    let outlines = loops.outlines.into_iter().map(map_loop).collect::<Vec<_>>();
    let main_outline = match outlines.first() {
        Some(loop_handles) => loop_handles.clone(),
        None => return Ok(()),
    };
    let holes = loops
        .holes
        .into_iter()
        .map(map_loop)
        .collect::<Vec<Vec<VertexHandle>>>();
    dst_shell.add_face_with_loops(&main_outline, &holes, plane)?;
    Ok(())
}

fn copy_curved_face(
    src_shell: &Shell,
    dst_shell: &mut Shell,
    face_handle: FaceHandle,
    surface: &FaceSurface,
    vertex_map: &[VertexHandle],
) -> Result<(), KernelError> {
    let loops = collect_face_vertex_loops(src_shell, face_handle);
    if loops.is_empty() {
        return Ok(());
    }
    let indices = &loops[0];
    if indices.len() < 3 {
        return Ok(());
    }
    let mapped = indices
        .iter()
        .map(|idx| vertex_map[*idx])
        .collect::<Vec<VertexHandle>>();
    dst_shell.add_face_with_surface(&mapped, surface.clone())?;
    Ok(())
}

fn rebuild_shell_from_splits(
    shell: &Shell,
    splits: &[(FaceSplitRecord, FaceClipMode)],
    tol: Tolerance,
) -> Result<Shell, KernelError> {
    if splits.is_empty() {
        return Ok(shell.clone());
    }

    #[derive(Clone)]
    struct GroupedSplit {
        record: FaceSplitRecord,
        mode: FaceClipMode,
    }

    let mut grouped: HashMap<FaceHandle, GroupedSplit> = HashMap::new();
    for (record, mode) in splits {
        if record.loops.is_empty() {
            continue;
        }
        let entry = grouped.entry(record.face).or_insert_with(|| GroupedSplit {
            record: FaceSplitRecord {
                face: record.face,
                loops: Vec::new(),
                projection: record.projection.clone(),
                segments: record.segments.clone(),
            },
            mode: *mode,
        });
        entry.record.loops.extend(record.loops.clone());
        dedup_face_loops(&mut entry.record.loops, tol.distance);
        if entry.record.projection.is_none() {
            entry.record.projection = record.projection.clone();
        }
    }

    if grouped.is_empty() {
        return Ok(shell.clone());
    }

    let mut new_shell = Shell::new();
    let mut vertex_map = Vec::with_capacity(shell.vertex_count());
    for vertex in shell.vertices() {
        vertex_map.push(new_shell.add_vertex(vertex.position()));
    }

    let mut working_shell = shell.clone();
    for (face_handle, face) in shell.faces() {
        if let Some(entry) = grouped.get_mut(&face_handle) {
            if entry.record.loops.is_empty() && !entry.record.segments.is_empty() {
                let refined = split_face_edges_at_segments(
                    &mut working_shell,
                    face_handle,
                    &entry.record.segments,
                    tol.distance,
                );
                if !refined.is_empty() {
                    entry.record.loops = refined;
                    dedup_face_loops(&mut entry.record.loops, tol.distance);
                }
            }
            let plane = match face.surface() {
                FaceSurface::Plane(plane) => *plane,
                _ => {
                    let world_loops =
                        build_world_loops_from_split(shell, &entry.record, entry.mode, tol)
                            .or_else(|| {
                                Some(
                                    entry
                                        .record
                                        .loops
                                        .iter()
                                        .map(|loop_info| {
                                            (loop_info.points.clone(), loop_info.is_hole)
                                        })
                                        .collect(),
                                )
                            })
                            .ok_or(KernelError::Topology("no loops generated for split face"))?;
                    let boundary = collect_face_boundary_vertices(shell, face_handle, &vertex_map);
                    create_curved_faces_from_loops(
                        &mut new_shell,
                        face.surface(),
                        &world_loops,
                        tol.distance,
                        Some(&boundary),
                    )?;
                    continue;
                }
            };
            let world_loops = build_world_loops_from_split(shell, &entry.record, entry.mode, tol)
                .or_else(|| {
                    Some(
                        entry
                            .record
                            .loops
                            .iter()
                            .map(|loop_info| (loop_info.points.clone(), loop_info.is_hole))
                            .collect(),
                    )
                })
                .ok_or(KernelError::Topology("no loops generated for split face"))?;
            let boundary = collect_face_boundary_vertices(shell, face_handle, &vertex_map);
            create_plane_faces_from_loops(
                &mut new_shell,
                plane,
                &world_loops,
                tol.distance,
                Some(&boundary),
            )?;
        } else {
            match face.surface() {
                FaceSurface::Plane(plane) => {
                    copy_planar_face(shell, &mut new_shell, face_handle, *plane, &vertex_map, tol)?
                }
                other_surface => copy_curved_face(
                    shell,
                    &mut new_shell,
                    face_handle,
                    other_surface,
                    &vertex_map,
                )?,
            }
        }
    }

    Ok(new_shell)
}

/// 基于裁剪记录创建新的平面面片并附加到目标壳体。
pub fn apply_face_split_to_shell(
    shell: &mut Shell,
    split: &FaceSplitRecord,
    mode: FaceClipMode,
    tol: Tolerance,
) -> Result<Vec<FaceHandle>, KernelError> {
    let plane = shell.face(split.face).plane();
    let world_loops = build_world_loops_from_split(shell, split, mode, tol)
        .ok_or(KernelError::Topology("no loops after split"))?;
    create_plane_faces_from_loops(shell, plane, &world_loops, tol.distance, None)
}

/// 根据线段集合重建闭合环。
pub fn build_loops_from_segments(segments: &[(Point2, Point2)], tol: f64) -> Vec<Vec<Point2>> {
    let mut remaining: Vec<(Point2, Point2)> = segments
        .iter()
        .cloned()
        .filter(|(a, b)| !points_close(*a, *b, tol))
        .collect();
    let mut loops = Vec::new();

    while let Some((start, end)) = remaining.pop() {
        let mut loop_points = vec![start, end];
        let mut extended = true;
        while extended {
            extended = false;
            let mut idx = 0;
            while idx < remaining.len() {
                let (seg_start, seg_end) = remaining[idx];
                let appended = if points_close(*loop_points.last().unwrap(), seg_start, tol) {
                    if !points_close(seg_end, *loop_points.last().unwrap(), tol) {
                        loop_points.push(seg_end);
                    }
                    true
                } else if points_close(*loop_points.last().unwrap(), seg_end, tol) {
                    if !points_close(seg_start, *loop_points.last().unwrap(), tol) {
                        loop_points.push(seg_start);
                    }
                    true
                } else if points_close(loop_points[0], seg_end, tol) {
                    if !points_close(seg_start, loop_points[0], tol) {
                        loop_points.insert(0, seg_start);
                    }
                    true
                } else if points_close(loop_points[0], seg_start, tol) {
                    if !points_close(seg_end, loop_points[0], tol) {
                        loop_points.insert(0, seg_end);
                    }
                    true
                } else {
                    false
                };

                if appended {
                    remaining.swap_remove(idx);
                    extended = true;
                } else {
                    idx += 1;
                }
            }
        }

        dedup_uv_loop(&mut loop_points, tol);
        simplify_collinear(&mut loop_points, tol);
        if loop_points.len() >= 3 {
            if polygon_area_2d(&loop_points) < 0.0 {
                loop_points.reverse();
            }
            loops.push(loop_points);
        }
    }

    loops
}

fn classify_uv_loops(loops: Vec<Vec<Point2>>, tol: f64) -> Vec<(Vec<Point2>, bool)> {
    let mut enriched: Vec<(Vec<Point2>, f64)> = loops
        .into_iter()
        .filter(|loop_points| loop_points.len() >= 3)
        .map(|loop_points| {
            let area = polygon_area_2d(&loop_points).abs();
            (loop_points, area)
        })
        .collect();
    if enriched.is_empty() {
        return Vec::new();
    }
    enriched.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal));

    let mut result = Vec::new();
    for i in 0..enriched.len() {
        let (ref loop_points, _) = enriched[i];
        let sample = loop_points[0];
        let mut contain_count = 0;
        for j in 0..i {
            let (ref candidate, _) = enriched[j];
            if point_in_polygon(candidate, sample, tol) {
                contain_count += 1;
            }
        }
        let is_hole = contain_count % 2 == 1;
        result.push((loop_points.clone(), is_hole));
    }
    result
}

fn find_or_create_vertex_for_uv(
    vertices: &mut Vec<Point3>,
    plane_vertex_map: &mut HashMap<usize, Point2>,
    plane: PlaneSurface,
    uv: Point2,
    tol: f64,
) -> usize {
    for (&idx, existing) in plane_vertex_map.iter() {
        if (*existing - uv).length_squared() <= tol * tol {
            return idx;
        }
    }
    let world = plane.to_world(uv);
    let idx = vertices.len();
    vertices.push(world);
    plane_vertex_map.insert(idx, uv);
    idx
}

fn build_cap_face(
    vertices: &mut Vec<Point3>,
    plane: PlaneSurface,
    plane_vertex_map: &mut HashMap<usize, Point2>,
    segments: &[(usize, usize)],
    tol: f64,
) -> Option<PolyhedronFace> {
    if segments.is_empty() {
        return None;
    }
    let mut segments_uv = Vec::new();
    for &(a, b) in segments {
        let ua = *plane_vertex_map
            .entry(a)
            .or_insert_with(|| plane.to_local(vertices[a]));
        let ub = *plane_vertex_map
            .entry(b)
            .or_insert_with(|| plane.to_local(vertices[b]));
        segments_uv.push((ua, ub));
    }
    let loops_uv = build_loops_from_segments(&segments_uv, tol);
    let classified = classify_uv_loops(loops_uv, tol);
    if classified.is_empty() {
        return None;
    }
    let mut loops = Vec::new();
    for (uv_loop, is_hole) in classified {
        let mut indices = Vec::with_capacity(uv_loop.len());
        for uv in uv_loop {
            let idx = find_or_create_vertex_for_uv(vertices, plane_vertex_map, plane, uv, tol);
            indices.push(idx);
        }
        if indices.len() >= 3 {
            loops.push(PolyhedronLoop { indices, is_hole });
        }
    }
    if loops.is_empty() {
        None
    } else {
        Some(PolyhedronFace { loops, plane })
    }
}

fn clip_loop_against_plane(
    vertices: &mut Vec<Point3>,
    indices: &[usize],
    plane: PlaneSurface,
    tol: f64,
    plane_vertex_map: &mut HashMap<usize, Point2>,
    edge_cache: &mut HashMap<(usize, usize), usize>,
    cap_segments: &mut Vec<(usize, usize)>,
) -> (Option<Vec<usize>>, bool) {
    if indices.len() < 3 {
        return (None, false);
    }
    let mut clipped = Vec::new();
    let mut prev_idx = *indices.last().unwrap();
    let mut prev_point = vertices[prev_idx];
    let mut prev_dist = plane.project(prev_point).distance;
    let mut prev_inside = prev_dist <= tol;
    if prev_inside && prev_dist.abs() <= tol {
        plane_vertex_map
            .entry(prev_idx)
            .or_insert_with(|| plane.to_local(prev_point));
    }

    let mut loop_clipped = false;
    let mut pending_segment: Option<usize> = None;

    for &curr_idx in indices {
        let curr_point = vertices[curr_idx];
        let curr_proj = plane.project(curr_point);
        let curr_dist = curr_proj.distance;
        let curr_inside = curr_dist <= tol;

        if curr_inside {
            clipped.push(curr_idx);
            if curr_dist.abs() <= tol {
                plane_vertex_map.entry(curr_idx).or_insert(curr_proj.uv);
            }
        }

        if prev_inside ^ curr_inside {
            loop_clipped = true;
            let key = if prev_idx < curr_idx {
                (prev_idx, curr_idx)
            } else {
                (curr_idx, prev_idx)
            };
            let new_index = *edge_cache.entry(key).or_insert_with(|| {
                let denom = prev_dist - curr_dist;
                let t = if denom.abs() <= tol {
                    0.5
                } else {
                    prev_dist / denom
                };
                let point = prev_point + (curr_point - prev_point) * t;
                let uv = plane.to_local(point);
                let idx = vertices.len();
                vertices.push(point);
                plane_vertex_map.insert(idx, uv);
                idx
            });
            clipped.push(new_index);
            if let Some(start) = pending_segment.replace(new_index) {
                cap_segments.push((start, new_index));
                pending_segment = None;
            } else {
                pending_segment = Some(new_index);
            }
        }

        prev_idx = curr_idx;
        prev_point = curr_point;
        prev_dist = curr_dist;
        prev_inside = curr_inside;
    }

    if pending_segment.is_some() {
        // 奇数个交点意味着裁剪结果退化，忽略残留即可。
    }

    cleanup_polygon(&mut clipped);
    if clipped.len() < 3 {
        return (None, loop_clipped);
    }
    (Some(clipped), loop_clipped)
}

/// 将环投影到圆柱面的UV空间。
fn project_loop_to_cylinder(
    shell: &Shell,
    cylinder: &crate::geometry::cylindrical::CylindricalSurface,
    indices: &[usize],
    tol: f64,
) -> Option<Vec<Point2>> {
    if indices.len() < 3 {
        return None;
    }
    let mut points = Vec::with_capacity(indices.len());
    for &idx in indices {
        let point = shell.vertices()[idx].position();
        if let Some(uv) = project_point_to_cylinder(cylinder, point, tol) {
            points.push(uv);
        } else {
            return None;
        }
    }
    dedup_uv_loop(&mut points, tol);
    simplify_collinear(&mut points, tol);
    if points.len() < 3 {
        return None;
    }
    if polygon_area_2d(&points).abs() <= tol * tol {
        return None;
    }
    Some(points)
}

/// 将3D点投影到圆柱面的UV空间。
fn project_point_to_cylinder(
    cylinder: &crate::geometry::cylindrical::CylindricalSurface,
    point: Point3,
    tol: f64,
) -> Option<Point2> {
    let base_plane = cylinder.base_plane();
    let axis = cylinder.axis_direction();
    let center = cylinder.center_line_origin();

    // 将点投影到垂直于轴线的平面
    let to_point = point - center;
    let v = to_point.dot(axis); // v坐标：沿轴线的距离

    // 计算u坐标：角度
    let radial_vec = to_point - axis * v;
    let radial_len = radial_vec.length();

    if radial_len < tol {
        // 点在轴线上，无法确定u坐标
        return None;
    }

    // 在基础平面内计算角度
    let local_radial = base_plane.to_local(point) - base_plane.to_local(center);
    let u = local_radial.y.atan2(local_radial.x);
    let u_normalized = if u < 0.0 {
        u + 2.0 * std::f64::consts::PI
    } else {
        u
    };

    Some(Point2::new(u_normalized, v))
}

/// 将环投影到圆锥面的UV空间。
fn project_loop_to_cone(
    shell: &Shell,
    cone: &crate::geometry::conical::ConicalSurface,
    indices: &[usize],
    tol: f64,
) -> Option<Vec<Point2>> {
    if indices.len() < 3 {
        return None;
    }
    let mut points = Vec::with_capacity(indices.len());
    for &idx in indices {
        let point = shell.vertices()[idx].position();
        if let Some(uv) = project_point_to_cone(cone, point, tol) {
            points.push(uv);
        } else {
            return None;
        }
    }
    dedup_uv_loop(&mut points, tol);
    simplify_collinear(&mut points, tol);
    if points.len() < 3 {
        return None;
    }
    if polygon_area_2d(&points).abs() <= tol * tol {
        return None;
    }
    Some(points)
}

/// 将3D点投影到圆锥面的UV空间。
fn project_point_to_cone(
    cone: &crate::geometry::conical::ConicalSurface,
    point: Point3,
    tol: f64,
) -> Option<Point2> {
    let apex = cone.apex();
    let axis = cone.axis_direction();
    let base_plane = cone.base_plane();

    // 从顶点到点的向量
    let to_point = point - apex;

    // v坐标：沿轴线的距离
    let v = to_point.dot(axis);
    if v < -tol {
        // 点在顶点后方
        return None;
    }

    // 计算u坐标：角度
    // 将点投影到垂直于轴线的平面
    let radial_vec = to_point - axis * v;
    let radial_len = radial_vec.length();

    if radial_len < tol {
        // 点在轴线上，u坐标可以是0
        return Some(Point2::new(0.0, v.max(0.0)));
    }

    // 在基础平面内计算角度
    let local_radial = base_plane.to_local(point) - base_plane.to_local(apex);
    let u = local_radial.y.atan2(local_radial.x);
    let u_normalized = if u < 0.0 {
        u + 2.0 * std::f64::consts::PI
    } else {
        u
    };

    Some(Point2::new(u_normalized, v.max(0.0)))
}

fn minimal_covering_arc(points: &[Point2], tol: f64) -> Option<(f64, f64)> {
    if points.is_empty() {
        return None;
    }
    let mut angles: Vec<f64> = points.iter().map(|p| p.x.rem_euclid(TAU)).collect();
    angles.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    angles.dedup_by(|a, b| (*a - *b).abs() <= tol);
    if angles.is_empty() {
        return None;
    }
    if angles.len() == 1 {
        let angle = angles[0];
        return Some((angle, angle));
    }
    let n = angles.len();
    let mut best_start = angles[0];
    let mut best_len = TAU;
    for i in 0..n {
        let start = angles[i];
        let mut end = start;
        for k in 1..n {
            let idx = (i + k) % n;
            let mut angle = angles[idx];
            if angle < start {
                angle += TAU;
            }
            if angle > end {
                end = angle;
            }
        }
        let len = end - start;
        if len < best_len {
            best_len = len;
            best_start = start;
        }
    }
    if best_len >= TAU - tol {
        None
    } else {
        Some((best_start.rem_euclid(TAU), best_start + best_len))
    }
}

fn collect_face_vertex_loops(shell: &Shell, face_handle: FaceHandle) -> Vec<Vec<usize>> {
    let mut visited = HashSet::new();
    let mut loops = Vec::new();
    for (idx, half_edge) in shell.half_edges().iter().enumerate() {
        if half_edge.face() != face_handle {
            continue;
        }
        let handle = HalfEdgeHandle(idx);
        if visited.contains(&handle) {
            continue;
        }
        let mut current = handle;
        let mut vertices = Vec::new();
        loop {
            visited.insert(current);
            let he = shell.half_edge(current);
            vertices.push(he.origin().0);
            current = he.next();
            if current == handle {
                break;
            }
        }
        if !vertices.is_empty() {
            loops.push(vertices);
        }
    }
    loops
}

fn collect_cylindrical_face_ranges(
    shell: &Shell,
    face_handle: FaceHandle,
    cylinder: &CylindricalSurface,
    tol: f64,
) -> Option<Vec<(f64, f64)>> {
    let loops = collect_face_vertex_loops(shell, face_handle);
    let mut ranges = Vec::new();
    for indices in loops.iter() {
        if let Some(points) = project_loop_to_cylinder(shell, cylinder, indices, tol) {
            if let Some(range) = minimal_covering_arc(&points, tol) {
                ranges.push(range);
            }
        }
    }
    if ranges.is_empty() {
        None
    } else {
        Some(ranges)
    }
}

fn collect_conical_face_ranges(
    shell: &Shell,
    face_handle: FaceHandle,
    cone: &ConicalSurface,
    tol: f64,
) -> Option<Vec<(f64, f64)>> {
    let loops = collect_face_vertex_loops(shell, face_handle);
    let mut ranges = Vec::new();
    for indices in loops.iter() {
        if let Some(points) = project_loop_to_cone(shell, cone, indices, tol) {
            if let Some(range) = minimal_covering_arc(&points, tol) {
                ranges.push(range);
            }
        }
    }
    if ranges.is_empty() {
        None
    } else {
        Some(ranges)
    }
}

fn project_loop(
    shell: &Shell,
    plane: &PlaneSurface,
    indices: &[usize],
    tol: f64,
) -> Option<Vec<Point2>> {
    if indices.len() < 3 {
        return None;
    }
    let mut points = Vec::with_capacity(indices.len());
    for &idx in indices {
        let position = shell.vertices()[idx].position();
        points.push(plane.to_local(position));
    }
    dedup_uv_loop(&mut points, tol);
    simplify_collinear(&mut points, tol);
    if points.len() < 3 {
        return None;
    }
    if polygon_area_2d(&points).abs() <= tol * tol {
        return None;
    }
    Some(points)
}

fn plane_from_face_loops(shell: &Shell, loops: &FaceLoopResult, tol: f64) -> Option<PlaneSurface> {
    loops
        .outlines
        .iter()
        .chain(loops.holes.iter())
        .find_map(|indices| plane_from_indices(shell, indices, tol))
}

fn plane_from_indices(shell: &Shell, indices: &[usize], tol: f64) -> Option<PlaneSurface> {
    if indices.len() < 3 {
        return None;
    }
    let mut unique = Vec::new();
    for &idx in indices {
        let point = shell.vertices()[idx].position();
        if unique
            .iter()
            .any(|existing: &Point3| (existing - point).length_squared() <= tol * tol)
        {
            continue;
        }
        unique.push(point);
        if unique.len() >= 3 {
            break;
        }
    }
    if unique.len() < 3 {
        return None;
    }
    for i in 0..unique.len() {
        for j in (i + 1)..unique.len() {
            for k in (j + 1)..unique.len() {
                let normal = (unique[j] - unique[i]).cross(unique[k] - unique[i]);
                if normal.length_squared() > tol * tol {
                    if let Some(plane) = PlaneSurface::from_normal(unique[i], normal) {
                        return Some(plane);
                    }
                }
            }
        }
    }
    None
}

fn project_loop_parametric(
    shell: &Shell,
    surface: &FaceSurface,
    indices: &[usize],
    tol: f64,
) -> Option<Vec<Point2>> {
    if indices.len() < 3 {
        return None;
    }
    let mut uv_loop = Vec::with_capacity(indices.len());
    let mut hint = None;
    for &idx in indices {
        let position = shell.vertices()[idx].position();
        if let Some(uv) = project_point_to_surface_uv(surface, position, tol, hint) {
            hint = Some(uv);
            uv_loop.push(uv);
        } else {
            return None;
        }
    }
    dedup_uv_loop(&mut uv_loop, tol);
    simplify_collinear(&mut uv_loop, tol);
    if uv_loop.len() < 3 {
        return None;
    }
    Some(uv_loop)
}

fn points_close(a: Point2, b: Point2, tol: f64) -> bool {
    (a - b).length_squared() <= tol * tol
}

fn dedup_uv_loop(points: &mut Vec<Point2>, tol: f64) {
    if points.is_empty() {
        return;
    }
    let mut i = 1;
    while i < points.len() {
        if points_close(points[i], points[i - 1], tol) {
            points.remove(i);
        } else {
            i += 1;
        }
    }
    if points.len() >= 2 && points_close(points[0], *points.last().unwrap(), tol) {
        points.pop();
    }
}

fn simplify_collinear(points: &mut Vec<Point2>, tol: f64) {
    if points.len() <= 3 {
        return;
    }
    let mut idx = 0;
    while points.len() > 3 && idx < points.len() {
        let len = points.len();
        let prev = points[(idx + len - 1) % len];
        let curr = points[idx];
        let next = points[(idx + 1) % len];
        let v1 = curr - prev;
        let v2 = next - curr;
        if v1.length_squared() <= tol * tol || v2.length_squared() <= tol * tol {
            points.remove(idx);
            if idx > 0 {
                idx -= 1;
            }
            continue;
        }
        let cross = v1.x * v2.y - v1.y * v2.x;
        if cross.abs() <= tol * tol {
            points.remove(idx);
            if idx > 0 {
                idx -= 1;
            }
        } else {
            idx += 1;
        }
    }
}

fn polygon_area_2d(points: &[Point2]) -> f64 {
    if points.len() < 3 {
        return 0.0;
    }
    let mut area = 0.0;
    for i in 0..points.len() {
        let p0 = points[i];
        let p1 = points[(i + 1) % points.len()];
        area += p0.x * p1.y - p1.x * p0.y;
    }
    0.5 * area
}

/// 多面体环信息。
#[derive(Clone)]
pub struct PolyhedronLoop {
    /// 环上的顶点索引。
    pub indices: Vec<usize>,
    /// 是否为孔洞。
    pub is_hole: bool,
}

/// 多面体面片。
#[derive(Clone)]
pub struct PolyhedronFace {
    /// 面包含的所有环（首个通常为外环）。
    pub loops: Vec<PolyhedronLoop>,
    /// 描述该面的支持平面。
    pub plane: PlaneSurface,
}

/// 基于平面面片的多面体数据结构（仅支持平面）。
#[derive(Clone)]
pub struct Polyhedron {
    /// 多面体的三维顶点坐标。
    pub vertices: Vec<Point3>,
    /// 多面体的面片集合。
    pub faces: Vec<PolyhedronFace>,
}

impl Polyhedron {
    /// 由壳体构造多面体。
    pub fn from_shell(shell: &Shell, tol: Tolerance) -> Option<Self> {
        if shell.face_count() == 0 {
            return None;
        }
        let vertices: Vec<Point3> = shell.vertices().iter().map(|v| v.position()).collect();
        let mut faces = Vec::new();
        for (handle, face) in shell.faces() {
            let loops = shell.face_loops_indices(handle, tol.distance);
            if loops.outlines.is_empty() {
                continue;
            }
            let mut poly_loops = Vec::new();
            for outline in loops.outlines {
                poly_loops.push(PolyhedronLoop {
                    indices: outline,
                    is_hole: false,
                });
            }
            for hole in loops.holes {
                poly_loops.push(PolyhedronLoop {
                    indices: hole,
                    is_hole: true,
                });
            }
            if !poly_loops.is_empty() {
                if let Some(plane) = face.surface().plane() {
                    faces.push(PolyhedronFace {
                        loops: poly_loops,
                        plane,
                    });
                }
            }
        }
        Some(Self { vertices, faces })
    }

    /// 由实体构造多面体。
    pub fn from_solid(solid: &Solid, tol: Tolerance) -> Option<Self> {
        Self::from_shell(solid.primary_shell(), tol)
    }

    /// 判断是否为空。
    pub fn is_empty(&self) -> bool {
        self.faces.is_empty()
    }

    /// 使用另一实体的所有面进行裁剪，返回是否发生裁剪。
    pub fn clip_by_solid(&mut self, solid: &Solid, tol: f64) -> bool {
        let mut clipped = false;
        let shell = solid.primary_shell();
        for (face_handle, face) in shell.faces() {
            let clipped_face = match face.surface() {
                FaceSurface::Plane(plane) => self.clip_by_plane(*plane, tol),
                FaceSurface::Cylindrical(cylinder) => {
                    let ranges = collect_cylindrical_face_ranges(shell, face_handle, cylinder, tol);
                    self.clip_by_cylindrical_surface(cylinder, 48, tol, ranges.as_deref())
                }
                FaceSurface::Conical(cone) => {
                    let ranges = collect_conical_face_ranges(shell, face_handle, cone, tol);
                    self.clip_by_conical_surface(cone, 48, tol, ranges.as_deref())
                }
                FaceSurface::Bspline(_) => false,
            };
            if clipped_face {
                clipped = true;
            }
            if self.faces.is_empty() {
                break;
            }
        }
        clipped
    }

    /// 与平面裁剪，返回是否发生裁剪。
    pub fn clip_by_plane(&mut self, plane: PlaneSurface, tol: f64) -> bool {
        let mut new_faces = Vec::new();
        let mut plane_vertex_map: HashMap<usize, Point2> = HashMap::new();
        let mut edge_cache: HashMap<(usize, usize), usize> = HashMap::new();
        let mut cap_segments: Vec<(usize, usize)> = Vec::new();
        let mut clipped_any = false;

        let old_faces = std::mem::take(&mut self.faces);
        for face in old_faces {
            if face.loops.is_empty() {
                continue;
            }
            let mut face_loops = Vec::new();
            let mut face_clipped = false;
            for loop_data in &face.loops {
                let (maybe_loop, loop_clipped) = clip_loop_against_plane(
                    &mut self.vertices,
                    &loop_data.indices,
                    plane,
                    tol,
                    &mut plane_vertex_map,
                    &mut edge_cache,
                    &mut cap_segments,
                );
                if loop_clipped {
                    face_clipped = true;
                }
                if let Some(indices) = maybe_loop {
                    face_loops.push(PolyhedronLoop {
                        indices,
                        is_hole: loop_data.is_hole,
                    });
                }
            }
            if !face_loops.is_empty() {
                new_faces.push(PolyhedronFace {
                    loops: face_loops,
                    plane: face.plane,
                });
            }
            if face_clipped {
                clipped_any = true;
            }
        }

        if !clipped_any {
            self.faces = new_faces;
            return false;
        }

        if let Some(cap_face) = build_cap_face(
            &mut self.vertices,
            plane,
            &mut plane_vertex_map,
            &cap_segments,
            tol,
        ) {
            new_faces.push(cap_face);
        }

        self.faces = new_faces;
        true
    }

    fn clip_by_cylindrical_surface(
        &mut self,
        cylinder: &CylindricalSurface,
        samples: usize,
        tol: f64,
        angular_ranges: Option<&[(f64, f64)]>,
    ) -> bool {
        if cylinder.radius() <= tol {
            return false;
        }

        let adaptive_samples = compute_angular_samples(cylinder.radius(), tol);
        let samples = samples.max(adaptive_samples).clamp(12, 180);

        let axis = cylinder.axis_direction();
        let base_plane = cylinder.base_plane();
        let center = cylinder.center_line_origin();
        let mut clipped_any = false;

        let default_range = [(0.0f64, TAU)];
        let ranges = match angular_ranges {
            Some(ranges) if !ranges.is_empty() => ranges,
            _ => &default_range,
        };

        for &(raw_start, raw_end) in ranges {
            let start = raw_start.rem_euclid(TAU);
            let mut span = raw_end - raw_start;
            if span <= 0.0 {
                span += TAU;
            }
            if span <= tol {
                continue;
            }
            let scaled_samples = ((samples as f64) * (span / TAU)).ceil() as usize;
            let steps = scaled_samples.max(3);
            for idx in 0..steps {
                let t = if steps == 1 {
                    0.0
                } else {
                    idx as f64 / (steps as f64 - 1.0)
                };
                let angle = (start + span * t).rem_euclid(TAU);
                let radial = base_plane.u_axis() * angle.cos() + base_plane.v_axis() * angle.sin();
                let tangent = axis.cross(radial);
                if tangent.length_squared() <= 1e-18 {
                    continue;
                }
                let plane_origin = center + radial * cylinder.radius();
                if let Some(plane) = PlaneSurface::new(plane_origin, axis, tangent) {
                    if self.clip_by_plane(plane, tol) {
                        clipped_any = true;
                        if self.faces.is_empty() {
                            break;
                        }
                    }
                }
            }
            if self.faces.is_empty() {
                break;
            }
        }

        clipped_any
    }

    fn clip_by_conical_surface(
        &mut self,
        cone: &ConicalSurface,
        samples: usize,
        tol: f64,
        angular_ranges: Option<&[(f64, f64)]>,
    ) -> bool {
        if samples < 4 {
            return false;
        }

        let radius_hint = cone
            .base_plane()
            .u_axis()
            .length()
            .max(cone.base_plane().v_axis().length());
        let adaptive_samples = compute_angular_samples(radius_hint, tol);
        let samples = samples.max(adaptive_samples).clamp(16, 180);

        let axis = cone.axis_direction();
        let base_plane = cone.base_plane();
        let apex = cone.apex();
        let mut clipped_any = false;

        let default_range = [(0.0f64, TAU)];
        let ranges = match angular_ranges {
            Some(ranges) if !ranges.is_empty() => ranges,
            _ => &default_range,
        };

        for &(raw_start, raw_end) in ranges {
            let start = raw_start.rem_euclid(TAU);
            let mut span = raw_end - raw_start;
            if span <= 0.0 {
                span += TAU;
            }
            if span <= tol {
                continue;
            }
            let scaled_samples = ((samples as f64) * (span / TAU)).ceil() as usize;
            let steps = scaled_samples.max(3);
            for idx in 0..steps {
                let t = if steps == 1 {
                    0.0
                } else {
                    idx as f64 / (steps as f64 - 1.0)
                };
                let angle = (start + span * t).rem_euclid(TAU);
                let radial = base_plane.u_axis() * angle.cos() + base_plane.v_axis() * angle.sin();
                let tangent = axis.cross(radial);
                if tangent.length_squared() <= 1e-18 {
                    continue;
                }
                if let Some(plane) = PlaneSurface::new(apex, axis, tangent) {
                    if self.clip_by_plane(plane, tol) {
                        clipped_any = true;
                        if self.faces.is_empty() {
                            break;
                        }
                    }
                }
            }
            if self.faces.is_empty() {
                break;
            }
        }

        clipped_any
    }

    /// 转换为单个实心实体。
    pub fn into_solid(self, _tol: Tolerance) -> Result<Solid, KernelError> {
        if self.faces.is_empty() {
            return Err(KernelError::Topology("empty polyhedron"));
        }
        let mut shell = Shell::new();
        let mut vh_map = Vec::with_capacity(self.vertices.len());
        for vertex in &self.vertices {
            vh_map.push(shell.add_vertex(*vertex));
        }

        for face in &self.faces {
            if face.loops.is_empty() {
                continue;
            }
            let mut outer_loops = Vec::new();
            let mut hole_loops = Vec::new();
            for loop_data in &face.loops {
                let mut handles = Vec::with_capacity(loop_data.indices.len());
                for &idx in &loop_data.indices {
                    handles.push(vh_map[idx]);
                }
                if handles.len() < 3 {
                    continue;
                }
                if loop_data.is_hole {
                    hole_loops.push(handles);
                } else {
                    outer_loops.push(handles);
                }
            }
            if outer_loops.is_empty() {
                continue;
            }
            let primary = outer_loops.remove(0);
            if hole_loops.is_empty() {
                shell.add_face_from_loop(&primary, face.plane)?;
            } else {
                shell.add_face_with_loops(&primary, &hole_loops, face.plane)?;
            }
            for extra in outer_loops {
                shell.add_face_from_loop(&extra, face.plane)?;
            }
        }

        if shell.face_count() == 0 {
            return Err(KernelError::Topology("no faces after reconstruction"));
        }
        Solid::from_shell(shell)
    }

    /// 转换为多个实体（当前返回单个壳体；后续可拓展连接组件）。
    pub fn into_solids(self, tol: Tolerance) -> Vec<Solid> {
        match self.into_solid(tol) {
            Ok(solid) => vec![solid],
            Err(_) => Vec::new(),
        }
    }
}

fn compute_angular_samples(radius: f64, tol: f64) -> usize {
    if radius <= tol {
        return 12;
    }
    let scaled_tol = tol.max(1e-6);
    let estimate = ((TAU * radius) / (scaled_tol * 4.0)).ceil() as usize;
    estimate.max(12)
}

/// 移除多边形顶点中的重复点。
fn cleanup_polygon(indices: &mut Vec<usize>) {
    let mut i = 1;
    while i < indices.len() {
        if indices[i] == indices[i - 1] {
            indices.remove(i);
        } else {
            i += 1;
        }
    }
    if indices.first() == indices.last() {
        indices.pop();
    }
}

/// 通用布尔运算操作类型。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BooleanOperation {
    /// 并集：a ∪ b
    Union,
    /// 交集：a ∩ b
    Intersection,
    /// 差集：a \ b
    Difference,
}

/// 通用布尔运算（支持参数曲面）。
///
/// 此函数使用多面体裁剪方法，适用于包含平面、圆柱、圆锥等曲面的实体。
pub fn boolean_operation(
    a: &Solid,
    b: &Solid,
    operation: BooleanOperation,
    tol: Tolerance,
) -> Result<Vec<Solid>, KernelError> {
    let shell_a = a.primary_shell();
    let shell_b = b.primary_shell();
    let report_a = shell_a.validate();
    let report_b = shell_b.validate();
    if !report_a.is_valid() {
        for error in &report_a.errors {
            eprintln!("shell_a validation error: {}", error);
        }
        return Err(KernelError::Topology("shell_a validation failed"));
    }
    if !report_b.is_valid() {
        for error in &report_b.errors {
            eprintln!("shell_b validation error: {}", error);
        }
        return Err(KernelError::Topology("shell_b validation failed"));
    }
    match operation {
        BooleanOperation::Union => boolean_union(a, b, tol),
        BooleanOperation::Intersection => boolean_intersection(a, b, tol),
        BooleanOperation::Difference => boolean_difference(a, b, tol),
    }
}

/// 通用并集运算。
pub fn boolean_union(a: &Solid, b: &Solid, tol: Tolerance) -> Result<Vec<Solid>, KernelError> {
    let shell_a = a.primary_shell();
    let shell_b = b.primary_shell();
    let plane_pairs_ab = collect_plane_face_intersections(shell_a, shell_b, tol);
    let plane_pairs_ba = collect_plane_face_intersections(shell_b, shell_a, tol);

    let plane_pairs_ab_slice = plane_pairs_ab.as_slice();
    let plane_pairs_ba_slice = plane_pairs_ba.as_slice();

    let mut result = Vec::new();
    result.extend(boolean_difference_with_plane_pairs(
        a,
        b,
        tol,
        Some(plane_pairs_ab_slice),
    )?);
    result.extend(boolean_difference_with_plane_pairs(
        b,
        a,
        tol,
        Some(plane_pairs_ba_slice),
    )?);
    result.extend(boolean_intersection_with_plane_pairs(
        a,
        b,
        tol,
        Some(plane_pairs_ab_slice),
        Some(plane_pairs_ba_slice),
    )?);

    Ok(dedup_solids_by_bbox(result, tol))
}

/// 通用交集运算。
pub fn boolean_intersection(
    a: &Solid,
    b: &Solid,
    tol: Tolerance,
) -> Result<Vec<Solid>, KernelError> {
    boolean_intersection_with_plane_pairs(a, b, tol, None, None)
}

fn boolean_intersection_with_plane_pairs(
    a: &Solid,
    b: &Solid,
    tol: Tolerance,
    plane_pairs_a_opt: Option<&[FaceIntersectionPair]>,
    plane_pairs_b_opt: Option<&[FaceIntersectionPair]>,
) -> Result<Vec<Solid>, KernelError> {
    // 轴对齐盒体快速路径
    if let (Some((a_min, a_max)), Some((b_min, b_max))) = (
        a.primary_shell().as_axis_aligned_box(tol.distance),
        b.primary_shell().as_axis_aligned_box(tol.distance),
    ) {
        let min = Point3::new(
            a_min.x.max(b_min.x),
            a_min.y.max(b_min.y),
            a_min.z.max(b_min.z),
        );
        let max = Point3::new(
            a_max.x.min(b_max.x),
            a_max.y.min(b_max.y),
            a_max.z.min(b_max.z),
        );
        if min.x < max.x - tol.distance
            && min.y < max.y - tol.distance
            && min.z < max.z - tol.distance
        {
            let solid = Solid::axis_aligned_box(min, max)?;
            return Ok(vec![solid]);
        } else {
            return Ok(Vec::new());
        }
    }

    // 使用多面体裁剪方法
    let shell_a = a.primary_shell();
    let shell_b = b.primary_shell();
    let mut plane_pairs_a_storage = Vec::new();
    let plane_pairs_a: &[FaceIntersectionPair] = if let Some(pairs) = plane_pairs_a_opt {
        pairs
    } else {
        plane_pairs_a_storage = collect_plane_face_intersections(shell_a, shell_b, tol);
        plane_pairs_a_storage.as_slice()
    };
    if let Some(rebuilt) = rebuild_shell_from_plane_pairs(
        shell_a,
        plane_pairs_a,
        BooleanOperation::Intersection,
        true,
        tol,
    )? {
        return Solid::from_shell(rebuilt).map(|solid| vec![solid]);
    }
    let mut plane_pairs_b_storage = Vec::new();
    let plane_pairs_b: &[FaceIntersectionPair] = if let Some(pairs) = plane_pairs_b_opt {
        pairs
    } else {
        plane_pairs_b_storage = collect_plane_face_intersections(shell_b, shell_a, tol);
        plane_pairs_b_storage.as_slice()
    };
    if let Some(rebuilt) = rebuild_shell_from_plane_pairs(
        shell_b,
        plane_pairs_b,
        BooleanOperation::Intersection,
        false,
        tol,
    )? {
        return Solid::from_shell(rebuilt).map(|solid| vec![solid]);
    }

    let mut poly = match Polyhedron::from_solid(a, tol) {
        Some(poly) => poly,
        None => return Ok(Vec::new()),
    };

    poly.clip_by_solid(b, tol.distance);

    if poly.is_empty() {
        Ok(Vec::new())
    } else {
        Ok(poly.into_solids(tol))
    }
}

fn dedup_solids_by_bbox(solids: Vec<Solid>, tol: Tolerance) -> Vec<Solid> {
    let mut filtered: Vec<Solid> = Vec::new();
    'outer: for solid in solids {
        let bbox = solid.bounding_box();
        for existing in &filtered {
            if bounding_boxes_close(bbox, existing.bounding_box(), tol.distance) {
                continue 'outer;
            }
        }
        filtered.push(solid);
    }
    filtered
}

fn bounding_boxes_close(
    (min_a, max_a): (Point3, Point3),
    (min_b, max_b): (Point3, Point3),
    tol: f64,
) -> bool {
    (min_a - min_b).length() <= tol * 5.0 && (max_a - max_b).length() <= tol * 5.0
}

fn loop_signature(points: &[Point3], tol: f64) -> Vec<i64> {
    let scale = 1.0 / tol.max(1e-6);
    let mut signature = Vec::with_capacity(points.len() * 3);
    for pt in points {
        signature.push((pt.x * scale).round() as i64);
        signature.push((pt.y * scale).round() as i64);
        signature.push((pt.z * scale).round() as i64);
    }
    signature
}

fn normalized_loop_signature(points: &[Point3], tol: f64) -> Vec<i64> {
    if points.is_empty() {
        return Vec::new();
    }
    let mut coords: Vec<Point3> = points.to_vec();
    if coords.len() > 1 {
        if let (Some(first), Some(last)) = (coords.first(), coords.last()) {
            if (first - last).length_squared() <= tol * tol {
                coords.pop();
            }
        }
    }
    if coords.is_empty() {
        return Vec::new();
    }
    let scale = 1.0 / tol.max(1e-6);
    let signature_points: Vec<[i64; 3]> = coords
        .iter()
        .map(|pt| {
            let scaled = *pt * scale;
            [
                scaled.x.round() as i64,
                scaled.y.round() as i64,
                scaled.z.round() as i64,
            ]
        })
        .collect();
    let n = signature_points.len();
    let mut best = Vec::new();
    for shift in 0..n {
        let mut candidate = Vec::with_capacity(n * 3);
        for idx in 0..n {
            candidate.extend_from_slice(&signature_points[(shift + idx) % n]);
        }
        if best.is_empty() || candidate < best {
            best = candidate;
        }
    }
    let reversed: Vec<[i64; 3]> = signature_points.iter().cloned().rev().collect();
    for shift in 0..n {
        let mut candidate = Vec::with_capacity(n * 3);
        for idx in 0..n {
            candidate.extend_from_slice(&reversed[(shift + idx) % n]);
        }
        if candidate < best {
            best = candidate;
        }
    }
    best
}

fn dedup_face_loops(loops: &mut Vec<FaceIntersectionLoop>, tol: f64) {
    let mut seen: HashSet<(Vec<i64>, bool)> = HashSet::new();
    loops.retain(|loop_info| {
        let signature = normalized_loop_signature(&loop_info.points, tol);
        seen.insert((signature, loop_info.is_hole))
    });
}

fn ordered_pair(a: Point3, b: Point3) -> (Point3, Point3) {
    match (
        (a.x, a.y, a.z).partial_cmp(&(b.x, b.y, b.z)).unwrap(),
        (b.x, b.y, b.z).partial_cmp(&(a.x, a.y, a.z)).unwrap(),
    ) {
        (std::cmp::Ordering::Less, _) => (a, b),
        (std::cmp::Ordering::Greater, _) => (b, a),
        _ => (a, b),
    }
}

fn segment_signature(a: Point3, b: Point3, tol: f64) -> Vec<i64> {
    if tol <= 0.0 {
        return Vec::new();
    }
    let scale = 1.0 / tol.max(1e-9);
    let (first, second) = ordered_pair(a * scale, b * scale);
    vec![
        first.x.round() as i64,
        first.y.round() as i64,
        first.z.round() as i64,
        second.x.round() as i64,
        second.y.round() as i64,
        second.z.round() as i64,
    ]
}

fn loop_edge_signatures(points: &[Point3], tol: f64) -> Vec<Vec<i64>> {
    if points.len() < 2 {
        return Vec::new();
    }
    let mut sigs = Vec::new();
    for window in points.windows(2) {
        sigs.push(segment_signature(window[0], window[1], tol));
    }
    if let (Some(first), Some(last)) = (points.first(), points.last()) {
        sigs.push(segment_signature(*last, *first, tol));
    }
    sigs
}

fn face_edge_signatures(shell: &Shell, face: FaceHandle, tol: f64) -> HashSet<Vec<i64>> {
    let mut signatures = HashSet::new();
    let handles = shell.face_loop(face);
    for he in handles {
        let start = shell.vertex_position(shell.half_edge(he).origin());
        let next_handle = shell.half_edge(he).next();
        let end = shell.vertex_position(shell.half_edge(next_handle).origin());
        if (start - end).length_squared() <= tol * tol {
            continue;
        }
        signatures.insert(segment_signature(start, end, tol));
    }
    signatures
}

fn filter_loops_against_boundary(
    loops: Vec<FaceIntersectionLoop>,
    shell: &Shell,
    face: FaceHandle,
    tol: f64,
) -> Vec<FaceIntersectionLoop> {
    if loops.is_empty() {
        return loops;
    }
    let boundary = face_edge_signatures(shell, face, tol);
    loops
        .into_iter()
        .filter(|loop_info| {
            let edge_sigs = loop_edge_signatures(&loop_info.points, tol);
            if edge_sigs.is_empty() {
                return true;
            }
            !edge_sigs.iter().all(|sig| boundary.contains(sig))
        })
        .collect()
}

fn loops_signature(loops: &[FaceIntersectionLoop], tol: f64) -> Vec<i64> {
    let mut signatures: Vec<Vec<i64>> = loops
        .iter()
        .filter_map(|loop_info| {
            let mut sig = normalized_loop_signature(&loop_info.points, tol);
            if sig.is_empty() {
                return None;
            }
            sig.push(loop_info.is_hole as i64);
            Some(sig)
        })
        .collect();
    signatures.sort();
    signatures.into_iter().flatten().collect()
}

fn intersection_detail_signature(detail: &FaceIntersectionDetail, tol: f64) -> Vec<i64> {
    let mut signature = Vec::new();
    signature.push(0);
    signature.extend(loops_signature(&detail.loops_on_face_a, tol));
    signature.push(1);
    signature.extend(loops_signature(&detail.loops_on_face_b, tol));
    signature.push(2);
    let scale = 1.0 / tol.max(1e-9);
    signature.extend(detail.segments.iter().flat_map(|(start, end)| {
        let mut sig = Vec::with_capacity(6);
        sig.push((start.x * scale).round() as i64);
        sig.push((start.y * scale).round() as i64);
        sig.push((start.z * scale).round() as i64);
        sig.push((end.x * scale).round() as i64);
        sig.push((end.y * scale).round() as i64);
        sig.push((end.z * scale).round() as i64);
        sig
    }));
    signature
}

fn dedup_intersection_pairs(
    pairs: Vec<FaceIntersectionPair>,
    tol: f64,
) -> Vec<FaceIntersectionPair> {
    let mut seen: HashSet<(FaceHandle, FaceHandle, Vec<i64>)> = HashSet::new();
    let mut filtered = Vec::new();
    for pair in pairs {
        let signature = intersection_detail_signature(&pair.detail, tol);
        if seen.insert((pair.face_a, pair.face_b, signature)) {
            filtered.push(pair);
        }
    }
    filtered
}

/// 通用差集运算。
pub fn boolean_difference(a: &Solid, b: &Solid, tol: Tolerance) -> Result<Vec<Solid>, KernelError> {
    boolean_difference_with_plane_pairs(a, b, tol, None)
}

fn boolean_difference_with_plane_pairs(
    a: &Solid,
    b: &Solid,
    tol: Tolerance,
    plane_pairs_opt: Option<&[FaceIntersectionPair]>,
) -> Result<Vec<Solid>, KernelError> {
    // 先尝试平面面片剪裁示例
    let shell_a = a.primary_shell();
    let shell_b = b.primary_shell();
    let mut plane_pairs_storage = Vec::new();
    let plane_pairs: &[FaceIntersectionPair] = if let Some(pairs) = plane_pairs_opt {
        pairs
    } else {
        plane_pairs_storage = collect_plane_face_intersections(shell_a, shell_b, tol);
        plane_pairs_storage.as_slice()
    };
    let plane_pairs_rev_storage = collect_plane_face_intersections(shell_b, shell_a, tol);
    let plane_pairs_rev_swapped: Vec<FaceIntersectionPair> = plane_pairs_rev_storage
        .iter()
        .map(|pair| FaceIntersectionPair {
            face_a: pair.face_b,
            face_b: pair.face_a,
            detail: pair.detail.swapped(),
        })
        .collect();
    let plane_pairs_rev = plane_pairs_rev_swapped.as_slice();
    if let Some(rebuilt) = rebuild_shell_from_plane_pairs(
        shell_a,
        plane_pairs_rev,
        BooleanOperation::Difference,
        true,
        tol,
    )? {
        return Solid::from_shell(rebuilt).map(|solid| vec![solid]);
    }
    if let Some(rebuilt) = rebuild_shell_from_plane_pairs(
        shell_a,
        plane_pairs,
        BooleanOperation::Difference,
        true,
        tol,
    )? {
        return Solid::from_shell(rebuilt).map(|solid| vec![solid]);
    }

    // 回退多面体裁剪方法：a \ b
    let mut poly = match Polyhedron::from_solid(a, tol) {
        Some(poly) => poly,
        None => return Ok(Vec::new()),
    };

    // 对b的每个面进行裁剪
    for (face_handle, face) in shell_b.faces() {
        match face.surface() {
            FaceSurface::Plane(plane) => {
                poly.clip_by_plane(*plane, tol.distance);
            }
            FaceSurface::Cylindrical(cylinder) => {
                let ranges =
                    collect_cylindrical_face_ranges(shell_b, face_handle, cylinder, tol.distance);
                poly.clip_by_cylindrical_surface(cylinder, 48, tol.distance, ranges.as_deref());
            }
            FaceSurface::Conical(cone) => {
                let ranges = collect_conical_face_ranges(shell_b, face_handle, cone, tol.distance);
                poly.clip_by_conical_surface(cone, 48, tol.distance, ranges.as_deref());
            }
            FaceSurface::Bspline(_) => {
                return Err(KernelError::Topology(
                    "boolean_difference: bspline surfaces are not supported",
                ));
            }
        };

        if poly.is_empty() {
            break;
        }
    }

    if poly.is_empty() {
        Ok(Vec::new())
    } else {
        Ok(poly.into_solids(tol))
    }
}

/// 多实体差集（使用平面裁剪，返回多片）。
pub fn subtract_polyhedral(a: &Solid, b: &Solid, tol: Tolerance) -> Vec<Solid> {
    let mut poly = match Polyhedron::from_solid(a, tol) {
        Some(poly) => poly,
        None => return Vec::new(),
    };
    let shell_b = b.primary_shell();
    for (face_handle, face) in shell_b.faces() {
        match face.surface() {
            FaceSurface::Plane(plane) => {
                poly.clip_by_plane(*plane, tol.distance);
            }
            FaceSurface::Cylindrical(cylinder) => {
                let ranges =
                    collect_cylindrical_face_ranges(shell_b, face_handle, cylinder, tol.distance);
                poly.clip_by_cylindrical_surface(cylinder, 48, tol.distance, ranges.as_deref());
            }
            FaceSurface::Conical(cone) => {
                let ranges = collect_conical_face_ranges(shell_b, face_handle, cone, tol.distance);
                poly.clip_by_conical_surface(cone, 48, tol.distance, ranges.as_deref());
            }
            FaceSurface::Bspline(_) => continue,
        }
        if poly.is_empty() {
            break;
        }
    }
    poly.into_solids(tol)
}

/// 多面体交集结果（若为空则返回 `None`）。
pub fn intersect_polyhedral(a: &Solid, b: &Solid, tol: Tolerance) -> Option<Solid> {
    let mut poly = Polyhedron::from_solid(a, tol.clone())?;
    poly.clip_by_solid(b, tol.distance);
    if poly.is_empty() {
        None
    } else {
        poly.into_solids(tol).into_iter().next()
    }
}

/// 并集碎片集合（差集 + 交集）。
pub fn union_fragments(a: &Solid, b: &Solid, tol: Tolerance) -> Vec<Solid> {
    let mut fragments = subtract_polyhedral(a, b, tol.clone());
    fragments.extend(subtract_polyhedral(b, a, tol.clone()));
    if let Some(intersection) = intersect_polyhedral(a, b, tol) {
        fragments.push(intersection);
    }
    fragments
}

/// 并集碎片集合（多面体版本）。
pub fn union_polyhedral(a: &Solid, b: &Solid, tol: Tolerance) -> Vec<Solid> {
    union_fragments(a, b, tol)
}

//! B-Rep 数据结构与拓扑操作。

use std::collections::{HashMap, HashSet};
use std::fmt;

use crate::{
    error::{HalfEdgeSplitError, KernelError},
    geometry::{
        bspline::{BsplineSurface, ParametricCurve3D, ParametricSurface},
        conical::ConicalSurface,
        cylindrical::CylindricalSurface,
        plane::PlaneSurface,
    },
    math::{BoundingBox, Matrix3, Point2, Point3, Vector3},
    tolerance::Tolerance,
};

/// 顶点句柄。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct VertexHandle(pub usize);
/// 半边句柄。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct HalfEdgeHandle(pub usize);
/// 边句柄。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct EdgeHandle(pub usize);
/// 面句柄。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct FaceHandle(pub usize);

/// 顶点数据。
#[derive(Debug, Clone)]
pub struct Vertex {
    position: Point3,
    half_edge: Option<HalfEdgeHandle>,
}

/// 半边数据。
#[derive(Debug, Clone)]
pub struct HalfEdge {
    origin: VertexHandle,
    twin: Option<HalfEdgeHandle>,
    next: HalfEdgeHandle,
    prev: HalfEdgeHandle,
    face: FaceHandle,
    edge: EdgeHandle,
}

/// 边数据。
#[derive(Clone)]
#[allow(dead_code)]
pub struct Edge {
    half_edge: HalfEdgeHandle,
    /// 参数化曲线引用（可选）。
    /// 如果边有对应的参数化曲线（如 Line、Arc、BsplineCurve），则存储在此。
    /// 如果为 `None`，表示边没有参数化曲线（例如多段线边的直线段）。
    curve: Option<Box<dyn ParametricCurve3D>>,
}

impl fmt::Debug for Edge {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Edge")
            .field("half_edge", &self.half_edge)
            .field("has_curve", &self.curve.is_some())
            .finish()
    }
}

impl Edge {
    /// 创建新的边。
    pub fn new(half_edge: HalfEdgeHandle) -> Self {
        Self {
            half_edge,
            curve: None,
        }
    }

    /// 创建带曲线的边。
    pub fn with_curve(half_edge: HalfEdgeHandle, curve: Box<dyn ParametricCurve3D>) -> Self {
        Self {
            half_edge,
            curve: Some(curve),
        }
    }

    /// 返回半边句柄。
    #[inline]
    pub fn half_edge(&self) -> HalfEdgeHandle {
        self.half_edge
    }

    /// 返回参数化曲线引用（如果存在）。
    #[inline]
    pub fn curve(&self) -> Option<&dyn ParametricCurve3D> {
        self.curve.as_deref()
    }

    /// 设置参数化曲线。
    #[inline]
    pub fn set_curve(&mut self, curve: Option<Box<dyn ParametricCurve3D>>) {
        self.curve = curve;
    }
}

/// 面曲面描述。
/// 面曲面的具体形式。
#[derive(Debug, Clone)]
pub enum FaceSurface {
    /// 平面曲面。
    Plane(PlaneSurface),
    /// B-Spline 曲面。
    Bspline(BsplineSurface),
    /// 圆柱曲面。
    Cylindrical(CylindricalSurface),
    /// 圆锥曲面。
    Conical(ConicalSurface),
}

impl FaceSurface {
    /// 返回参数曲面接口，用于统一求值。
    pub fn as_parametric(&self) -> &dyn ParametricSurface {
        match self {
            FaceSurface::Plane(surface) => surface,
            FaceSurface::Bspline(surface) => surface,
            FaceSurface::Cylindrical(surface) => surface,
            FaceSurface::Conical(surface) => surface,
        }
    }

    /// 将曲面上的三维点转换为对应参数（若当前曲面支持该操作）。
    pub fn parameter_of_point(&self, point: Point3) -> Option<Point2> {
        match self {
            FaceSurface::Plane(surface) => Some(surface.to_local(point)),
            FaceSurface::Bspline(_) => None,
            FaceSurface::Cylindrical(surface) => {
                let origin = surface.center_line_origin();
                let axis = surface.axis_direction();
                let diff = point - origin;
                let v = diff.dot(axis);
                let radial = diff - axis * v;
                if radial.length_squared() <= 1e-24 {
                    return None;
                }
                let base = surface.base_plane();
                let x = radial.dot(base.u_axis());
                let y = radial.dot(base.v_axis());
                let angle = y.atan2(x).rem_euclid(std::f64::consts::TAU);
                Some(Point2::new(angle, v))
            }
            FaceSurface::Conical(surface) => {
                let apex = surface.apex();
                let axis = surface.axis_direction();
                let diff = point - apex;
                let cos_a = surface.semi_angle().cos();
                if cos_a.abs() <= 1e-12 {
                    return None;
                }
                let v_axis = diff.dot(axis);
                if v_axis <= 0.0 {
                    return None;
                }
                let v = v_axis / cos_a;
                let radial = diff - axis * v_axis;
                if radial.length_squared() <= 1e-24 {
                    return None;
                }
                let base = surface.base_plane();
                let x = radial.dot(base.u_axis());
                let y = radial.dot(base.v_axis());
                let angle = y.atan2(x).rem_euclid(std::f64::consts::TAU);
                Some(Point2::new(angle, v))
            }
        }
    }

    /// 计算曲面上给定点的法向量。
    pub fn normal_at_point(&self, point: Point3) -> Option<Vector3> {
        let uv = self.parameter_of_point(point)?;
        Some(self.as_parametric().normal(uv))
    }

    /// 生成偏移曲面。
    pub fn offset(&self, distance: f64) -> Option<Self> {
        match self {
            FaceSurface::Plane(surface) => Some(FaceSurface::Plane(surface.offset(distance))),
            FaceSurface::Bspline(surface) => {
                surface.offset(distance).ok().map(FaceSurface::Bspline)
            }
            FaceSurface::Cylindrical(surface) => {
                surface.offset(distance).map(FaceSurface::Cylindrical)
            }
            FaceSurface::Conical(surface) => surface.offset(distance).map(FaceSurface::Conical),
        }
    }

    /// 若为平面，则返回平面对象。
    pub fn plane(&self) -> Option<PlaneSurface> {
        match self {
            FaceSurface::Plane(surface) => Some(*surface),
            FaceSurface::Bspline(_) => None,
            FaceSurface::Cylindrical(_) => None,
            FaceSurface::Conical(_) => None,
        }
    }

    /// 对曲面施加旋转和平移变换。
    pub fn transform(&mut self, rotation: Matrix3, translation: Vector3) {
        match self {
            FaceSurface::Plane(surface) => {
                *surface = surface.transform(rotation, translation);
            }
            FaceSurface::Bspline(surface) => {
                surface.transform(rotation, translation);
            }
            FaceSurface::Cylindrical(surface) => {
                // 圆柱曲面变换：变换基础平面和轴线方向
                let base_plane = surface.base_plane();
                let origin = base_plane.origin() + translation;
                let u_axis = rotation * base_plane.u_axis();
                let v_axis = rotation * base_plane.v_axis();
                let axis = rotation * surface.axis_direction();
                if let Some(new_plane) = PlaneSurface::new(origin, u_axis, v_axis) {
                    if let Some(new_surface) =
                        CylindricalSurface::new(new_plane, surface.radius(), axis)
                    {
                        *surface = new_surface;
                    }
                }
            }
            FaceSurface::Conical(surface) => {
                // 圆锥曲面变换：变换顶点、轴线方向和基础平面
                let apex = surface.apex() + translation;
                let axis = rotation * surface.axis_direction();
                let base_plane = surface.base_plane();
                let origin = base_plane.origin() + translation;
                let u_axis = rotation * base_plane.u_axis();
                let v_axis = rotation * base_plane.v_axis();
                if let Some(new_plane) = PlaneSurface::new(origin, u_axis, v_axis) {
                    if let Some(new_surface) =
                        ConicalSurface::new(apex, axis, new_plane, surface.semi_angle())
                    {
                        *surface = new_surface;
                    }
                }
            }
        }
    }
}

/// 面数据。
#[derive(Debug, Clone)]
#[allow(dead_code)]
pub struct Face {
    half_edge: HalfEdgeHandle,
    surface: FaceSurface,
}

impl Vertex {
    /// 顶点坐标。
    pub fn position(&self) -> Point3 {
        self.position
    }

    /// 任一发出半边。
    pub fn half_edge(&self) -> Option<HalfEdgeHandle> {
        self.half_edge
    }
}

impl HalfEdge {
    /// 起始顶点。
    pub fn origin(&self) -> VertexHandle {
        self.origin
    }

    /// 下一条半边。
    pub fn next(&self) -> HalfEdgeHandle {
        self.next
    }

    /// 前一条半边。
    pub fn prev(&self) -> HalfEdgeHandle {
        self.prev
    }

    /// 所属面。
    pub fn face(&self) -> FaceHandle {
        self.face
    }

    /// 边句柄。
    pub fn edge(&self) -> EdgeHandle {
        self.edge
    }

    /// 孪生半边。
    pub fn twin(&self) -> Option<HalfEdgeHandle> {
        self.twin
    }
}

impl Face {
    /// 面环上的起始半边。
    pub fn half_edge(&self) -> HalfEdgeHandle {
        self.half_edge
    }

    /// 参数曲面信息。
    pub fn surface(&self) -> &FaceSurface {
        &self.surface
    }

    /// 平面曲面；仅当该面为平面时可用。
    pub fn plane(&self) -> PlaneSurface {
        self.surface
            .plane()
            .expect("face is not planar; plane() only available for planar faces")
    }
}

/// 壳体，包含一组面。
#[derive(Debug, Default, Clone)]
pub struct Shell {
    vertices: Vec<Vertex>,
    half_edges: Vec<HalfEdge>,
    edges: Vec<Edge>,
    faces: Vec<Face>,
    edge_lookup: HashMap<(usize, usize), HalfEdgeHandle>,
}

/// `Shell` 拓扑验证结果，用于诊断半边/边/面的一致性。
#[derive(Debug, Default)]
pub struct ShellValidationReport {
    /// 收集的错误信息；若非空则表明拓扑校验失败。
    pub errors: Vec<String>,
    /// 可选的警告信息，提示潜在的边界/半边问题。
    pub warnings: Vec<String>,
}

impl ShellValidationReport {
    /// 是否未发现致命错误。
    pub fn is_valid(&self) -> bool {
        self.errors.is_empty()
    }

    /// 记录一条拓扑错误。
    pub fn push_error(&mut self, message: impl Into<String>) {
        self.errors.push(message.into());
    }

    /// 记录一条拓扑警告（非致命）。
    pub fn push_warning(&mut self, message: impl Into<String>) {
        self.warnings.push(message.into());
    }
}

impl Shell {
    /// 创建空壳体。
    pub fn new() -> Self {
        Self::default()
    }

    /// 顶点数量。
    pub fn vertex_count(&self) -> usize {
        self.vertices.len()
    }

    /// 面数量。
    pub fn face_count(&self) -> usize {
        self.faces.len()
    }

    /// 访问顶点。
    pub fn vertex(&self, handle: VertexHandle) -> &Vertex {
        &self.vertices[handle.0]
    }

    /// 全部顶点切片。
    pub fn vertices(&self) -> &[Vertex] {
        &self.vertices
    }

    /// 访问面。
    pub fn face(&self, handle: FaceHandle) -> &Face {
        &self.faces[handle.0]
    }

    /// 遍历面集合。
    pub fn faces(&self) -> impl Iterator<Item = (FaceHandle, &Face)> {
        self.faces
            .iter()
            .enumerate()
            .map(|(idx, face)| (FaceHandle(idx), face))
    }

    /// 验证 `Shell` 拓扑（半边连通性、顶点/面引用是否越界）。
    pub fn validate(&self) -> ShellValidationReport {
        let mut report = ShellValidationReport::default();
        let half_edges_len = self.half_edges.len();
        for (idx, he) in self.half_edges.iter().enumerate() {
            if he.origin.0 >= self.vertices.len() {
                report.push_error(format!(
                    "half edge {} references unknown origin vertex {}",
                    idx, he.origin.0
                ));
            }
            if he.next.0 >= half_edges_len {
                report.push_error(format!(
                    "half edge {} has invalid next index {}",
                    idx, he.next.0
                ));
            }
            if he.prev.0 >= half_edges_len {
                report.push_error(format!(
                    "half edge {} has invalid prev index {}",
                    idx, he.prev.0
                ));
            }
            match he.twin {
                Some(twin) => {
                    if twin.0 >= half_edges_len {
                        report
                            .push_error(format!("half edge {} twin {} out of bounds", idx, twin.0));
                    }
                }
                None => {
                    report.push_warning(format!("half edge {} missing twin", idx));
                }
            }
            if he.edge.0 >= self.edges.len() {
                report.push_error(format!(
                    "half edge {} references unknown edge {}",
                    idx, he.edge.0
                ));
            }
        }
        for (idx, vertex) in self.vertices.iter().enumerate() {
            if let Some(handle) = vertex.half_edge {
                if handle.0 >= half_edges_len {
                    report.push_error(format!(
                        "vertex {} references invalid half edge {}",
                        idx, handle.0
                    ));
                }
            } else {
                report.push_warning(format!("vertex {} is isolated", idx));
            }
        }
        for (face_handle, face) in self.faces() {
            if face.half_edge.0 >= half_edges_len {
                report.push_error(format!(
                    "face {:?} loop handle {} exceeds half edge bounds",
                    face_handle, face.half_edge.0
                ));
            }
        }
        report
    }

    /// 半边列表。
    pub fn half_edges(&self) -> &[HalfEdge] {
        &self.half_edges
    }

    /// 新增顶点。
    pub fn add_vertex(&mut self, position: Point3) -> VertexHandle {
        let handle = VertexHandle(self.vertices.len());
        self.vertices.push(Vertex {
            position,
            half_edge: None,
        });
        handle
    }

    /// 通过有序顶点环创建面。
    pub fn add_face_from_loop(
        &mut self,
        vertices: &[VertexHandle],
        plane: PlaneSurface,
    ) -> Result<FaceHandle, KernelError> {
        let face_handle = self.create_face_with_surface(FaceSurface::Plane(plane));
        let first = self.add_loop_to_face(face_handle, vertices)?;
        self.faces[face_handle.0].half_edge = first;
        Ok(face_handle)
    }

    /// Adds a new face defined by an arbitrary surface and a single outer loop.
    pub fn add_face_with_surface(
        &mut self,
        vertices: &[VertexHandle],
        surface: FaceSurface,
    ) -> Result<FaceHandle, KernelError> {
        let face_handle = self.create_face_with_surface(surface);
        let first = self.add_loop_to_face(face_handle, vertices)?;
        self.faces[face_handle.0].half_edge = first;
        Ok(face_handle)
    }

    /// 通过外环与孔洞集合创建面。
    pub fn add_face_with_loops(
        &mut self,
        outer: &[VertexHandle],
        holes: &[Vec<VertexHandle>],
        plane: PlaneSurface,
    ) -> Result<FaceHandle, KernelError> {
        let face_handle = self.create_face_with_surface(FaceSurface::Plane(plane));
        let first = self.add_loop_to_face(face_handle, outer)?;
        self.faces[face_handle.0].half_edge = first;
        for hole in holes {
            self.add_loop_to_face(face_handle, hole)?;
        }
        Ok(face_handle)
    }

    /// 访问半边。
    pub fn half_edge(&self, handle: HalfEdgeHandle) -> &HalfEdge {
        &self.half_edges[handle.0]
    }

    /// 访问可变半边。
    fn half_edge_mut(&mut self, handle: HalfEdgeHandle) -> &mut HalfEdge {
        &mut self.half_edges[handle.0]
    }

    /// 半边拆分。
    pub fn split_half_edge(
        &mut self,
        handle: HalfEdgeHandle,
        position: Point3,
        tol: Tolerance,
    ) -> Result<(VertexHandle, HalfEdgeHandle, HalfEdgeHandle), HalfEdgeSplitError> {
        let twin = self
            .half_edge(handle)
            .twin
            .ok_or(HalfEdgeSplitError::MissingTwin {
                half_edge: handle.0,
            })?;

        // 原起点与终点
        let origin = self.half_edge(handle).origin;
        let dest = self.half_edge(self.half_edge(handle).next).origin;
        let dest_pos = self.vertices[dest.0].position;
        let origin_pos = self.vertices[origin.0].position;
        if tol.equals_distance((origin_pos - position).length(), 0.0)
            || tol.equals_distance((dest_pos - position).length(), 0.0)
        {
            return Err(HalfEdgeSplitError::DuplicateVertex);
        }

        let new_vertex = self.add_vertex(position);

        let old_next = self.half_edge(handle).next;
        let twin_next = self.half_edge(twin).next;
        let twin_face = self.half_edge(twin).face;
        let original_face = self.half_edge(handle).face;
        let old_edge = self.half_edge(handle).edge;
        let origin_index = origin.0;
        let dest_index = dest.0;

        // 新边
        let new_edge_handle = EdgeHandle(self.edges.len());

        // 创建 he2
        let he2_handle = HalfEdgeHandle(self.half_edges.len());
        self.half_edges.push(HalfEdge {
            origin: new_vertex,
            twin: Some(twin),
            next: old_next,
            prev: handle,
            face: original_face,
            edge: new_edge_handle,
        });

        // 创建 ht1
        let ht1_handle = HalfEdgeHandle(self.half_edges.len());
        self.half_edges.push(HalfEdge {
            origin: new_vertex,
            twin: Some(handle),
            next: twin_next,
            prev: twin,
            face: twin_face,
            edge: old_edge,
        });

        // 更新原 he
        {
            let he = self.half_edge_mut(handle);
            he.next = he2_handle;
            he.twin = Some(ht1_handle);
            he.edge = old_edge;
        }

        // 更新 he2 后续的 prev
        self.half_edge_mut(old_next).prev = he2_handle;

        // 更新 twin (作为 ht2)
        {
            let ht = self.half_edge_mut(twin);
            ht.next = ht1_handle;
            ht.twin = Some(he2_handle);
            ht.edge = new_edge_handle;
        }
        self.half_edge_mut(twin_next).prev = ht1_handle;

        // 更新新创建的半边的 twin
        self.half_edge_mut(he2_handle).twin = Some(twin);
        self.half_edge_mut(ht1_handle).twin = Some(handle);

        // 新增边
        self.edges.push(Edge::new(he2_handle));
        self.edges[old_edge.0].half_edge = handle;

        // 顶点半边指向
        self.vertices[new_vertex.0].half_edge = Some(he2_handle);

        // edge_lookup 维护
        if let Some(mapped) = self.edge_lookup.get(&(origin_index, dest_index)) {
            if *mapped == handle {
                self.edge_lookup.remove(&(origin_index, dest_index));
            }
        }
        if let Some(mapped) = self.edge_lookup.get(&(dest_index, origin_index)) {
            if *mapped == twin {
                self.edge_lookup.remove(&(dest_index, origin_index));
            }
        }
        self.edge_lookup
            .insert((origin_index, new_vertex.0), handle);
        self.edge_lookup
            .insert((new_vertex.0, origin_index), ht1_handle);
        self.edge_lookup
            .insert((new_vertex.0, dest_index), he2_handle);
        self.edge_lookup.insert((dest_index, new_vertex.0), twin);

        Ok((new_vertex, he2_handle, ht1_handle))
    }

    /// 在同一半边上按给定点序列依次拆分。
    pub fn split_half_edge_multi(
        &mut self,
        mut handle: HalfEdgeHandle,
        positions: &[Point3],
        tol: Tolerance,
    ) -> Result<Vec<(VertexHandle, HalfEdgeHandle, HalfEdgeHandle)>, HalfEdgeSplitError> {
        if positions.is_empty() {
            return Ok(Vec::new());
        }

        let origin = self.half_edge(handle).origin;
        let dest = self.half_edge(self.half_edge(handle).next).origin;
        let origin_pos = self.vertices[origin.0].position;
        let dest_pos = self.vertices[dest.0].position;
        let segment = dest_pos - origin_pos;
        let length_sq = segment.length_squared();
        if length_sq <= tol.distance * tol.distance {
            return Err(HalfEdgeSplitError::DuplicateVertex);
        }

        let mut with_param = Vec::with_capacity(positions.len());
        for &pos in positions {
            let v = pos - origin_pos;
            let t = if length_sq > 0.0 {
                (v.dot(segment)) / length_sq
            } else {
                0.0
            };
            // 确保点位于半边范围内。
            if t <= tol.distance || (1.0 - t) <= tol.distance {
                return Err(HalfEdgeSplitError::DuplicateVertex);
            }
            with_param.push((t, pos));
        }

        with_param.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());

        let mut results = Vec::with_capacity(with_param.len());
        for (_, pos) in with_param {
            let (v, h_forward, h_backward) = self.split_half_edge(handle, pos, tol)?;
            results.push((v, h_forward, h_backward));
            // 下一次拆分应在 forward 段继续。
            handle = h_forward;
        }
        Ok(results)
    }

    fn create_face_with_surface(&mut self, surface: FaceSurface) -> FaceHandle {
        let face_handle = FaceHandle(self.faces.len());
        self.faces.push(Face {
            half_edge: HalfEdgeHandle(usize::MAX),
            surface,
        });
        face_handle
    }

    fn add_loop_to_face(
        &mut self,
        face: FaceHandle,
        vertices: &[VertexHandle],
    ) -> Result<HalfEdgeHandle, KernelError> {
        if vertices.len() < 3 {
            return Err(KernelError::Topology("face requires at least 3 vertices"));
        }
        for vh in vertices {
            if vh.0 >= self.vertices.len() {
                return Err(KernelError::Topology("vertex handle out of bounds"));
            }
        }

        let mut half_edges = Vec::with_capacity(vertices.len());
        for &vh in vertices {
            let handle = HalfEdgeHandle(self.half_edges.len());
            self.half_edges.push(HalfEdge {
                origin: vh,
                twin: None,
                next: handle,
                prev: handle,
                face,
                edge: EdgeHandle(usize::MAX),
            });
            if self.vertices[vh.0].half_edge.is_none() {
                self.vertices[vh.0].half_edge = Some(handle);
            }
            half_edges.push(handle);
        }

        for i in 0..half_edges.len() {
            let current = half_edges[i];
            let next = half_edges[(i + 1) % half_edges.len()];
            let prev = half_edges[(i + half_edges.len() - 1) % half_edges.len()];
            self.half_edges[current.0].next = next;
            self.half_edges[current.0].prev = prev;
        }

        for i in 0..half_edges.len() {
            let current = half_edges[i];
            let start = vertices[i].0;
            let end = vertices[(i + 1) % vertices.len()].0;
            let key = (start, end);
            let inverse = (end, start);
            if let Some(twin) = self.edge_lookup.remove(&inverse) {
                let edge_handle = self.half_edges[twin.0].edge;
                self.half_edges[current.0].twin = Some(twin);
                self.half_edges[current.0].edge = edge_handle;
                self.half_edges[twin.0].twin = Some(current);
            } else {
                let edge_handle = EdgeHandle(self.edges.len());
                self.edges.push(Edge::new(current));
                self.half_edges[current.0].edge = edge_handle;
                self.edge_lookup.insert(key, current);
            }
        }

        Ok(half_edges[0])
    }

    /// 获取顶点位置。
    pub fn vertex_position(&self, handle: VertexHandle) -> Point3 {
        self.vertices[handle.0].position
    }

    /// 对壳体施加旋转和平移变换。
    pub fn transform(&mut self, rotation: Matrix3, translation: Vector3) {
        for vertex in &mut self.vertices {
            vertex.position = rotation * vertex.position + translation;
        }
        for face in &mut self.faces {
            face.surface.transform(rotation, translation);
        }
        self.edge_lookup.clear();
        for (index, half_edge) in self.half_edges.iter().enumerate() {
            let prev_origin = self.half_edges[half_edge.prev.0].origin.0;
            let dest = half_edge.origin.0;
            self.edge_lookup
                .insert((prev_origin, dest), HalfEdgeHandle(index));
        }
    }

    /// 遍历面环半边句柄。
    pub fn face_loop(&self, face: FaceHandle) -> Vec<HalfEdgeHandle> {
        let start = self.face(face).half_edge();
        let mut result = Vec::new();
        let mut current = start;
        loop {
            result.push(current);
            current = self.half_edge(current).next();
            if current == start {
                break;
            }
        }
        result
    }

    /// 轴对齐盒体壳体。
    pub fn axis_aligned_box(min: Point3, max: Point3) -> Result<Self, KernelError> {
        if min.x >= max.x || min.y >= max.y || min.z >= max.z {
            return Err(KernelError::Topology("invalid bounding box"));
        }
        let mut shell = Shell::new();
        let v = [
            shell.add_vertex(Point3::new(min.x, min.y, min.z)), // 0
            shell.add_vertex(Point3::new(max.x, min.y, min.z)), // 1
            shell.add_vertex(Point3::new(max.x, max.y, min.z)), // 2
            shell.add_vertex(Point3::new(min.x, max.y, min.z)), // 3
            shell.add_vertex(Point3::new(min.x, min.y, max.z)), // 4
            shell.add_vertex(Point3::new(max.x, min.y, max.z)), // 5
            shell.add_vertex(Point3::new(max.x, max.y, max.z)), // 6
            shell.add_vertex(Point3::new(min.x, max.y, max.z)), // 7
        ];

        let dx = max.x - min.x;
        let dy = max.y - min.y;
        let dz = max.z - min.z;

        // bottom (-Z)
        shell.add_face_from_loop(
            &[v[0], v[3], v[2], v[1]],
            PlaneSurface::new(
                Point3::new(min.x, min.y, min.z),
                crate::math::Vector3::new(dx, 0.0, 0.0),
                crate::math::Vector3::new(0.0, -dy, 0.0),
            )
            .unwrap(),
        )?;

        // top (+Z)
        shell.add_face_from_loop(
            &[v[4], v[5], v[6], v[7]],
            PlaneSurface::new(
                Point3::new(min.x, min.y, max.z),
                crate::math::Vector3::new(dx, 0.0, 0.0),
                crate::math::Vector3::new(0.0, dy, 0.0),
            )
            .unwrap(),
        )?;

        // front (-Y)
        shell.add_face_from_loop(
            &[v[0], v[1], v[5], v[4]],
            PlaneSurface::new(
                Point3::new(min.x, min.y, min.z),
                crate::math::Vector3::new(dx, 0.0, 0.0),
                crate::math::Vector3::new(0.0, 0.0, dz),
            )
            .unwrap(),
        )?;

        // back (+Y)
        shell.add_face_from_loop(
            &[v[3], v[7], v[6], v[2]],
            PlaneSurface::new(
                Point3::new(min.x, max.y, min.z),
                crate::math::Vector3::new(dx, 0.0, 0.0),
                crate::math::Vector3::new(0.0, 0.0, -dz),
            )
            .unwrap(),
        )?;

        // left (-X)
        shell.add_face_from_loop(
            &[v[0], v[4], v[7], v[3]],
            PlaneSurface::new(
                Point3::new(min.x, min.y, min.z),
                crate::math::Vector3::new(0.0, dy, 0.0),
                crate::math::Vector3::new(0.0, 0.0, -dz),
            )
            .unwrap(),
        )?;

        // right (+X)
        shell.add_face_from_loop(
            &[v[1], v[2], v[6], v[5]],
            PlaneSurface::new(
                Point3::new(max.x, min.y, min.z),
                crate::math::Vector3::new(0.0, dy, 0.0),
                crate::math::Vector3::new(0.0, 0.0, dz),
            )
            .unwrap(),
        )?;

        Ok(shell)
    }

    /// 计算坐标轴对齐包围盒。
    pub fn bounding_box(&self) -> Option<(Point3, Point3)> {
        self.bounding_box_box().map(|bbox| (bbox.min(), bbox.max()))
    }

    /// 返回包围盒对象。
    pub fn bounding_box_box(&self) -> Option<BoundingBox> {
        let mut bbox = BoundingBox::empty();
        for vertex in &self.vertices {
            bbox.include_point(vertex.position);
        }
        if bbox.is_empty() {
            None
        } else {
            Some(bbox)
        }
    }

    /// 判断是否为轴对齐盒体（平面六面体），返回极值点。
    pub fn as_axis_aligned_box(&self, tol: f64) -> Option<(Point3, Point3)> {
        let (min, max) = self.bounding_box()?;
        if self.face_count() != 6 || self.vertex_count() != 8 {
            return None;
        }
        for vertex in self.vertices() {
            let p = vertex.position();
            if (p.x - min.x).abs() > tol && (p.x - max.x).abs() > tol {
                return None;
            }
            if (p.y - min.y).abs() > tol && (p.y - max.y).abs() > tol {
                return None;
            }
            if (p.z - min.z).abs() > tol && (p.z - max.z).abs() > tol {
                return None;
            }
        }
        for (_, face) in self.faces() {
            let normal = face_normal(face)?;
            let nx = normal.x.abs();
            let ny = normal.y.abs();
            let nz = normal.z.abs();
            let aligned = (nx - 1.0).abs() <= tol && ny <= tol && nz <= tol
                || (ny - 1.0).abs() <= tol && nx <= tol && nz <= tol
                || (nz - 1.0).abs() <= tol && nx <= tol && ny <= tol;
            if !aligned {
                return None;
            }
        }
        Some((min, max))
    }

    /// 计算面的中心点（简单版本：使用顶点平均值）。
    pub fn face_center(&self, face: FaceHandle) -> Option<Point3> {
        let face = self.face(face);
        let mut sum = Point3::ZERO;
        let mut count = 0;

        let mut current = face.half_edge();
        let start = current;
        loop {
            let he = self.half_edge(current);
            let vertex = self.vertex(he.origin());
            sum += vertex.position();
            count += 1;

            current = he.next();
            if current == start {
                break;
            }
        }

        if count > 0 {
            Some(sum / count as f64)
        } else {
            None
        }
    }

    /// 返回面在顶点索引空间中的轮廓与孔洞。
    pub fn face_loops_indices(&self, face: FaceHandle, tol: f64) -> FaceLoopResult {
        let mut visited = HashSet::new();
        let mut loops = Vec::new();
        for (idx, he) in self.half_edges.iter().enumerate() {
            if he.face != face {
                continue;
            }
            let handle = HalfEdgeHandle(idx);
            if visited.contains(&handle) {
                continue;
            }
            let mut current = handle;
            let mut loop_edges = Vec::new();
            loop {
                visited.insert(current);
                loop_edges.push(current);
                current = self.half_edge(current).next();
                if current == handle {
                    break;
                }
            }
            loops.push(loop_edges);
        }

        let surface_plane = self.face(face).surface().plane();
        if surface_plane.is_none() {
            let mut outlines = Vec::new();
            for loop_edges in loops {
                let mut verts = Vec::new();
                for he in loop_edges {
                    let v_idx = self.half_edge(he).origin().0;
                    verts.push(v_idx);
                }
                if !verts.is_empty() {
                    outlines.push(verts);
                }
            }
            return FaceLoopResult {
                outlines,
                holes: Vec::new(),
            };
        }

        let plane = surface_plane.unwrap();
        let mut loop_infos = Vec::new();
        for loop_edges in loops {
            let mut verts = Vec::new();
            let mut points_2d = Vec::new();
            for he in &loop_edges {
                let v_idx = self.half_edge(*he).origin().0;
                verts.push(v_idx);
                let pos = self.vertex_position(VertexHandle(v_idx));
                let uv = plane.to_local(pos);
                points_2d.push(uv);
            }
            let mut area = polygon_area(&points_2d);
            if area.abs() <= tol {
                continue;
            }
            let mut vertices = verts;
            if area < 0.0 {
                vertices.reverse();
                area = -area;
            }
            loop_infos.push(LoopInfo { vertices, area });
        }

        loop_infos.sort_by(|a, b| b.area.partial_cmp(&a.area).unwrap());
        let mut outlines = Vec::new();
        let mut holes = Vec::new();
        if let Some(first) = loop_infos.first() {
            let reference_area = first.area;
            for info in loop_infos {
                if (info.area - reference_area).abs() <= tol {
                    outlines.push(info.vertices);
                } else {
                    holes.push(info.vertices);
                }
            }
        }

        FaceLoopResult { outlines, holes }
    }

    /// 计算指定面在给定偏移距离下的几何数据（目前仅处理外轮廓）。
    pub fn face_offset_geometry(
        &self,
        face: FaceHandle,
        distance: f64,
    ) -> Option<FaceOffsetGeometry> {
        let face_ref = self.face(face);
        let surface = face_ref.surface();
        let offset_surface = surface.offset(distance)?;

        let mut outline = Vec::new();
        for half_edge in self.face_loop(face) {
            let he = self.half_edge(half_edge);
            let vertex_handle = he.origin();
            let position = self.vertex(vertex_handle).position();
            let normal = surface.normal_at_point(position)?;
            outline.push((vertex_handle, position + normal * distance));
        }

        Some(FaceOffsetGeometry {
            surface: offset_surface,
            outline,
            holes: Vec::new(),
        })
    }

    #[allow(dead_code)]
    fn vertex_adjacent_faces(&self, vertex: VertexHandle) -> Option<Vec<FaceHandle>> {
        let mut faces = Vec::new();
        let mut current = self.vertex(vertex).half_edge()?;
        let start = current;
        loop {
            faces.push(self.half_edge(current).face());
            let twin = self.half_edge(current).twin()?;
            current = self.half_edge(twin).next();
            if current == start {
                break;
            }
        }
        Some(faces)
    }

    fn offset_shell_with_map(
        &self,
        distance: f64,
    ) -> Result<
        (
            Shell,
            HashMap<VertexHandle, VertexHandle>,
            HashMap<FaceHandle, FaceOffsetData>,
        ),
        KernelError,
    > {
        if self.vertex_count() == 0 {
            return Err(KernelError::Topology("shell has no vertices"));
        }
        if !distance.is_finite() {
            return Err(KernelError::Numerical("offset distance must be finite"));
        }
        if distance.abs() <= f64::EPSILON {
            let mut map = HashMap::new();
            for index in 0..self.vertex_count() {
                let handle = VertexHandle(index);
                map.insert(handle, handle);
            }
            let mut face_map = HashMap::new();
            for (face_handle, face) in self.faces() {
                face_map.insert(
                    face_handle,
                    FaceOffsetData {
                        offset_surface: face.surface().clone(),
                        normal: Vector3::ZERO,
                        signed_distance: 0.0,
                    },
                );
            }
            return Ok((self.clone(), map, face_map));
        }

        // 壳体几何中心，用于判定面法向的外向方向。
        let mut sum = Vector3::ZERO;
        for vertex in self.vertices() {
            let pos = vertex.position();
            sum += Vector3::new(pos.x, pos.y, pos.z);
        }
        let centroid_vec = sum / self.vertex_count() as f64;
        let centroid = Point3::new(centroid_vec.x, centroid_vec.y, centroid_vec.z);

        // 为每个面计算偏移曲面与外向法向。
        let mut face_data = HashMap::new();
        for (handle, face) in self.faces() {
            let face_center = self
                .face_center(handle)
                .ok_or(KernelError::Topology("face center unavailable"))?;
            let mut normal = face
                .surface()
                .normal_at_point(face_center)
                .ok_or(KernelError::Numerical("unable to compute face normal"))?;
            let direction = face_center - centroid;
            let orientation = if normal.dot(direction) >= 0.0 {
                1.0
            } else {
                -1.0
            };
            if orientation < 0.0 {
                normal = -normal;
            }
            let signed_distance = distance * orientation;
            let offset_surface =
                face.surface()
                    .offset(signed_distance)
                    .ok_or(KernelError::Topology(
                        "offset surface not supported for this face",
                    ))?;

            face_data.insert(
                handle,
                FaceOffsetData {
                    offset_surface,
                    normal,
                    signed_distance,
                },
            );
        }

        // 求解每个顶点的偏移位置：相邻偏移面的支撑平面交点或法线平均。
        let mut vertex_positions = HashMap::new();
        for index in 0..self.vertex_count() {
            let vertex_handle = VertexHandle(index);
            let mut faces = Vec::new();
            for half_edge in &self.half_edges {
                if half_edge.origin == vertex_handle {
                    if !faces.contains(&half_edge.face) {
                        faces.push(half_edge.face);
                    }
                }
            }
            if faces.is_empty() {
                return Err(KernelError::Topology(
                    "offset requires vertex with adjacent faces",
                ));
            }

            let mut ata = Matrix3::from_cols(Vector3::ZERO, Vector3::ZERO, Vector3::ZERO);
            let mut atb = Vector3::ZERO;
            let mut offset_points = Vec::new();
            let original_pos = self.vertex(vertex_handle).position();

            for fh in &faces {
                let data = face_data.get(fh).unwrap();
                let normal = data
                    .offset_surface
                    .normal_at_point(self.vertex(vertex_handle).position() + data.normal * 0.0)
                    .unwrap_or(data.normal)
                    .normalize();
                let offset_point = original_pos + normal * data.signed_distance;
                offset_points.push(offset_point);

                let constant =
                    normal.dot(Vector3::new(offset_point.x, offset_point.y, offset_point.z));
                ata += Matrix3::from_cols(normal * normal.x, normal * normal.y, normal * normal.z);
                atb += normal * constant;
            }

            let det = ata.determinant();
            if det.abs() > 1e-9 {
                let solution = ata.inverse() * atb;
                let point = Point3::new(solution.x, solution.y, solution.z);
                vertex_positions.insert(vertex_handle, point);
            } else {
                let mut avg = Point3::ZERO;
                for p in offset_points {
                    avg += p;
                }
                avg /= faces.len() as f64;
                vertex_positions.insert(vertex_handle, avg);
            }
        }

        // 构造新的壳体，并记录顶点映射。
        let mut new_shell = Shell::new();
        let mut vertex_map = HashMap::new();
        for (original, position) in &vertex_positions {
            let new_handle = new_shell.add_vertex(*position);
            vertex_map.insert(*original, new_handle);
        }

        for (handle, _face) in self.faces() {
            let data = face_data.get(&handle).unwrap();
            match &data.offset_surface {
                FaceSurface::Plane(plane) => {
                    let loop_half_edges = self.face_loop(handle);
                    let mut vertices = Vec::with_capacity(loop_half_edges.len());
                    for he in loop_half_edges {
                        let original_vertex = self.half_edge(he).origin();
                        let mapped = vertex_map.get(&original_vertex).copied().ok_or(
                            KernelError::Topology("missing mapped vertex for planar offset face"),
                        )?;
                        vertices.push(mapped);
                    }
                    new_shell
                        .add_face_from_loop(&vertices, *plane)
                        .map_err(|_| KernelError::Topology("failed to add planar offset face"))?;
                }
                other_surface => {
                    let loop_half_edges = self.face_loop(handle);
                    let mut vertices = Vec::with_capacity(loop_half_edges.len());
                    for he in loop_half_edges {
                        let original_vertex = self.half_edge(he).origin();
                        let mapped =
                            vertex_map
                                .get(&original_vertex)
                                .ok_or(KernelError::Topology(
                                    "missing mapped vertex for curved offset face",
                                ))?;
                        vertices.push(*mapped);
                    }
                    new_shell
                        .add_face_with_surface(&vertices, other_surface.clone())
                        .map_err(|_| KernelError::Topology("failed to add curved offset face"))?;
                }
            }
        }

        Ok((new_shell, vertex_map, face_data))
    }

    /// 简化版壳体偏移：仅支持完全由平面构成且闭合的壳体。
    /// 返回沿外法向偏移 `distance` 后的新壳体。
    pub fn offset_planar_shell(&self, distance: f64) -> Result<Shell, KernelError> {
        self.offset_shell_with_map(distance)
            .map(|(shell, _, _)| shell)
    }

    /// 基于内外偏移距离构造厚壳实体（仅支持平面壳体）。
    pub fn thicken_planar(
        &self,
        inner_distance: f64,
        outer_distance: f64,
    ) -> Result<Solid, KernelError> {
        if self.face_count() == 0 {
            return Err(KernelError::Topology("shell requires at least one face"));
        }
        if !inner_distance.is_finite() || !outer_distance.is_finite() {
            return Err(KernelError::Numerical("thickness distances must be finite"));
        }
        if (inner_distance - outer_distance).abs() <= f64::EPSILON {
            return Err(KernelError::Topology(
                "inner and outer distances must not be identical",
            ));
        }
        for (_, face) in self.faces() {
            if !matches!(face.surface(), FaceSurface::Plane(_)) {
                return Err(KernelError::Topology(
                    "thicken_planar currently supports planar shells only",
                ));
            }
        }

        let mut inner = inner_distance;
        let mut outer = outer_distance;
        if inner > outer {
            std::mem::swap(&mut inner, &mut outer);
        }

        let (outer_shell, outer_map, _) = self.offset_shell_with_map(outer)?;
        let (inner_shell, inner_map, _) = self.offset_shell_with_map(inner)?;

        let mut result_shell = Shell::new();

        let mut outer_vertex_to_result = Vec::with_capacity(outer_shell.vertex_count());
        for vertex in outer_shell.vertices() {
            let handle = result_shell.add_vertex(vertex.position());
            outer_vertex_to_result.push(handle);
        }
        let mut inner_vertex_to_result = Vec::with_capacity(inner_shell.vertex_count());
        for vertex in inner_shell.vertices() {
            let handle = result_shell.add_vertex(vertex.position());
            inner_vertex_to_result.push(handle);
        }

        let mut map_outer_original_to_result = HashMap::new();
        for (orig, mapped) in &outer_map {
            map_outer_original_to_result.insert(*orig, outer_vertex_to_result[mapped.0]);
        }
        let mut map_inner_original_to_result = HashMap::new();
        for (orig, mapped) in &inner_map {
            map_inner_original_to_result.insert(*orig, inner_vertex_to_result[mapped.0]);
        }

        // 复制外壳体各面。
        for (face_handle, face) in outer_shell.faces() {
            let loops = outer_shell.face_loops_indices(face_handle, 1e-8);
            if loops.outlines.len() != 1 {
                return Err(KernelError::Topology(
                    "planar face requires a single outer loop",
                ));
            }
            let plane = face.plane();
            let outline: Vec<VertexHandle> = loops.outlines[0]
                .iter()
                .map(|idx| outer_vertex_to_result[*idx])
                .collect();
            let mut hole_loops = Vec::new();
            for hole in loops.holes {
                let handles: Vec<VertexHandle> = hole
                    .iter()
                    .map(|idx| outer_vertex_to_result[*idx])
                    .collect();
                hole_loops.push(handles);
            }
            if hole_loops.is_empty() {
                result_shell
                    .add_face_from_loop(&outline, plane)
                    .map_err(|_| KernelError::Topology("failed to add outer face"))?;
            } else {
                result_shell
                    .add_face_with_loops(&outline, &hole_loops, plane)
                    .map_err(|_| KernelError::Topology("failed to add outer face with holes"))?;
            }
        }

        // 复制内壳体各面（反向以生成内壁）。
        for (face_handle, face) in inner_shell.faces() {
            let loops = inner_shell.face_loops_indices(face_handle, 1e-8);
            if loops.outlines.len() != 1 {
                return Err(KernelError::Topology(
                    "planar face requires a single outer loop",
                ));
            }
            let plane = face.plane();
            let outline: Vec<VertexHandle> = loops.outlines[0]
                .iter()
                .rev()
                .map(|idx| inner_vertex_to_result[*idx])
                .collect();
            let mut hole_loops = Vec::new();
            for hole in loops.holes {
                let handles: Vec<VertexHandle> = hole
                    .iter()
                    .rev()
                    .map(|idx| inner_vertex_to_result[*idx])
                    .collect();
                hole_loops.push(handles);
            }
            if hole_loops.is_empty() {
                result_shell
                    .add_face_from_loop(&outline, plane)
                    .map_err(|_| KernelError::Topology("failed to add inner face"))?;
            } else {
                result_shell
                    .add_face_with_loops(&outline, &hole_loops, plane)
                    .map_err(|_| KernelError::Topology("failed to add inner face with holes"))?;
            }
        }

        // 为原壳体的开边生成连接面。
        for half_edge in &self.half_edges {
            if half_edge.twin.is_some() {
                continue;
            }
            let start_orig = half_edge.origin();
            let end_orig = self.half_edge(half_edge.next).origin();

            let outer_start =
                *map_outer_original_to_result
                    .get(&start_orig)
                    .ok_or(KernelError::Topology(
                        "missing mapped vertex for outer shell connection",
                    ))?;
            let outer_end =
                *map_outer_original_to_result
                    .get(&end_orig)
                    .ok_or(KernelError::Topology(
                        "missing mapped vertex for outer shell connection",
                    ))?;
            let inner_start =
                *map_inner_original_to_result
                    .get(&start_orig)
                    .ok_or(KernelError::Topology(
                        "missing mapped vertex for inner shell connection",
                    ))?;
            let inner_end =
                *map_inner_original_to_result
                    .get(&end_orig)
                    .ok_or(KernelError::Topology(
                        "missing mapped vertex for inner shell connection",
                    ))?;

            let p0 = result_shell.vertex_position(outer_start);
            let p1 = result_shell.vertex_position(outer_end);
            let p3 = result_shell.vertex_position(inner_start);
            let u_axis = p1 - p0;
            let v_axis = p3 - p0;
            let plane = PlaneSurface::new(p0, u_axis, v_axis).ok_or(KernelError::Numerical(
                "unable to construct bridge plane from boundary edge",
            ))?;
            let vertices = [outer_end, outer_start, inner_start, inner_end];
            result_shell
                .add_face_from_loop(&vertices, plane)
                .map_err(|_| KernelError::Topology("failed to add bridge face"))?;
        }

        Solid::from_shell(result_shell)
    }

    /// 基于任意可偏移曲面生成厚壳实体。
    pub fn thicken(&self, inner_distance: f64, outer_distance: f64) -> Result<Solid, KernelError> {
        if self.face_count() == 0 {
            return Err(KernelError::Topology("shell requires at least one face"));
        }
        if !inner_distance.is_finite() || !outer_distance.is_finite() {
            return Err(KernelError::Numerical("thickness distances must be finite"));
        }
        if (inner_distance - outer_distance).abs() <= f64::EPSILON {
            return Err(KernelError::Topology(
                "inner and outer distances must not be identical",
            ));
        }

        let mut inner = inner_distance;
        let mut outer = outer_distance;
        if inner > outer {
            std::mem::swap(&mut inner, &mut outer);
        }

        let (outer_shell, outer_map, _) = self.offset_shell_with_map(outer)?;
        let (inner_shell, inner_map, _) = self.offset_shell_with_map(inner)?;

        let mut result_shell = Shell::new();

        let mut outer_vertex_to_result = Vec::with_capacity(outer_shell.vertex_count());
        for vertex in outer_shell.vertices() {
            let handle = result_shell.add_vertex(vertex.position());
            outer_vertex_to_result.push(handle);
        }
        let mut inner_vertex_to_result = Vec::with_capacity(inner_shell.vertex_count());
        for vertex in inner_shell.vertices() {
            let handle = result_shell.add_vertex(vertex.position());
            inner_vertex_to_result.push(handle);
        }

        let mut map_outer_original_to_result = HashMap::new();
        for (orig, mapped) in &outer_map {
            map_outer_original_to_result.insert(*orig, outer_vertex_to_result[mapped.0]);
        }
        let mut map_inner_original_to_result = HashMap::new();
        for (orig, mapped) in &inner_map {
            map_inner_original_to_result.insert(*orig, inner_vertex_to_result[mapped.0]);
        }

        let copy_face = |source_shell: &Shell,
                         face_handle: FaceHandle,
                         vertex_lookup: &[VertexHandle],
                         reverse: bool,
                         target_shell: &mut Shell|
         -> Result<(), KernelError> {
            let start = source_shell.face(face_handle).half_edge();
            let mut current = start;
            let mut outline = Vec::new();
            loop {
                let he = source_shell.half_edge(current);
                outline.push(vertex_lookup[he.origin().0]);
                current = source_shell.half_edge(current).next();
                if current == start {
                    break;
                }
            }
            if reverse {
                outline.reverse();
            }

            match source_shell.face(face_handle).surface() {
                FaceSurface::Plane(plane) => {
                    target_shell
                        .add_face_from_loop(&outline, *plane)
                        .map_err(|_| {
                            KernelError::Topology("failed to add planar face while thickening")
                        })?;
                    Ok(())
                }
                other_surface => {
                    target_shell
                        .add_face_with_surface(&outline, other_surface.clone())
                        .map_err(|_| {
                            KernelError::Topology("failed to add curved face while thickening")
                        })?;
                    Ok(())
                }
            }
        };

        for (face_handle, _) in outer_shell.faces() {
            copy_face(
                &outer_shell,
                face_handle,
                &outer_vertex_to_result,
                false,
                &mut result_shell,
            )?;
        }

        for (face_handle, _) in inner_shell.faces() {
            copy_face(
                &inner_shell,
                face_handle,
                &inner_vertex_to_result,
                true,
                &mut result_shell,
            )?;
        }

        // 为原壳体的开边生成连接面。
        for half_edge in &self.half_edges {
            if half_edge.twin.is_some() {
                continue;
            }
            let start_orig = half_edge.origin();
            let end_orig = self.half_edge(half_edge.next).origin();

            let outer_start =
                *map_outer_original_to_result
                    .get(&start_orig)
                    .ok_or(KernelError::Topology(
                        "missing mapped vertex for outer shell connection",
                    ))?;
            let outer_end =
                *map_outer_original_to_result
                    .get(&end_orig)
                    .ok_or(KernelError::Topology(
                        "missing mapped vertex for outer shell connection",
                    ))?;
            let inner_start =
                *map_inner_original_to_result
                    .get(&start_orig)
                    .ok_or(KernelError::Topology(
                        "missing mapped vertex for inner shell connection",
                    ))?;
            let inner_end =
                *map_inner_original_to_result
                    .get(&end_orig)
                    .ok_or(KernelError::Topology(
                        "missing mapped vertex for inner shell connection",
                    ))?;

            let p0 = result_shell.vertex_position(outer_start);
            let p1 = result_shell.vertex_position(outer_end);
            let p3 = result_shell.vertex_position(inner_start);
            let u_axis = p1 - p0;
            let v_axis = p3 - p0;
            let plane = PlaneSurface::new(p0, u_axis, v_axis).ok_or(KernelError::Numerical(
                "unable to construct bridge plane from boundary edge",
            ))?;
            let vertices = [outer_end, outer_start, inner_start, inner_end];
            result_shell
                .add_face_from_loop(&vertices, plane)
                .map_err(|_| KernelError::Topology("failed to add bridge face"))?;
        }

        Solid::from_shell(result_shell)
    }
}

fn face_normal(face: &Face) -> Option<Vector3> {
    let plane = face.plane();
    Some(plane.normal())
}

struct LoopInfo {
    vertices: Vec<usize>,
    area: f64,
}

fn polygon_area(points: &[crate::math::Point2]) -> f64 {
    if points.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..points.len() {
        let p0 = points[i];
        let p1 = points[(i + 1) % points.len()];
        sum += p0.x * p1.y - p1.x * p0.y;
    }
    0.5 * sum
}

/// 实体（可包含多个壳体）。
#[derive(Debug, Clone)]
pub struct Solid {
    shells: Vec<Shell>,
    bbox_min: Point3,
    bbox_max: Point3,
}

/// 面轮廓结果。
#[derive(Debug, Clone)]
pub struct FaceLoopResult {
    /// 面的外轮廓（每个元素是一圈顶点索引）。
    pub outlines: Vec<Vec<usize>>,
    /// 面的孔洞集合（同样按顶点索引表示）。
    pub holes: Vec<Vec<usize>>,
}

/// 面的偏移几何描述，用于后续 Shell 偏移操作。
#[derive(Debug, Clone)]
pub struct FaceOffsetGeometry {
    /// 偏移后的曲面。
    pub surface: FaceSurface,
    /// 外轮廓的偏移顶点（按原面半边顺序排列）。
    pub outline: Vec<(VertexHandle, Point3)>,
    /// 孔洞偏移顶点（暂未支持，保留占位）。
    pub holes: Vec<Vec<(VertexHandle, Point3)>>,
}

#[derive(Debug, Clone)]
struct FaceOffsetData {
    offset_surface: FaceSurface,
    normal: Vector3,
    signed_distance: f64,
}

impl Solid {
    /// 由壳体集合构造实体。
    pub fn from_shells(shells: Vec<Shell>) -> Result<Self, KernelError> {
        if shells.is_empty() {
            return Err(KernelError::Topology("solid requires at least one shell"));
        }
        let mut bbox = BoundingBox::empty();
        for shell in &shells {
            let shell_bbox = shell
                .bounding_box_box()
                .ok_or(KernelError::Topology("shell has no vertices"))?;
            bbox.include_box(&shell_bbox);
        }
        if bbox.is_empty() {
            return Err(KernelError::Topology("solid has empty bounding box"));
        }
        let bbox_min = bbox.min();
        let bbox_max = bbox.max();
        Ok(Self {
            shells,
            bbox_min,
            bbox_max,
        })
    }

    /// 由单一壳体构造实体。
    pub fn from_shell(shell: Shell) -> Result<Self, KernelError> {
        Self::from_shells(vec![shell])
    }

    /// 轴对齐盒体。
    pub fn axis_aligned_box(min: Point3, max: Point3) -> Result<Self, KernelError> {
        let shell = Shell::axis_aligned_box(min, max)?;
        Self::from_shell(shell)
    }

    /// 包围盒。
    pub fn bounding_box(&self) -> (Point3, Point3) {
        (self.bbox_min, self.bbox_max)
    }

    /// 包围盒对象。
    pub fn bounding_box_box(&self) -> BoundingBox {
        let mut bbox = BoundingBox::empty();
        bbox.include_point(self.bbox_min);
        bbox.include_point(self.bbox_max);
        bbox
    }

    /// 返回全部壳体。
    pub fn shells(&self) -> &[Shell] {
        &self.shells
    }

    /// 主壳体（第一个）。
    pub fn primary_shell(&self) -> &Shell {
        &self.shells[0]
    }

    /// 消耗实体并返回壳体集合。
    pub fn into_shells(self) -> Vec<Shell> {
        self.shells
    }

    /// 对实体施加旋转和平移。
    pub fn transform(&mut self, rotation: Matrix3, translation: Vector3) {
        for shell in &mut self.shells {
            shell.transform(rotation, translation);
        }
        self.update_bounding_box();
    }

    fn update_bounding_box(&mut self) {
        let mut bbox = BoundingBox::empty();
        for shell in &self.shells {
            if let Some(shell_bbox) = shell.bounding_box_box() {
                bbox.include_box(&shell_bbox);
            }
        }
        if bbox.is_empty() {
            self.bbox_min = Point3::ZERO;
            self.bbox_max = Point3::ZERO;
        } else {
            self.bbox_min = bbox.min();
            self.bbox_max = bbox.max();
        }
    }

    /// 判断点是否在实体内部（使用射线投射算法）。
    ///
    /// 算法思路：
    /// 1. 找到一个面的中心点，使得从测试点到该点的射线不与Shell相交
    /// 2. 如果找到这样的点，检查射线方向与面的法向量的关系来判断点是否在内部
    pub fn contains_point(&self, point: Point3, tol: Tolerance) -> bool {
        // 先检查点是否在包围盒内
        let bbox = self.bounding_box_box();
        if !bbox.contains_point(point, tol.distance) {
            return false;
        }

        // 使用主壳体进行测试
        self.primary_shell().contains_point(point, tol)
    }
}

impl Shell {
    /// 判断点是否在壳体内部（使用射线投射算法）。
    ///
    /// 简化版本：找到第一个面的中心点，检查射线方向与面的法向量关系。
    pub fn contains_point(&self, point: Point3, tol: Tolerance) -> bool {
        // 若壳体可识别为轴对齐盒体，则直接做范围判定，避免射线算法误判
        if let Some((min, max)) = self.as_axis_aligned_box(tol.distance) {
            let eps = tol.distance;
            let inside_x = point.x >= min.x - eps && point.x <= max.x + eps;
            let inside_y = point.y >= min.y - eps && point.y <= max.y + eps;
            let inside_z = point.z >= min.z - eps && point.z <= max.z + eps;
            if inside_x && inside_y && inside_z {
                return true;
            }
        }

        // 遍历所有面，找到一个合适的面中心点
        for (face_handle, face) in self.faces() {
            // 获取面的中心点
            if let Some(face_center) = self.face_center(face_handle) {
                let direction = face_center - point;
                let dir_len = direction.length();

                // 如果方向太短，跳过
                if dir_len < tol.distance {
                    continue;
                }

                let dir_normalized = direction / dir_len;

                // 简化：假设射线不与Shell相交（更完整的实现需要检查射线与所有面的交点）
                // 对于平面面，检查点积符号
                if let Some(plane) = face.surface().plane() {
                    let normal = plane.normal();
                    let dot = normal.dot(dir_normalized);

                    // 如果法向量与方向向量的点积为正，说明点在外侧
                    // 如果为负，说明点在内侧
                    // 使用容差判断
                    if dot.abs() > tol.angle {
                        return dot < 0.0; // 点在内部当且仅当方向与法向量相反
                    }
                }
            }
        }

        // 如果没有找到合适的面，使用包围盒中心作为参考
        if let Some(bbox) = self.bounding_box_box() {
            let bbox_center = bbox.center();
            let direction = bbox_center - point;
            let dir_len = direction.length();

            if dir_len > tol.distance {
                // 使用第一个面的法向量来判断
                if let Some((_, face)) = self.faces().next() {
                    if let Some(plane) = face.surface().plane() {
                        let normal = plane.normal();
                        let dir_normalized = direction / dir_len;
                        let dot = normal.dot(dir_normalized);
                        if dot.abs() > tol.angle {
                            return dot < 0.0;
                        }
                    }
                }
            }
        }

        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::{
        conical::ConicalSurface, cylindrical::CylindricalSurface, plane::PlaneSurface,
    };
    use crate::math::Point2;
    use approx::assert_abs_diff_eq;
    fn square_shell() -> Shell {
        let mut shell = Shell::new();
        let v0 = shell.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let v1 = shell.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let v2 = shell.add_vertex(Point3::new(1.0, 1.0, 0.0));
        let v3 = shell.add_vertex(Point3::new(0.0, 1.0, 0.0));
        let plane = PlaneSurface::from_normal(
            Point3::new(0.5, 0.5, 0.0),
            crate::math::Vector3::new(0.0, 0.0, 1.0),
        )
        .unwrap();
        shell.add_face_from_loop(&[v0, v1, v2, v3], plane).unwrap();

        let plane_back = PlaneSurface::from_normal(
            Point3::new(0.5, 0.5, 0.0),
            crate::math::Vector3::new(0.0, 0.0, -1.0),
        )
        .unwrap();
        shell
            .add_face_from_loop(&[v3, v2, v1, v0], plane_back)
            .unwrap();
        shell
    }

    fn split_box_shell() -> Shell {
        let mut shell = Shell::new();
        let v0 = shell.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let v1 = shell.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let v2 = shell.add_vertex(Point3::new(1.0, 1.0, 0.0));
        let v3 = shell.add_vertex(Point3::new(0.0, 1.0, 0.0));
        let v4 = shell.add_vertex(Point3::new(0.0, 0.0, 1.0));
        let v5 = shell.add_vertex(Point3::new(1.0, 0.0, 1.0));
        let v6 = shell.add_vertex(Point3::new(1.0, 1.0, 1.0));
        let v7 = shell.add_vertex(Point3::new(0.0, 1.0, 1.0));

        // bottom (-Z)
        let bottom = PlaneSurface::new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, -1.0, 0.0),
        )
        .unwrap();
        shell.add_face_from_loop(&[v0, v3, v2, v1], bottom).unwrap();

        // top (+Z) split into two triangles
        let top = PlaneSurface::new(
            Point3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        shell.add_face_from_loop(&[v4, v5, v6], top).unwrap();
        shell.add_face_from_loop(&[v4, v6, v7], top).unwrap();

        // front (-Y) split into two triangles
        let front = PlaneSurface::new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
        )
        .unwrap();
        shell.add_face_from_loop(&[v0, v1, v5], front).unwrap();
        shell.add_face_from_loop(&[v0, v5, v4], front).unwrap();

        // back (+Y)
        let back = PlaneSurface::new(
            Point3::new(0.0, 1.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, -1.0),
        )
        .unwrap();
        shell.add_face_from_loop(&[v3, v7, v6, v2], back).unwrap();

        // left (-X)
        let left = PlaneSurface::new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, -1.0),
        )
        .unwrap();
        shell.add_face_from_loop(&[v0, v4, v7, v3], left).unwrap();

        // right (+X)
        let right = PlaneSurface::new(
            Point3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
        )
        .unwrap();
        shell.add_face_from_loop(&[v1, v2, v6, v5], right).unwrap();

        shell
    }

    #[test]
    fn shell_validate_reports_invalid_half_edge_indices() {
        let mut shell = square_shell();
        let invalid_handle = HalfEdgeHandle(shell.half_edges.len());
        shell.half_edges[0].next = invalid_handle;
        let report = shell.validate();
        assert!(
            !report.is_valid(),
            "validation should fail when half-edge next is out of bounds"
        );
        assert!(
            report
                .errors
                .iter()
                .any(|msg| msg.contains("invalid next index")),
            "error should mention invalid next index"
        );
    }

    #[test]
    fn shell_validate_reports_invalid_vertex_reference() {
        let mut shell = square_shell();
        shell.vertices[0].half_edge = Some(HalfEdgeHandle(shell.half_edges.len()));
        let report = shell.validate();
        assert!(
            !report.is_valid(),
            "validation should fail when vertex references missing half-edge"
        );
        assert!(
            report
                .errors
                .iter()
                .any(|msg| msg.contains("vertex 0 references invalid half edge")),
            "error should mention invalid half-edge reference"
        );
    }

    #[test]
    fn face_surface_offset_plane_and_cylinder() {
        let plane = PlaneSurface::from_normal(Point3::ZERO, Vector3::Z).unwrap();
        let offset_plane = FaceSurface::Plane(plane).offset(1.0).expect("plane offset");
        match offset_plane {
            FaceSurface::Plane(p) => {
                let proj = p.project(Point3::ZERO);
                assert!((proj.distance - -1.0).abs() < 1e-9);
            }
            _ => panic!("expected plane"),
        }

        let base_plane = PlaneSurface::new(Point3::ZERO, Vector3::X, Vector3::Y).unwrap();
        let cylinder = CylindricalSurface::new(base_plane, 2.0, Vector3::Z).unwrap();
        let offset_cyl = FaceSurface::Cylindrical(cylinder)
            .offset(1.0)
            .expect("cylinder offset");
        match offset_cyl {
            FaceSurface::Cylindrical(cyl) => {
                assert!((cyl.radius() - 3.0).abs() < 1e-9);
            }
            _ => panic!("expected cylinder"),
        }
    }

    #[test]
    fn face_surface_offset_cone() {
        let base_plane = PlaneSurface::new(Point3::ZERO, Vector3::X, Vector3::Y).unwrap();
        let cone = ConicalSurface::new(
            Point3::ZERO,
            Vector3::Z,
            base_plane,
            std::f64::consts::FRAC_PI_4,
        )
        .unwrap();
        let offset = FaceSurface::Conical(cone).offset(0.5).expect("cone offset");
        match offset {
            FaceSurface::Conical(cone_offset) => {
                let sin_a = std::f64::consts::FRAC_PI_4.sin();
                let expected = Point3::new(0.0, 0.0, -0.5 / sin_a);
                assert!((cone_offset.apex() - expected).length() < 1e-9);
            }
            _ => panic!("expected conical"),
        }
    }

    #[test]
    fn face_surface_parameter_of_point_plane() {
        let plane = PlaneSurface::from_normal(Point3::ZERO, Vector3::Z).unwrap();
        let surface = FaceSurface::Plane(plane);
        let uv = Point2::new(0.25, -0.5);
        let point = plane.to_world(uv);
        let recovered = surface.parameter_of_point(point).expect("uv");
        assert!((recovered.x - uv.x).abs() < 1e-9);
        assert!((recovered.y - uv.y).abs() < 1e-9);
        let normal = surface.normal_at_point(point).expect("normal");
        assert!((normal - Vector3::Z).length() < 1e-9);
    }

    #[test]
    fn face_surface_parameter_of_point_cylinder() {
        let base_plane = PlaneSurface::new(Point3::ZERO, Vector3::X, Vector3::Y).unwrap();
        let cylinder = CylindricalSurface::new(base_plane, 3.0, Vector3::Z).unwrap();
        let surface = FaceSurface::Cylindrical(cylinder);
        let uv = Point2::new(std::f64::consts::FRAC_PI_3, 1.2);
        let point = surface.as_parametric().evaluate(uv);
        let recovered = surface.parameter_of_point(point).expect("uv");
        assert!((recovered.x - uv.x).abs() < 1e-9);
        assert!((recovered.y - uv.y).abs() < 1e-9);
        let normal = surface.normal_at_point(point).expect("normal");
        let expected = surface.as_parametric().normal(uv);
        assert!((normal - expected).length() < 1e-9);
    }

    #[test]
    fn face_surface_parameter_of_point_cone() {
        let base_plane = PlaneSurface::new(Point3::ZERO, Vector3::X, Vector3::Y).unwrap();
        let cone = ConicalSurface::new(
            Point3::ZERO,
            Vector3::Z,
            base_plane,
            std::f64::consts::FRAC_PI_6,
        )
        .unwrap();
        let surface = FaceSurface::Conical(cone);
        let uv = Point2::new(std::f64::consts::FRAC_PI_2, 2.0);
        let point = surface.as_parametric().evaluate(uv);
        let recovered = surface.parameter_of_point(point).expect("uv");
        assert!((recovered.x - uv.x).abs() < 1e-9);
        assert!((recovered.y - uv.y).abs() < 1e-9);
        let normal = surface.normal_at_point(point).expect("normal");
        let expected = surface.as_parametric().normal(uv);
        assert!((normal - expected).length() < 1e-9);
    }

    #[test]
    fn face_offset_geometry_matches_normals() {
        let shell = Shell::axis_aligned_box(Point3::ZERO, Point3::new(1.0, 1.0, 1.0)).unwrap();
        let face = FaceHandle(0);
        let distance = 0.2;
        let original_plane = shell.face(face).plane();
        let FaceOffsetGeometry {
            surface,
            outline,
            holes,
        } = shell
            .face_offset_geometry(face, distance)
            .expect("offset geometry");
        assert!(holes.is_empty());
        if let FaceSurface::Plane(plane) = surface {
            let origin = plane.origin();
            let base_origin = original_plane.origin();
            assert!((origin - (base_origin + original_plane.normal() * distance)).length() < 1e-9);
        } else {
            panic!("expected plane surface for box face");
        }

        let original_face = shell.face(face);
        for (vertex_handle, point) in outline {
            let origin = shell.vertex_position(vertex_handle);
            let normal = original_face
                .surface()
                .normal_at_point(origin)
                .expect("normal");
            let expected = origin + normal * distance;
            assert!((point - expected).length() < 1e-9);
        }
    }

    #[test]
    fn planar_shell_offset_box() {
        let shell = Shell::axis_aligned_box(Point3::ZERO, Point3::new(1.0, 1.0, 1.0)).unwrap();
        let offset = shell.offset_planar_shell(0.2).expect("offset shell");
        let (min, max) = offset.bounding_box().expect("bbox");
        assert!((min.x + 0.2).abs() < 1e-9);
        assert!((min.y + 0.2).abs() < 1e-9);
        assert!((min.z + 0.2).abs() < 1e-9);
        assert!((max.x - 1.2).abs() < 1e-9);
        assert!((max.y - 1.2).abs() < 1e-9);
        assert!((max.z - 1.2).abs() < 1e-9);
    }

    #[test]
    fn planar_shell_offset_box_negative() {
        let shell = Shell::axis_aligned_box(Point3::ZERO, Point3::new(1.0, 1.0, 1.0)).unwrap();
        let offset = shell.offset_planar_shell(-0.1).expect("offset shell");
        let (min, max) = offset.bounding_box().expect("bbox");
        assert!((min.x - 0.1).abs() < 1e-9);
        assert!((min.y - 0.1).abs() < 1e-9);
        assert!((min.z - 0.1).abs() < 1e-9);
        assert!((max.x - 0.9).abs() < 1e-9);
        assert!((max.y - 0.9).abs() < 1e-9);
        assert!((max.z - 0.9).abs() < 1e-9);
    }

    #[test]
    fn planar_shell_offset_zero_returns_clone() {
        let shell = Shell::axis_aligned_box(Point3::ZERO, Point3::new(2.0, 3.0, 4.0)).unwrap();
        let offset = shell.offset_planar_shell(0.0).expect("offset shell");
        let (min, max) = offset.bounding_box().expect("bbox");
        let (orig_min, orig_max) = shell.bounding_box().expect("orig bbox");
        assert_eq!(min, orig_min);
        assert_eq!(max, orig_max);
        assert_eq!(offset.face_count(), shell.face_count());
        assert_eq!(offset.vertex_count(), shell.vertex_count());
    }

    #[test]
    fn planar_shell_offset_non_finite_distance_is_error() {
        let shell = Shell::axis_aligned_box(Point3::ZERO, Point3::new(1.0, 1.0, 1.0)).unwrap();
        let err = shell.offset_planar_shell(f64::NAN).unwrap_err();
        assert!(matches!(err, KernelError::Numerical(_)));
        let err = shell.offset_planar_shell(f64::INFINITY).unwrap_err();
        assert!(matches!(err, KernelError::Numerical(_)));
    }

    #[test]
    fn planar_shell_offset_split_faces() {
        let shell = split_box_shell();
        assert_eq!(shell.vertex_count(), 8);
        assert_eq!(shell.face_count(), 8);
        let offset = shell.offset_planar_shell(0.15).expect("offset shell");
        let (min, max) = offset.bounding_box().expect("bbox");
        assert!((min.x + 0.15).abs() < 1e-9);
        assert!((min.y + 0.15).abs() < 1e-9);
        assert!((min.z + 0.15).abs() < 1e-9);
        assert!((max.x - 1.15).abs() < 1e-9);
        assert!((max.y - 1.15).abs() < 1e-9);
        assert!((max.z - 1.15).abs() < 1e-9);
    }

    #[test]
    fn planar_shell_thicken_rectangular_plate() {
        let mut shell = Shell::new();
        let v0 = shell.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let v1 = shell.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let v2 = shell.add_vertex(Point3::new(1.0, 1.0, 0.0));
        let v3 = shell.add_vertex(Point3::new(0.0, 1.0, 0.0));
        let plane = PlaneSurface::new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        shell
            .add_face_from_loop(&[v0, v1, v2, v3], plane)
            .expect("add face");

        let solid = shell
            .thicken_planar(0.0, 0.2)
            .expect("thicken rectangular plate");
        assert_eq!(solid.shells().len(), 1);
        let primary = solid.primary_shell();
        assert_eq!(primary.face_count(), 6);
        assert!(primary.half_edges().iter().all(|he| he.twin.is_some()));

        let (min, max) = solid.bounding_box();
        assert_abs_diff_eq!(min.x, 0.0, epsilon = 1e-9);
        assert_abs_diff_eq!(min.y, 0.0, epsilon = 1e-9);
        assert_abs_diff_eq!(min.z, 0.0, epsilon = 1e-9);
        assert_abs_diff_eq!(max.x, 1.0, epsilon = 1e-9);
        assert_abs_diff_eq!(max.y, 1.0, epsilon = 1e-9);
        assert_abs_diff_eq!(max.z, 0.2, epsilon = 1e-9);
    }

    #[test]
    fn planar_shell_thicken_symmetric() {
        let mut shell = Shell::new();
        let v0 = shell.add_vertex(Point3::new(-0.5, -0.5, 0.0));
        let v1 = shell.add_vertex(Point3::new(0.5, -0.5, 0.0));
        let v2 = shell.add_vertex(Point3::new(0.5, 0.5, 0.0));
        let v3 = shell.add_vertex(Point3::new(-0.5, 0.5, 0.0));
        let plane = PlaneSurface::new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        shell
            .add_face_from_loop(&[v0, v1, v2, v3], plane)
            .expect("add face");

        let solid = shell
            .thicken_planar(-0.1, 0.1)
            .expect("thicken symmetric plate");
        let (min, max) = solid.bounding_box();
        assert_abs_diff_eq!(min.z, -0.1, epsilon = 1e-9);
        assert_abs_diff_eq!(max.z, 0.1, epsilon = 1e-9);
    }

    #[test]
    fn generic_thicken_matches_planar() {
        let mut shell = Shell::new();
        let v0 = shell.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let v1 = shell.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let v2 = shell.add_vertex(Point3::new(1.0, 1.0, 0.0));
        let v3 = shell.add_vertex(Point3::new(0.0, 1.0, 0.0));
        let plane = PlaneSurface::new(Point3::new(0.0, 0.0, 0.0), Vector3::X, Vector3::Y).unwrap();
        shell
            .add_face_from_loop(&[v0, v1, v2, v3], plane)
            .expect("add face");

        let planar = shell.thicken_planar(0.0, 0.2).expect("planar thickening");
        let generic = shell.thicken(0.0, 0.2).expect("generic thickening");

        assert_eq!(
            planar.primary_shell().face_count(),
            generic.primary_shell().face_count()
        );
        assert_eq!(
            planar.primary_shell().vertex_count(),
            generic.primary_shell().vertex_count()
        );
        let (pmin, pmax) = planar.bounding_box();
        let (gmin, gmax) = generic.bounding_box();
        assert_abs_diff_eq!(pmin.x, gmin.x, epsilon = 1e-9);
        assert_abs_diff_eq!(pmin.y, gmin.y, epsilon = 1e-9);
        assert_abs_diff_eq!(pmin.z, gmin.z, epsilon = 1e-9);
        assert_abs_diff_eq!(pmax.x, gmax.x, epsilon = 1e-9);
        assert_abs_diff_eq!(pmax.y, gmax.y, epsilon = 1e-9);
        assert_abs_diff_eq!(pmax.z, gmax.z, epsilon = 1e-9);
    }

    #[test]
    fn split_half_edge_updates_topology() {
        let mut shell = square_shell();
        let tol = Tolerance::default();

        // 选择第一个半边
        let handle = HalfEdgeHandle(0);
        let position = Point3::new(0.5, 0.0, 0.0);
        let (new_vertex, he2, ht1) = shell
            .split_half_edge(handle, position, tol)
            .expect("split succeeds");

        let diff = shell.vertex_position(new_vertex) - position;
        assert!(diff.length() <= 1e-12);
        let he = shell.half_edge(handle);
        let he_next = shell.half_edge(he.next);
        assert_eq!(he_next.origin, new_vertex);
        let twin = shell.half_edge(he.twin.unwrap());
        assert_eq!(twin.origin, new_vertex);
        assert_eq!(shell.half_edge(he2).origin, new_vertex);
        assert_eq!(shell.half_edge(ht1).origin, new_vertex);
    }

    #[test]
    fn split_half_edge_multi_sorts_and_splits() {
        let mut shell = square_shell();
        let tol = Tolerance::default();
        let handle = HalfEdgeHandle(0);
        let positions = [Point3::new(0.75, 0.0, 0.0), Point3::new(0.25, 0.0, 0.0)];

        let results = shell
            .split_half_edge_multi(handle, &positions, tol)
            .expect("multi split");
        assert_eq!(results.len(), 2);

        let first = shell.vertex_position(results[0].0);
        let second = shell.vertex_position(results[1].0);
        assert!((first.x - 0.25).abs() <= 1e-12);
        assert!((second.x - 0.75).abs() <= 1e-12);

        // 确认半边链路顺序：原始起点 -> first -> second -> 原终点
        let h0 = handle;
        let h1 = results[0].1;
        let mid1 = shell.half_edge(h0).next();
        let mid2 = shell.half_edge(h1).next();
        assert_eq!(shell.half_edge(mid1).origin(), results[0].0);
        assert_eq!(shell.half_edge(mid2).origin(), results[1].0);
        // 最终 forward 半边应仍指向原终点。
        let final_dest = shell
            .half_edge(shell.half_edge(results[1].1).next())
            .origin();
        let dest_pos = shell.vertex_position(final_dest);
        assert!((dest_pos.x - 1.0).abs() <= 1e-12);
    }

    #[test]
    fn split_half_edge_multi_rejects_endpoints() {
        let mut shell = square_shell();
        let tol = Tolerance::default();
        let handle = HalfEdgeHandle(0);
        let positions = [Point3::new(0.0, 0.0, 0.0)];
        let err = shell
            .split_half_edge_multi(handle, &positions, tol)
            .expect_err("duplicate vertex");
        matches!(err, HalfEdgeSplitError::DuplicateVertex);
    }

    #[test]
    fn shell_transform_updates_vertices_and_lookup() {
        let mut shell =
            Shell::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0))
                .expect("shell");
        let rotation = Matrix3::from_rotation_z(std::f64::consts::FRAC_PI_2);
        let translation = Vector3::new(1.0, 0.0, 0.0);
        shell.transform(rotation, translation);

        let v0 = shell.vertex_position(VertexHandle(0));
        assert!((v0.x - 1.0).abs() <= 1e-12);
        assert!((v0.y - 0.0).abs() <= 1e-12);

        let face = shell.face(FaceHandle(0));
        let normal = face.plane().normal();
        assert!((normal.x - 0.0).abs() <= 1e-12);
        assert!((normal.y - 0.0).abs() <= 1e-12);
        assert!((normal.z - (-1.0)).abs() <= 1e-12);

        assert!(shell.edge_lookup.contains_key(&(0, 1)));
    }

    #[test]
    fn solid_transform_recomputes_bbox() {
        let mut solid =
            Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 2.0, 3.0))
                .expect("solid");
        let rotation = Matrix3::from_rotation_x(std::f64::consts::FRAC_PI_2);
        let translation = Vector3::new(0.0, 5.0, 0.0);
        solid.transform(rotation, translation);
        let (min, max) = solid.bounding_box();
        let shell = solid.primary_shell();
        let mut computed_min = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let mut computed_max = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for vertex in shell.vertices() {
            let pos = vertex.position();
            computed_min.x = computed_min.x.min(pos.x);
            computed_min.y = computed_min.y.min(pos.y);
            computed_min.z = computed_min.z.min(pos.z);
            computed_max.x = computed_max.x.max(pos.x);
            computed_max.y = computed_max.y.max(pos.y);
            computed_max.z = computed_max.z.max(pos.z);
        }
        assert!((min - computed_min).length() <= 1e-12);
        assert!((max - computed_max).length() <= 1e-12);
    }
}

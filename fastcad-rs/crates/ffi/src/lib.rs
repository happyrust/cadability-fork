#![allow(clippy::missing_safety_doc)]

use std::{
    collections::HashMap,
    ffi::{c_char, CString},
    panic::{self, UnwindSafe},
    ptr,
    sync::{
        atomic::{AtomicU64, Ordering},
        Mutex, OnceLock,
    },
};

use fastcad_core::{
    boolean::{boolean_operation, BooleanOperation},
    brep::{Shell, Solid},
    error::KernelError,
    geometry::plane::PlaneSurface,
    math::{Point3, Vector3},
    solid_to_obj, solid_to_trimesh,
    tolerance::Tolerance,
};
use serde::{Deserialize, Serialize};

/// Solid 句柄类型。
pub type FcSolidHandle = u64;

/// 布尔运算操作常量。
pub const FCDR_BOOLEAN_UNION: u32 = 0;
pub const FCDR_BOOLEAN_INTERSECTION: u32 = 1;
pub const FCDR_BOOLEAN_DIFFERENCE: u32 = 2;

const CAP_BOOLEAN: u64 = 1 << 0;
const CAP_CONTAINS_POINT: u64 = 1 << 1;
const CAP_MAKE_AABB: u64 = 1 << 2;
const CAP_IMPORT_TRIMESH: u64 = 1 << 3;

static VERSION_BYTES: &[u8] = b"fastcad-ffi 0.1.0\0";
static NEXT_HANDLE: AtomicU64 = AtomicU64::new(1);
static SOLID_TABLE: OnceLock<Mutex<HashMap<FcSolidHandle, SolidSlot>>> = OnceLock::new();

fn solid_table() -> &'static Mutex<HashMap<FcSolidHandle, SolidSlot>> {
    SOLID_TABLE.get_or_init(|| Mutex::new(HashMap::new()))
}

#[derive(Clone)]
struct SolidSlot(Solid);

unsafe impl Send for SolidSlot {}
unsafe impl Sync for SolidSlot {}

#[repr(C)]
#[allow(non_camel_case_types)]
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum FcStatusCode {
    FC_STATUS_OK = 0,
    FC_STATUS_INVALID_ARGUMENT = 1,
    FC_STATUS_NOT_FOUND = 2,
    FC_STATUS_KERNEL_ERROR = 3,
    FC_STATUS_PANIC = 0xFFFF,
}

#[repr(C)]
#[derive(Debug)]
pub struct FcStatus {
    pub code: FcStatusCode,
    pub message: *const c_char,
}

impl Default for FcStatus {
    fn default() -> Self {
        Self {
            code: FcStatusCode::FC_STATUS_OK,
            message: ptr::null(),
        }
    }
}

#[repr(C)]
#[derive(Debug, Copy, Clone)]
pub struct FcPoint3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl From<FcPoint3> for Point3 {
    fn from(value: FcPoint3) -> Self {
        Point3::new(value.x, value.y, value.z)
    }
}

#[repr(C)]
#[derive(Debug, Copy, Clone)]
pub struct FcTolerance {
    pub distance: f64,
    pub angle: f64,
}

impl Default for FcTolerance {
    fn default() -> Self {
        Self {
            distance: 1e-9,
            angle: 1e-9,
        }
    }
}

impl From<FcTolerance> for Tolerance {
    fn from(value: FcTolerance) -> Self {
        Tolerance::with_values(value.distance, value.angle)
    }
}

#[repr(C)]
#[derive(Debug, Copy, Clone)]
pub struct FcBuffer {
    pub data: *const u8,
    pub len: usize,
    pub capacity: usize,
}

impl FcBuffer {
    const EMPTY: Self = Self {
        data: ptr::null(),
        len: 0,
        capacity: 0,
    };
}

enum FfiError {
    InvalidInput(&'static str),
    NotFound(FcSolidHandle),
    Kernel(KernelError),
    Serialization(String),
}

impl From<KernelError> for FfiError {
    fn from(value: KernelError) -> Self {
        Self::Kernel(value)
    }
}

type FfiResult<T> = Result<T, FfiError>;

fn update_status(status: *mut FcStatus, code: FcStatusCode, message: Option<String>) {
    if status.is_null() {
        return;
    }

    unsafe {
        (*status).code = code;
        if code == FcStatusCode::FC_STATUS_OK {
            (*status).message = ptr::null();
        } else if let Some(msg) = message {
            (*status).message = CString::new(msg)
                .map(CString::into_raw)
                .unwrap_or(ptr::null_mut());
        } else {
            (*status).message = ptr::null();
        }
    }
}

fn insert_solid(solid: Solid) -> FcSolidHandle {
    let handle = NEXT_HANDLE.fetch_add(1, Ordering::Relaxed);
    solid_table()
        .lock()
        .expect("solid table poisoned")
        .insert(handle, SolidSlot(solid));
    handle
}

fn remove_solid(handle: FcSolidHandle) {
    solid_table()
        .lock()
        .expect("solid table poisoned")
        .remove(&handle);
}

fn ensure_solid(handle: FcSolidHandle) -> FfiResult<Solid> {
    if handle == 0 {
        return Err(FfiError::InvalidInput("solid handle must not be zero"));
    }

    solid_table()
        .lock()
        .expect("solid table poisoned")
        .get(&handle)
        .cloned()
        .map(|slot| slot.0)
        .ok_or(FfiError::NotFound(handle))
}

fn combine_solids(solids: Vec<Solid>) -> Result<Solid, KernelError> {
    let mut shells = Vec::new();
    for solid in solids {
        shells.extend(solid.into_shells());
    }
    Solid::from_shells(shells)
}

fn decode_boolean_operation(op: u32) -> FfiResult<BooleanOperation> {
    match op {
        FCDR_BOOLEAN_UNION => Ok(BooleanOperation::Union),
        FCDR_BOOLEAN_INTERSECTION => Ok(BooleanOperation::Intersection),
        FCDR_BOOLEAN_DIFFERENCE => Ok(BooleanOperation::Difference),
        _ => Err(FfiError::InvalidInput("unknown boolean operation")),
    }
}

fn run_with_status<T, F>(status: *mut FcStatus, op: F) -> Option<T>
where
    F: FnOnce() -> FfiResult<T> + UnwindSafe,
{
    match panic::catch_unwind(op) {
        Ok(Ok(value)) => {
            update_status(status, FcStatusCode::FC_STATUS_OK, None);
            Some(value)
        }
        Ok(Err(error)) => {
            match error {
                FfiError::InvalidInput(msg) => {
                    update_status(
                        status,
                        FcStatusCode::FC_STATUS_INVALID_ARGUMENT,
                        Some(msg.into()),
                    );
                }
                FfiError::NotFound(handle) => {
                    update_status(
                        status,
                        FcStatusCode::FC_STATUS_NOT_FOUND,
                        Some(format!("unknown solid handle {}", handle)),
                    );
                }
                FfiError::Kernel(err) => {
                    update_status(
                        status,
                        FcStatusCode::FC_STATUS_KERNEL_ERROR,
                        Some(err.to_string()),
                    );
                }
                FfiError::Serialization(msg) => {
                    update_status(status, FcStatusCode::FC_STATUS_KERNEL_ERROR, Some(msg));
                }
            }
            None
        }
        Err(_) => {
            update_status(
                status,
                FcStatusCode::FC_STATUS_PANIC,
                Some("kernel panicked during operation".into()),
            );
            None
        }
    }
}

/// 返回 FFI 版本字符串。
#[no_mangle]
pub extern "C" fn fcdr_version_string() -> *const c_char {
    VERSION_BYTES.as_ptr().cast()
}

/// 返回当前支持的能力掩码。
#[no_mangle]
pub extern "C" fn fcdr_capabilities() -> u64 {
    CAP_BOOLEAN | CAP_CONTAINS_POINT | CAP_MAKE_AABB | CAP_IMPORT_TRIMESH
}

/// 释放由 FFI 返回的字符串。
#[no_mangle]
pub unsafe extern "C" fn fcdr_string_free(ptr: *mut c_char) {
    if ptr.is_null() {
        return;
    }
    let _ = CString::from_raw(ptr);
}

/// 释放 solid 句柄。
#[no_mangle]
pub extern "C" fn fcdr_solid_free(handle: FcSolidHandle) {
    if handle == 0 {
        return;
    }
    remove_solid(handle);
}

/// 释放缓冲区。
#[no_mangle]
pub unsafe extern "C" fn fcdr_buffer_free(buffer: FcBuffer) {
    if buffer.data.is_null() || buffer.capacity == 0 {
        return;
    }
    let _ = Vec::from_raw_parts(buffer.data as *mut u8, buffer.len, buffer.capacity);
}

/// 创建轴对齐盒体。
#[no_mangle]
pub unsafe extern "C" fn fcdr_make_aabb(
    min: FcPoint3,
    max: FcPoint3,
    status: *mut FcStatus,
) -> FcSolidHandle {
    run_with_status(status, || {
        let solid = Solid::axis_aligned_box(min.into(), max.into())?;
        Ok(insert_solid(solid))
    })
    .unwrap_or(0)
}

/// 布尔运算。
#[no_mangle]
pub unsafe extern "C" fn fcdr_boolean(
    handle_a: FcSolidHandle,
    handle_b: FcSolidHandle,
    op: u32,
    tol: FcTolerance,
    status: *mut FcStatus,
) -> FcSolidHandle {
    run_with_status(status, || {
        let solid_a = ensure_solid(handle_a)?;
        let solid_b = ensure_solid(handle_b)?;
        let operation = decode_boolean_operation(op)?;
        let result = boolean_operation(&solid_a, &solid_b, operation, tol.into())?;
        if result.is_empty() {
            return Ok(0);
        }
        let combined = combine_solids(result)?;
        Ok(insert_solid(combined))
    })
    .unwrap_or(0)
}

/// 点内测试。
#[no_mangle]
pub unsafe extern "C" fn fcdr_solid_contains_point(
    handle: FcSolidHandle,
    point: FcPoint3,
    tol: FcTolerance,
    status: *mut FcStatus,
) -> bool {
    run_with_status(status, || {
        let solid = ensure_solid(handle)?;
        Ok(solid.contains_point(point.into(), tol.into()))
    })
    .unwrap_or(false)
}

fn vec_to_buffer(bytes: Vec<u8>) -> FcBuffer {
    if bytes.is_empty() {
        return FcBuffer::EMPTY;
    }
    let buffer = FcBuffer {
        data: bytes.as_ptr(),
        len: bytes.len(),
        capacity: bytes.capacity(),
    };
    std::mem::forget(bytes);
    buffer
}

/// 导出实体为 OBJ 文本。
#[no_mangle]
pub unsafe extern "C" fn fcdr_solid_to_obj(
    handle: FcSolidHandle,
    tol: FcTolerance,
    status: *mut FcStatus,
) -> FcBuffer {
    run_with_status(status, || {
        let solid = ensure_solid(handle)?;
        let obj = solid_to_obj(&solid, tol.into());
        Ok(vec_to_buffer(obj.into_bytes()))
    })
    .unwrap_or(FcBuffer::EMPTY)
}

#[derive(Serialize)]
struct TrimeshView<'a> {
    positions: &'a [Point3],
    normals: &'a [fastcad_core::math::Vector3],
    indices: &'a [[usize; 3]],
}

#[derive(Deserialize)]
struct TrimeshInput {
    positions: Vec<[f64; 3]>,
    indices: Vec<[usize; 3]>,
}

fn solid_from_trimesh(input: TrimeshInput, tol: Tolerance) -> FfiResult<Solid> {
    if input.positions.is_empty() {
        return Err(FfiError::InvalidInput("mesh requires at least one vertex"));
    }
    if input.indices.is_empty() {
        return Err(FfiError::InvalidInput(
            "mesh requires at least one triangle",
        ));
    }

    let mut shell = Shell::new();
    let mut handles = Vec::with_capacity(input.positions.len());
    let mut sum = Vector3::ZERO;
    for pos in &input.positions {
        handles.push(shell.add_vertex(Point3::new(pos[0], pos[1], pos[2])));
        sum += Vector3::new(pos[0], pos[1], pos[2]);
    }
    let len = input.positions.len() as f64;
    let centroid = Point3::new(sum.x / len, sum.y / len, sum.z / len);

    for tri in input.indices {
        let [i0, i1, i2] = tri;
        if i0 >= handles.len() || i1 >= handles.len() || i2 >= handles.len() {
            return Err(FfiError::InvalidInput("triangle index out of range"));
        }
        let mut vertices = [handles[i0], handles[i1], handles[i2]];
        let mut p0 = shell.vertex_position(vertices[0]);
        let mut p1 = shell.vertex_position(vertices[1]);
        let mut p2 = shell.vertex_position(vertices[2]);
        let mut u_axis = p1 - p0;
        let mut v_axis = p2 - p0;
        let mut normal = u_axis.cross(v_axis);
        if normal.length_squared() <= tol.distance * tol.distance {
            return Err(FfiError::InvalidInput("degenerate triangle"));
        }
        let to_centroid = centroid - p0;
        if normal.dot(to_centroid) > 0.0 {
            vertices.swap(1, 2);
            p0 = shell.vertex_position(vertices[0]);
            p1 = shell.vertex_position(vertices[1]);
            p2 = shell.vertex_position(vertices[2]);
            u_axis = p1 - p0;
            v_axis = p2 - p0;
            normal = u_axis.cross(v_axis);
        }
        let plane = PlaneSurface::new(p0, u_axis, v_axis).ok_or(FfiError::InvalidInput(
            "cannot construct plane from triangle",
        ))?;
        shell.add_face_from_loop(&vertices, plane)?;
    }

    let solid = Solid::from_shell(shell)?;
    Ok(solid)
}

fn parse_obj_to_trimesh(bytes: &[u8]) -> FfiResult<TrimeshInput> {
    let text =
        std::str::from_utf8(bytes).map_err(|err| FfiError::Serialization(err.to_string()))?;
    let mut positions = Vec::new();
    let mut texcoords = Vec::new();
    let mut normals = Vec::new();
    let mut indices = Vec::new();

    for line in text.lines() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        if let Some(rest) = line.strip_prefix("v ") {
            let mut parts = rest.split_whitespace();
            let x = parts
                .next()
                .ok_or(FfiError::InvalidInput("vertex missing x"))?
                .parse::<f64>()
                .map_err(|_| FfiError::InvalidInput("vertex x not float"))?;
            let y = parts
                .next()
                .ok_or(FfiError::InvalidInput("vertex missing y"))?
                .parse::<f64>()
                .map_err(|_| FfiError::InvalidInput("vertex y not float"))?;
            let z = parts
                .next()
                .ok_or(FfiError::InvalidInput("vertex missing z"))?
                .parse::<f64>()
                .map_err(|_| FfiError::InvalidInput("vertex z not float"))?;
            positions.push([x, y, z]);
        } else if let Some(rest) = line.strip_prefix("vt ") {
            let mut parts = rest.split_whitespace();
            let u = parts
                .next()
                .ok_or(FfiError::InvalidInput("texcoord missing u"))?
                .parse::<f64>()
                .map_err(|_| FfiError::InvalidInput("texcoord u not float"))?;
            let v = parts
                .next()
                .unwrap_or("0.0")
                .parse::<f64>()
                .map_err(|_| FfiError::InvalidInput("texcoord v not float"))?;
            let w = parts
                .next()
                .unwrap_or("0.0")
                .parse::<f64>()
                .map_err(|_| FfiError::InvalidInput("texcoord w not float"))?;
            texcoords.push([u, v, w]);
        } else if let Some(rest) = line.strip_prefix("vn ") {
            let mut parts = rest.split_whitespace();
            let x = parts
                .next()
                .ok_or(FfiError::InvalidInput("normal missing x"))?
                .parse::<f64>()
                .map_err(|_| FfiError::InvalidInput("normal x not float"))?;
            let y = parts
                .next()
                .ok_or(FfiError::InvalidInput("normal missing y"))?
                .parse::<f64>()
                .map_err(|_| FfiError::InvalidInput("normal y not float"))?;
            let z = parts
                .next()
                .ok_or(FfiError::InvalidInput("normal missing z"))?
                .parse::<f64>()
                .map_err(|_| FfiError::InvalidInput("normal z not float"))?;
            normals.push([x, y, z]);
        } else if let Some(rest) = line.strip_prefix("f ") {
            let tokens: Vec<&str> = rest.split_whitespace().collect();
            if tokens.len() < 3 {
                return Err(FfiError::InvalidInput(
                    "face requires at least three vertices",
                ));
            }
            let mut verts = Vec::with_capacity(tokens.len());
            for token in tokens {
                let mut parts = token.split('/');
                let vi_str = parts
                    .next()
                    .ok_or(FfiError::InvalidInput("face vertex index missing"))?;
                let raw_vi: isize = vi_str
                    .parse()
                    .map_err(|_| FfiError::InvalidInput("face vertex index not integer"))?;
                if raw_vi == 0 {
                    return Err(FfiError::InvalidInput("face vertex index cannot be zero"));
                }
                let resolve_index =
                    |raw: isize, len: usize, label: &'static str| -> FfiResult<usize> {
                        let idx = if raw > 0 {
                            raw - 1
                        } else {
                            (len as isize) + raw
                        };
                        if idx < 0 || (idx as usize) >= len {
                            return Err(FfiError::InvalidInput(label));
                        }
                        Ok(idx as usize)
                    };
                let vi = resolve_index(raw_vi, positions.len(), "face vertex index out of range")?;

                if let Some(ti_str) = parts.next() {
                    if !ti_str.is_empty() {
                        let raw_ti: isize = ti_str.parse().map_err(|_| {
                            FfiError::InvalidInput("face texcoord index not integer")
                        })?;
                        if !texcoords.is_empty() {
                            resolve_index(
                                raw_ti,
                                texcoords.len(),
                                "face texcoord index out of range",
                            )?;
                        }
                    }
                }
                if let Some(ni_str) = parts.next() {
                    if !ni_str.is_empty() {
                        let raw_ni: isize = ni_str
                            .parse()
                            .map_err(|_| FfiError::InvalidInput("face normal index not integer"))?;
                        if !normals.is_empty() {
                            resolve_index(raw_ni, normals.len(), "face normal index out of range")?;
                        }
                    }
                }
                verts.push(vi);
            }
            for fan in 1..(verts.len() - 1) {
                indices.push([verts[0], verts[fan], verts[fan + 1]]);
            }
        }
    }

    if positions.is_empty() {
        return Err(FfiError::InvalidInput("OBJ contains no vertices"));
    }
    if indices.is_empty() {
        return Err(FfiError::InvalidInput("OBJ contains no faces"));
    }

    Ok(TrimeshInput { positions, indices })
}

/// 导出实体的三角网格 JSON。
#[no_mangle]
pub unsafe extern "C" fn fcdr_solid_to_trimesh_json(
    handle: FcSolidHandle,
    tol: FcTolerance,
    status: *mut FcStatus,
) -> FcBuffer {
    run_with_status(status, || {
        let solid = ensure_solid(handle)?;
        let mesh = solid_to_trimesh(&solid, tol.into());
        let json = serde_json::to_vec(&TrimeshView {
            positions: &mesh.positions,
            normals: &mesh.normals,
            indices: &mesh.indices,
        })
        .map_err(|err| FfiError::Serialization(err.to_string()))?;
        Ok(vec_to_buffer(json))
    })
    .unwrap_or(FcBuffer::EMPTY)
}

/// 从三角网格 JSON 创建实体。
#[no_mangle]
pub unsafe extern "C" fn fcdr_solid_from_trimesh_json(
    data: *const u8,
    len: usize,
    tol: FcTolerance,
    status: *mut FcStatus,
) -> FcSolidHandle {
    run_with_status(status, || {
        if len == 0 {
            return Err(FfiError::InvalidInput("mesh buffer is empty"));
        }
        if data.is_null() {
            return Err(FfiError::InvalidInput("mesh buffer pointer is null"));
        }
        let slice = std::slice::from_raw_parts(data, len);
        let mesh: TrimeshInput = serde_json::from_slice(slice)
            .map_err(|err| FfiError::Serialization(err.to_string()))?;
        let solid = solid_from_trimesh(mesh, tol.into())?;
        Ok(insert_solid(solid))
    })
    .unwrap_or(0)
}

/// 从 OBJ 文本创建实体。
#[no_mangle]
pub unsafe extern "C" fn fcdr_solid_from_obj(
    data: *const u8,
    len: usize,
    tol: FcTolerance,
    status: *mut FcStatus,
) -> FcSolidHandle {
    run_with_status(status, || {
        if len == 0 {
            return Err(FfiError::InvalidInput("obj buffer is empty"));
        }
        if data.is_null() {
            return Err(FfiError::InvalidInput("obj buffer pointer is null"));
        }
        let slice = std::slice::from_raw_parts(data, len);
        let mesh = parse_obj_to_trimesh(slice)?;
        let solid = solid_from_trimesh(mesh, tol.into())?;
        Ok(insert_solid(solid))
    })
    .unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn make_aabb_and_contains_point() {
        unsafe {
            let mut status = FcStatus::default();
            let handle = fcdr_make_aabb(
                FcPoint3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
                FcPoint3 {
                    x: 1.0,
                    y: 1.0,
                    z: 1.0,
                },
                &mut status,
            );
            assert_ne!(handle, 0);
            assert_eq!(status.code, FcStatusCode::FC_STATUS_OK);

            let inside = fcdr_solid_contains_point(
                handle,
                FcPoint3 {
                    x: 0.5,
                    y: 0.5,
                    z: 0.5,
                },
                FcTolerance::default(),
                &mut status,
            );
            assert!(inside);
            assert_eq!(status.code, FcStatusCode::FC_STATUS_OK);

            fcdr_solid_free(handle);
        }
    }

    #[test]
    fn boolean_intersection_returns_handle() {
        unsafe {
            let mut status = FcStatus::default();
            let a = fcdr_make_aabb(
                FcPoint3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
                FcPoint3 {
                    x: 2.0,
                    y: 2.0,
                    z: 2.0,
                },
                &mut status,
            );
            assert_ne!(a, 0);

            let b = fcdr_make_aabb(
                FcPoint3 {
                    x: 1.0,
                    y: 1.0,
                    z: 1.0,
                },
                FcPoint3 {
                    x: 3.0,
                    y: 3.0,
                    z: 3.0,
                },
                &mut status,
            );
            assert_ne!(b, 0);

            let result = fcdr_boolean(
                a,
                b,
                FCDR_BOOLEAN_INTERSECTION,
                FcTolerance::default(),
                &mut status,
            );
            assert_ne!(result, 0);
            assert_eq!(status.code, FcStatusCode::FC_STATUS_OK);

            let inside = fcdr_solid_contains_point(
                result,
                FcPoint3 {
                    x: 1.5,
                    y: 1.5,
                    z: 1.5,
                },
                FcTolerance::default(),
                &mut status,
            );
            assert!(inside);

            fcdr_solid_free(a);
            fcdr_solid_free(b);
            fcdr_solid_free(result);
        }
    }

    #[test]
    fn solid_to_obj_exports_text() {
        unsafe {
            let mut status = FcStatus::default();
            let handle = fcdr_make_aabb(
                FcPoint3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
                FcPoint3 {
                    x: 1.0,
                    y: 1.0,
                    z: 1.0,
                },
                &mut status,
            );
            assert_ne!(handle, 0);

            let buffer = fcdr_solid_to_obj(handle, FcTolerance::default(), &mut status);
            assert_eq!(status.code, FcStatusCode::FC_STATUS_OK);
            assert!(buffer.len > 0);
            let slice = std::slice::from_raw_parts(buffer.data, buffer.len);
            let obj = std::str::from_utf8(slice).expect("valid obj");
            assert!(obj.contains("vertices"));
            fcdr_buffer_free(buffer);
            fcdr_solid_free(handle);
        }
    }

    #[test]
    fn solid_to_trimesh_json_exports_mesh() {
        unsafe {
            let mut status = FcStatus::default();
            let handle = fcdr_make_aabb(
                FcPoint3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
                FcPoint3 {
                    x: 1.0,
                    y: 1.0,
                    z: 1.0,
                },
                &mut status,
            );
            assert_ne!(handle, 0);

            let buffer = fcdr_solid_to_trimesh_json(handle, FcTolerance::default(), &mut status);
            assert_eq!(status.code, FcStatusCode::FC_STATUS_OK);
            let slice = std::slice::from_raw_parts(buffer.data, buffer.len);
            let mesh: serde_json::Value = serde_json::from_slice(slice).expect("valid json mesh");
            assert!(mesh.get("positions").is_some());
            fcdr_buffer_free(buffer);
            fcdr_solid_free(handle);
        }
    }

    #[test]
    fn solid_from_trimesh_json_roundtrip() {
        unsafe {
            let mut status = FcStatus::default();
            let handle = fcdr_make_aabb(
                FcPoint3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
                FcPoint3 {
                    x: 1.0,
                    y: 1.0,
                    z: 1.0,
                },
                &mut status,
            );
            assert_ne!(handle, 0);

            let mesh_buffer =
                fcdr_solid_to_trimesh_json(handle, FcTolerance::default(), &mut status);
            assert_eq!(status.code, FcStatusCode::FC_STATUS_OK);
            let original_slice = std::slice::from_raw_parts(mesh_buffer.data, mesh_buffer.len);
            let original_mesh: serde_json::Value =
                serde_json::from_slice(original_slice).expect("valid json");

            let imported = fcdr_solid_from_trimesh_json(
                mesh_buffer.data,
                mesh_buffer.len,
                FcTolerance::default(),
                &mut status,
            );
            assert_ne!(imported, 0);
            assert_eq!(status.code, FcStatusCode::FC_STATUS_OK);

            let imported_buffer =
                fcdr_solid_to_trimesh_json(imported, FcTolerance::default(), &mut status);
            assert_eq!(status.code, FcStatusCode::FC_STATUS_OK);
            let imported_slice =
                std::slice::from_raw_parts(imported_buffer.data, imported_buffer.len);
            let imported_mesh: serde_json::Value =
                serde_json::from_slice(imported_slice).expect("valid json");

            assert_eq!(
                original_mesh.get("positions"),
                imported_mesh.get("positions")
            );

            fcdr_buffer_free(imported_buffer);
            fcdr_buffer_free(mesh_buffer);
            fcdr_solid_free(imported);
            fcdr_solid_free(handle);
        }
    }

    #[test]
    fn solid_from_obj_roundtrip() {
        unsafe {
            let mut status = FcStatus::default();
            let handle = fcdr_make_aabb(
                FcPoint3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
                FcPoint3 {
                    x: 1.0,
                    y: 1.0,
                    z: 1.0,
                },
                &mut status,
            );
            assert_ne!(handle, 0);

            let obj_buffer = fcdr_solid_to_obj(handle, FcTolerance::default(), &mut status);
            assert_eq!(status.code, FcStatusCode::FC_STATUS_OK);

            let imported = fcdr_solid_from_obj(
                obj_buffer.data,
                obj_buffer.len,
                FcTolerance::default(),
                &mut status,
            );
            assert_ne!(imported, 0);
            assert_eq!(status.code, FcStatusCode::FC_STATUS_OK);

            let original_mesh =
                fcdr_solid_to_trimesh_json(handle, FcTolerance::default(), &mut status);
            assert_eq!(status.code, FcStatusCode::FC_STATUS_OK);
            let imported_mesh =
                fcdr_solid_to_trimesh_json(imported, FcTolerance::default(), &mut status);
            assert_eq!(status.code, FcStatusCode::FC_STATUS_OK);

            let original_value: serde_json::Value = serde_json::from_slice(
                std::slice::from_raw_parts(original_mesh.data, original_mesh.len),
            )
            .expect("original mesh json");
            let imported_value: serde_json::Value = serde_json::from_slice(
                std::slice::from_raw_parts(imported_mesh.data, imported_mesh.len),
            )
            .expect("imported mesh json");
            assert_eq!(
                original_value.get("positions"),
                imported_value.get("positions")
            );
            assert_eq!(original_value.get("normals"), imported_value.get("normals"));

            use std::collections::BTreeSet;

            let indices_to_set = |value: &serde_json::Value| -> BTreeSet<[usize; 3]> {
                let mut set = BTreeSet::new();
                let triangles = value["indices"].as_array().expect("indices array");
                for tri in triangles {
                    let verts = tri.as_array().expect("triangle array");
                    let mut tri_vals = [
                        verts[0].as_u64().expect("triangle index") as usize,
                        verts[1].as_u64().expect("triangle index") as usize,
                        verts[2].as_u64().expect("triangle index") as usize,
                    ];
                    tri_vals.sort();
                    set.insert(tri_vals);
                }
                set
            };

            assert_eq!(
                indices_to_set(&original_value),
                indices_to_set(&imported_value)
            );

            fcdr_buffer_free(original_mesh);
            fcdr_buffer_free(imported_mesh);
            fcdr_buffer_free(obj_buffer);
            fcdr_solid_free(imported);
            fcdr_solid_free(handle);
        }
    }

    #[test]
    fn solid_from_obj_supports_quads() {
        unsafe {
            let obj = b"v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\n";
            let mut status = FcStatus::default();
            let handle =
                fcdr_solid_from_obj(obj.as_ptr(), obj.len(), FcTolerance::default(), &mut status);
            assert_ne!(handle, 0);
            assert_eq!(status.code, FcStatusCode::FC_STATUS_OK);

            let mesh = fcdr_solid_to_trimesh_json(handle, FcTolerance::default(), &mut status);
            assert_eq!(status.code, FcStatusCode::FC_STATUS_OK);
            let value: serde_json::Value =
                serde_json::from_slice(std::slice::from_raw_parts(mesh.data, mesh.len))
                    .expect("quad mesh json");
            assert!(value["indices"]
                .as_array()
                .map(|arr| !arr.is_empty())
                .unwrap_or(false));

            fcdr_buffer_free(mesh);
            fcdr_solid_free(handle);
        }
    }

    #[test]
    fn parse_obj_handles_texcoords_and_normals() {
        let obj = b"
            v 0.0 0.0 0.0
            v 1.0 0.0 0.0
            v 0.0 1.0 0.0
            vt 0.0 0.0
            vt 1.0 0.0
            vt 0.0 1.0
            vn 0.0 0.0 1.0
            f 1/1/1 2/2/1 3/3/1
        ";
        let mesh = match parse_obj_to_trimesh(obj) {
            Ok(mesh) => mesh,
            Err(_) => panic!("expected obj with vt/vn to parse successfully"),
        };
        assert_eq!(mesh.positions.len(), 3);
        assert_eq!(mesh.indices.len(), 1);
        assert_eq!(mesh.indices[0], [0, 1, 2]);
    }

    #[test]
    fn parse_obj_supports_negative_indices_with_attributes() {
        let obj = b"
            v 0.0 0.0 0.0
            v 1.0 0.0 0.0
            v 0.0 1.0 0.0
            vt 0.0 0.0
            vt 1.0 0.0
            vt 0.0 1.0
            vn 0.0 0.0 1.0
            f -3/-3/-1 -2/-2/-1 -1/-1/-1
        ";
        let mesh = match parse_obj_to_trimesh(obj) {
            Ok(mesh) => mesh,
            Err(_) => panic!("expected obj with negative vt/vn indices to parse successfully"),
        };
        assert_eq!(mesh.indices.len(), 1);
        assert_eq!(mesh.indices[0], [0, 1, 2]);
    }

    #[test]
    fn parse_obj_rejects_out_of_range_texcoord_index() {
        let obj = b"
            v 0.0 0.0 0.0
            v 1.0 0.0 0.0
            v 0.0 1.0 0.0
            vt 0.0 0.0
            f 1/2/ 2/2/ 3/2/
        ";
        match parse_obj_to_trimesh(obj) {
            Err(FfiError::InvalidInput(label)) => {
                assert_eq!(label, "face texcoord index out of range");
            }
            _ => panic!("expected texcoord index validation error"),
        }
    }
}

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
    brep::Solid,
    error::KernelError,
    math::Point3,
    tolerance::Tolerance,
};

/// Solid 句柄类型。
pub type FcSolidHandle = u64;

/// 布尔运算操作常量。
pub const FCDR_BOOLEAN_UNION: u32 = 0;
pub const FCDR_BOOLEAN_INTERSECTION: u32 = 1;
pub const FCDR_BOOLEAN_DIFFERENCE: u32 = 2;

const CAP_BOOLEAN: u64 = 1 << 0;
const CAP_CONTAINS_POINT: u64 = 1 << 1;
const CAP_MAKE_AABB: u64 = 1 << 2;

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

enum FfiError {
    InvalidInput(&'static str),
    NotFound(FcSolidHandle),
    Kernel(KernelError),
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
    CAP_BOOLEAN | CAP_CONTAINS_POINT | CAP_MAKE_AABB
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
}

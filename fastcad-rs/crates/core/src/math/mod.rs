//! 数学工具与基本类型封装。

mod bounding_box;
mod bounding_rect;

use glam::{DMat3, DQuat, DVec2, DVec3, Vec3A};

/// 双精度三维向量。
pub type Vector3 = DVec3;
/// 双精度三维点。
pub type Point3 = DVec3;
/// 双精度二维向量。
pub type Vector2 = DVec2;
/// 双精度二维点。
pub type Point2 = DVec2;

/// 三维正交矩阵。
pub type Matrix3 = DMat3;
/// 四元数旋转。
pub type Quaternion = DQuat;

pub use bounding_box::BoundingBox;
pub use bounding_rect::BoundingRect;

/// 归一化向量，如输入为零向量则返回零。
pub fn normalize_or_zero(v: Vector3) -> Vector3 {
    let len = v.length();
    if len == 0.0 {
        Vector3::ZERO
    } else {
        v / len
    }
}

/// 返回向量是否近似零。
pub fn is_near_zero(v: Vector3, eps: f64) -> bool {
    v.length_squared() <= eps * eps
}

/// 将 `Vec3A` 转换为 `Vector3`。
#[inline]
pub fn from_vec3a(v: Vec3A) -> Vector3 {
    Vector3::new(v.x as f64, v.y as f64, v.z as f64)
}

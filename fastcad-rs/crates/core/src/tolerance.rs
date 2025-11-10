//! 数值容差定义。

use crate::math::{Point2, Point3, Vector2, Vector3};
use serde::{Deserialize, Serialize};

/// CAD 运算使用的统一容差。
/// 面型分类，用于指定不同的容差策略。
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub enum SurfaceKind {
    /// 平面。
    Plane,
    /// 圆柱面。
    Cylindrical,
    /// 圆锥面。
    Conical,
    /// B-Spline/NURBS。
    Bspline,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
/// CAD 运算中使用的容差配置，包含距离与角度两类阈值。
pub struct Tolerance {
    /// 距离容差，单位：模型单位。
    pub distance: f64,
    /// 角度容差，单位：弧度。
    pub angle: f64,
}

impl Tolerance {
    /// 默认容差：距离 `1e-9`，角度 `1e-9`。
    pub fn new() -> Self {
        Self {
            distance: 1e-9,
            angle: 1e-9,
        }
    }

    /// 创建自定义容差。
    pub fn with_values(distance: f64, angle: f64) -> Self {
        Self { distance, angle }
    }

    /// 返回针对不同面型的基础容差。
    pub fn for_surface_kind(kind: SurfaceKind) -> Self {
        match kind {
            SurfaceKind::Plane => Self::with_values(1e-9, 1e-9),
            SurfaceKind::Cylindrical => Self::with_values(1e-8, 1e-8),
            SurfaceKind::Conical => Self::with_values(5e-9, 2e-8),
            SurfaceKind::Bspline => Self::with_values(1e-7, 5e-8),
        }
    }

    /// 基于现有容差创建乘数缩放版本。
    pub fn scaled(self, distance_mul: f64, angle_mul: f64) -> Self {
        Self {
            distance: self.distance * distance_mul,
            angle: self.angle * angle_mul,
        }
    }

    /// 距离比较：`|a-b| <= distance`。
    pub fn equals_distance(self, a: f64, b: f64) -> bool {
        (a - b).abs() <= self.distance
    }

    /// 角度比较：`|a-b| <= angle`。
    pub fn equals_angle(self, a: f64, b: f64) -> bool {
        (a - b).abs() <= self.angle
    }

    /// 判断两个点是否相等（距离 < distance）。
    pub fn is_equal_points(self, p1: Point3, p2: Point3) -> bool {
        (p1 - p2).length() < self.distance
    }

    /// 判断两个2D点是否相等。
    pub fn is_equal_points_2d(self, p1: Point2, p2: Point2) -> bool {
        (p1 - p2).length() < self.distance
    }

    /// 判断两个向量是否相等（使用分量差值和）。
    pub fn is_equal_vectors(self, v1: Vector3, v2: Vector3) -> bool {
        ((v1.x - v2.x).abs() + (v1.y - v2.y).abs() + (v1.z - v2.z).abs()) < self.distance
    }

    /// 判断两个2D向量是否相等。
    pub fn is_equal_vectors_2d(self, v1: Vector2, v2: Vector2) -> bool {
        ((v1.x - v2.x).abs() + (v1.y - v2.y).abs()) < self.distance
    }

    /// 判断向量是否为零向量。
    pub fn is_null_vector(self, v: Vector3) -> bool {
        v.length() < self.distance
    }

    /// 判断2D向量是否为零向量。
    pub fn is_null_vector_2d(self, v: Vector2) -> bool {
        v.length() < self.distance
    }

    /// 判断向量是否已归一化。
    pub fn is_normalized(self, v: Vector3) -> bool {
        (v.length() - 1.0).abs() < self.distance
    }

    /// 判断两个向量的方向是否相同（包括相反方向）。
    ///
    /// - `v1`, `v2`: 要比较的向量
    /// - `normalized`: 向量是否已归一化（如果为 `true`，跳过长度计算）
    pub fn same_direction(self, v1: Vector3, v2: Vector3, normalized: bool) -> bool {
        let cross = v1.cross(v2);
        let cross_len = cross.length();
        if normalized {
            cross_len < self.angle // 对于小角度，sin(θ) ≈ θ
        } else {
            let len_product = v1.length() * v2.length();
            if len_product < self.distance * self.distance {
                return true; // 如果其中一个向量接近零，认为方向相同
            }
            cross_len / len_product < self.angle
        }
    }

    /// 判断两个向量的方向是否相同（不包括相反方向）。
    pub fn same_not_opposite_direction(self, v1: Vector3, v2: Vector3) -> bool {
        // 检查点积是否为正（说明方向相同）
        let dot = v1.dot(v2);
        if dot <= 0.0 {
            return false;
        }
        // 然后检查方向是否接近
        self.same_direction(v1, v2, false)
    }

    /// 判断两个向量是否相反。
    pub fn opposite_direction(self, v1: Vector3, v2: Vector3) -> bool {
        self.same_not_opposite_direction(v1, -v2)
    }

    /// 判断两个向量是否垂直。
    ///
    /// - `v1`, `v2`: 要比较的向量
    /// - `normalized`: 向量是否已归一化
    pub fn is_perpendicular(self, v1: Vector3, v2: Vector3, normalized: bool) -> bool {
        if v1.length() < self.distance || v2.length() < self.distance {
            return true; // 零向量与任何向量垂直
        }
        let dot = v1.dot(v2).abs();
        if normalized {
            dot < self.angle
        } else {
            dot / (v1.length() * v2.length()) < self.angle
        }
    }

    /// 判断点是否在平面上（点到平面的距离 < distance）。
    pub fn is_point_on_plane(
        self,
        point: Point3,
        plane_origin: Point3,
        plane_normal: Vector3,
    ) -> bool {
        let to_point = point - plane_origin;
        let distance = to_point.dot(plane_normal).abs();
        distance < self.distance
    }

    /// 判断三个点是否共线。
    pub fn is_collinear(self, p1: Point3, p2: Point3, p3: Point3) -> bool {
        let v1 = p2 - p1;
        let v2 = p3 - p1;
        if self.is_null_vector(v1) || self.is_null_vector(v2) {
            return true; // 如果两点重合，认为共线
        }
        let cross = v1.cross(v2);
        cross.length() < self.distance * (v1.length() * v2.length()).max(1.0)
    }

    /// 判断角度是否为零。
    pub fn is_null_angle(self, angle: f64) -> bool {
        angle.abs() < self.angle
    }
}

impl Default for Tolerance {
    fn default() -> Self {
        Self::new()
    }
}

//! 平面曲面实现。

use super::bspline::{ParameterRange, ParametricSurface, SurfaceDerivatives};
use crate::{
    math::{normalize_or_zero, Matrix3, Point2, Point3, Vector3},
    tolerance::Tolerance,
};
use serde::{Deserialize, Serialize};

/// 三维平面曲面，使用正交坐标系描述。
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct PlaneSurface {
    origin: Point3,
    u_axis: Vector3,
    v_axis: Vector3,
    normal: Vector3,
    to_world: Matrix3,
    to_local: Matrix3,
}

impl PlaneSurface {
    /// 依据原点与平面内两条不共线向量创建平面。
    pub fn new(origin: Point3, u_axis: Vector3, v_axis: Vector3) -> Option<Self> {
        let u = normalize_or_zero(u_axis);
        let approx_normal = u.cross(v_axis);
        if approx_normal.length_squared() <= 1e-24 {
            return None;
        }
        let normal = normalize_or_zero(approx_normal);
        let mut v = normalize_or_zero(normal.cross(u));
        // 确保与输入方向一致
        if v.dot(v_axis) < 0.0 {
            v = -v;
        }
        let to_world = Matrix3::from_cols(u, v, normal);
        let to_local = to_world.inverse();
        Some(Self {
            origin,
            u_axis: u,
            v_axis: v,
            normal,
            to_world,
            to_local,
        })
    }

    /// 通过原点与法向量创建标准平面，u/v 轴自动生成。
    pub fn from_normal(origin: Point3, normal: Vector3) -> Option<Self> {
        let n = normalize_or_zero(normal);
        if n.length_squared() <= 1e-24 {
            return None;
        }
        let tangent = if n.x.abs() < 0.8 {
            Vector3::new(1.0, 0.0, 0.0)
        } else {
            Vector3::new(0.0, 1.0, 0.0)
        };
        let u = normalize_or_zero(n.cross(tangent));
        let v = normalize_or_zero(n.cross(u));
        Self::new(origin, u, v)
    }

    /// 返回平面原点。
    #[inline]
    pub fn origin(&self) -> Point3 {
        self.origin
    }

    /// 返回 U 轴方向。
    #[inline]
    pub fn u_axis(&self) -> Vector3 {
        self.u_axis
    }

    /// 返回 V 轴方向。
    #[inline]
    pub fn v_axis(&self) -> Vector3 {
        self.v_axis
    }

    /// 返回平面法向量。
    #[inline]
    pub fn normal(&self) -> Vector3 {
        self.normal
    }

    /// 将平面坐标转换至三维点。
    pub fn to_world(&self, uv: Point2) -> Point3 {
        self.origin + self.u_axis * uv.x + self.v_axis * uv.y
    }

    /// 将三维点投影到平面坐标系。
    pub fn to_local(&self, point: Point3) -> Point2 {
        let v = point - self.origin;
        let result = self.to_local * v;
        Point2::new(result.x, result.y)
    }

    /// 计算给定点到平面的正交投影信息。
    pub fn project(&self, point: Point3) -> PlaneProjection {
        let v = point - self.origin;
        let local = self.to_local * v;
        let distance = local.z;
        let on_plane = self.origin + self.u_axis * local.x + self.v_axis * local.y;
        PlaneProjection {
            uv: Point2::new(local.x, local.y),
            distance,
            projection: on_plane,
        }
    }

    /// 判断点是否位于平面上（考虑容差）。
    pub fn contains(&self, point: Point3, tol: Tolerance) -> bool {
        let proj = self.project(point);
        proj.distance.abs() <= tol.distance
    }

    /// 沿法向量平移得到偏移平面。
    pub fn offset(&self, distance: f64) -> Self {
        Self {
            origin: self.origin + self.normal * distance,
            ..*self
        }
    }

    /// 施加线性变换（旋转）与平移。
    pub fn transform(&self, rotation: Matrix3, translation: Vector3) -> Self {
        let origin = rotation * self.origin + translation;
        let u_axis = rotation * self.u_axis;
        let v_axis = rotation * self.v_axis;
        Self::new(origin, u_axis, v_axis).expect("rotation should preserve plane axes")
    }

    /// 计算与另外一个平面的交线（返回点与方向）。
    pub fn intersection_line(&self, other: &PlaneSurface, eps: f64) -> Option<(Point3, Vector3)> {
        let n1 = self.normal;
        let n2 = other.normal;
        let direction = n1.cross(n2);
        let denom = direction.length_squared();
        if denom <= eps * eps {
            return None;
        }
        let d1 = n1.dot(self.origin);
        let d2 = n2.dot(other.origin);
        let term1 = n2.cross(direction) * d1;
        let term2 = direction.cross(n1) * d2;
        let point = (term1 + term2) / denom;
        Some((point, direction.normalize()))
    }
}

/// 点到平面的投影结果。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlaneProjection {
    /// 平面坐标。
    pub uv: Point2,
    /// 有符号距离。正值表示与法向同向。
    pub distance: f64,
    /// 平面上的投影点。
    pub projection: Point3,
}

impl ParametricSurface for PlaneSurface {
    fn u_degree(&self) -> usize {
        1
    }

    fn v_degree(&self) -> usize {
        1
    }

    fn u_range(&self) -> ParameterRange {
        ParameterRange::new(f64::NEG_INFINITY, f64::INFINITY)
    }

    fn v_range(&self) -> ParameterRange {
        ParameterRange::new(f64::NEG_INFINITY, f64::INFINITY)
    }

    fn evaluate(&self, uv: Point2) -> Point3 {
        self.to_world(uv)
    }

    fn normal(&self, _uv: Point2) -> Vector3 {
        self.normal()
    }

    fn derivatives(&self, _uv: Point2) -> SurfaceDerivatives {
        SurfaceDerivatives {
            du: self.u_axis,
            dv: self.v_axis,
        }
    }

    fn is_periodic_u(&self) -> bool {
        false
    }

    fn is_periodic_v(&self) -> bool {
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;

    #[test]
    fn create_from_axes() {
        let plane = PlaneSurface::new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        let diff = plane.normal() - Vector3::new(0.0, 0.0, 1.0);
        assert!(diff.length() <= 1e-12);
    }

    #[test]
    fn projection_distance() {
        let plane =
            PlaneSurface::from_normal(Point3::new(0.0, 0.0, 0.0), Vector3::new(0.0, 0.0, 1.0))
                .unwrap();
        let point = Point3::new(1.0, 2.0, 5.0);
        let proj = plane.project(point);
        assert_abs_diff_eq!(proj.distance, 5.0, epsilon = 1e-12);
        assert!((proj.projection - Point3::new(1.0, 2.0, 0.0)).length() <= 1e-12);
        let reconstructed = plane.to_world(proj.uv);
        assert!((reconstructed - proj.projection).length() <= 1e-12);
    }

    #[test]
    fn offset_plane() {
        let plane =
            PlaneSurface::from_normal(Point3::new(0.0, 0.0, 0.0), Vector3::new(0.0, 0.0, 1.0))
                .unwrap();
        let offset = plane.offset(2.0);
        assert!((offset.origin() - Point3::new(0.0, 0.0, 2.0)).length() <= 1e-12);
    }

    #[test]
    fn intersection_line_between_planes() {
        let base =
            PlaneSurface::from_normal(Point3::new(0.0, 0.0, 0.0), Vector3::new(0.0, 0.0, 1.0))
                .unwrap();
        let tilted = PlaneSurface::from_normal(
            Point3::new(0.0, 0.0, 0.5),
            Vector3::new(0.0, 0.70710678, 0.70710678),
        )
        .unwrap();
        let (point, direction) = base
            .intersection_line(&tilted, 1e-9)
            .expect("planes intersect");
        // 方向与法向叉乘一致。
        let expected_dir = base.normal().cross(tilted.normal()).normalize();
        assert_abs_diff_eq!(direction.x, expected_dir.x, epsilon = 1e-9);
        assert_abs_diff_eq!(direction.y, expected_dir.y, epsilon = 1e-9);
        assert_abs_diff_eq!(direction.z, expected_dir.z, epsilon = 1e-9);
        // 交点同时位于两个平面上。
        let d1 = base.normal().dot(base.origin());
        let d2 = tilted.normal().dot(tilted.origin());
        assert_abs_diff_eq!(base.normal().dot(point), d1, epsilon = 1e-9);
        assert_abs_diff_eq!(tilted.normal().dot(point), d2, epsilon = 1e-9);
    }
}

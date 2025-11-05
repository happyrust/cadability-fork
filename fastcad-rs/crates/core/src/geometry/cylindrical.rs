//! 圆柱曲面实现。

use super::bspline::{ParameterRange, ParametricSurface, SurfaceDerivatives};
use crate::geometry::plane::PlaneSurface;
use crate::math::{normalize_or_zero, Point2, Point3, Vector3};
use serde::{Deserialize, Serialize};

/// 圆柱曲面，由垂直于轴线的平面和半径定义。
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct CylindricalSurface {
    /// 垂直于轴线的平面（定义圆柱的横截面）。
    base_plane: PlaneSurface,
    /// 圆柱半径。
    radius: f64,
    /// 轴线方向（从 base_plane 的 origin 沿此方向延伸）。
    axis_direction: Vector3,
}

impl CylindricalSurface {
    /// 通过基础平面、半径和轴线方向创建圆柱曲面。
    ///
    /// - `base_plane`: 垂直于轴线的平面（定义圆柱的横截面和原点）
    /// - `radius`: 圆柱半径（必须 > 0）
    /// - `axis_direction`: 轴线方向（会被归一化）
    pub fn new(base_plane: PlaneSurface, radius: f64, axis_direction: Vector3) -> Option<Self> {
        if radius <= 0.0 || radius.is_infinite() || radius.is_nan() {
            return None;
        }
        let axis = normalize_or_zero(axis_direction);
        if axis.length_squared() < 1e-24 {
            return None;
        }
        Some(Self {
            base_plane,
            radius,
            axis_direction: axis,
        })
    }

    /// 返回基础平面。
    #[inline]
    pub fn base_plane(&self) -> PlaneSurface {
        self.base_plane
    }

    /// 返回圆柱半径。
    #[inline]
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// 返回轴线方向（已归一化）。
    #[inline]
    pub fn axis_direction(&self) -> Vector3 {
        self.axis_direction
    }

    /// 返回圆柱中心线上的点（在 base_plane 原点）。
    #[inline]
    pub fn center_line_origin(&self) -> Point3 {
        self.base_plane.origin()
    }

    /// 基于法向偏移生成新的圆柱曲面。
    pub fn offset(&self, distance: f64) -> Option<Self> {
        let new_radius = self.radius + distance;
        if new_radius <= 0.0 {
            return None;
        }
        Some(Self {
            base_plane: self.base_plane,
            radius: new_radius,
            axis_direction: self.axis_direction,
        })
    }
}

impl ParametricSurface for CylindricalSurface {
    fn u_degree(&self) -> usize {
        1 // u 方向是圆周（三角函数）
    }

    fn v_degree(&self) -> usize {
        1 // v 方向是直线
    }

    fn u_range(&self) -> ParameterRange {
        ParameterRange::new(0.0, 2.0 * std::f64::consts::PI)
    }

    fn v_range(&self) -> ParameterRange {
        // v 方向通常无界，但为方便使用设置为合理范围
        ParameterRange::new(-1e10, 1e10)
    }

    fn evaluate(&self, uv: Point2) -> Point3 {
        let u = uv.x;
        let v = uv.y;
        // 在基础平面内的圆周点
        let circle_point = self.base_plane.origin()
            + self.base_plane.u_axis() * (self.radius * u.cos())
            + self.base_plane.v_axis() * (self.radius * u.sin());
        // 沿轴线方向平移
        circle_point + self.axis_direction * v
    }

    fn normal(&self, uv: Point2) -> Vector3 {
        let u = uv.x;
        // 法向量：从圆心指向圆周点的方向
        let radial = self.base_plane.u_axis() * u.cos() + self.base_plane.v_axis() * u.sin();
        normalize_or_zero(radial)
    }

    fn derivatives(&self, uv: Point2) -> SurfaceDerivatives {
        let u = uv.x;
        // U 方向导数：圆周切线方向
        let du = self.base_plane.u_axis() * (-self.radius * u.sin())
            + self.base_plane.v_axis() * (self.radius * u.cos());
        // V 方向导数：轴线方向
        let dv = self.axis_direction;
        SurfaceDerivatives { du, dv }
    }

    fn is_periodic_u(&self) -> bool {
        true // u 方向是周期的（2π）
    }

    fn is_periodic_v(&self) -> bool {
        false // v 方向不周期
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_cylindrical_surface_creation() {
        let origin = Point3::ZERO;
        let u_axis = Vector3::X;
        let v_axis = Vector3::Y;
        let base_plane = PlaneSurface::new(origin, u_axis, v_axis).unwrap();
        let axis = Vector3::Z;
        let radius = 1.0;
        let surface = CylindricalSurface::new(base_plane, radius, axis);
        assert!(surface.is_some());
    }

    #[test]
    fn test_cylindrical_surface_evaluate() {
        let origin = Point3::ZERO;
        let u_axis = Vector3::X;
        let v_axis = Vector3::Y;
        let base_plane = PlaneSurface::new(origin, u_axis, v_axis).unwrap();
        let axis = Vector3::Z;
        let radius = 1.0;
        let surface = CylindricalSurface::new(base_plane, radius, axis).unwrap();

        // u=0, v=0 应在 (1, 0, 0)
        let p00 = surface.evaluate(Point2::new(0.0, 0.0));
        let expected = Point3::new(1.0, 0.0, 0.0);
        assert!((p00 - expected).length() < 1e-10);

        // u=π/2, v=0 应在 (0, 1, 0)
        let p90 = surface.evaluate(Point2::new(std::f64::consts::PI / 2.0, 0.0));
        let expected90 = Point3::new(0.0, 1.0, 0.0);
        assert!((p90 - expected90).length() < 1e-10);

        // u=0, v=2 应在 (1, 0, 2)
        let p02 = surface.evaluate(Point2::new(0.0, 2.0));
        let expected02 = Point3::new(1.0, 0.0, 2.0);
        assert!((p02 - expected02).length() < 1e-10);
    }

    #[test]
    fn test_cylindrical_surface_normal() {
        let origin = Point3::ZERO;
        let u_axis = Vector3::X;
        let v_axis = Vector3::Y;
        let base_plane = PlaneSurface::new(origin, u_axis, v_axis).unwrap();
        let axis = Vector3::Z;
        let radius = 1.0;
        let surface = CylindricalSurface::new(base_plane, radius, axis).unwrap();

        // u=0 处的法向量应为 (1, 0, 0)
        let n00 = surface.normal(Point2::new(0.0, 0.0));
        let expected = Vector3::X;
        assert!((n00 - expected).length() < 1e-10);
    }

    #[test]
    fn test_cylindrical_surface_offset() {
        let origin = Point3::ZERO;
        let base_plane = PlaneSurface::new(origin, Vector3::X, Vector3::Y).unwrap();
        let axis = Vector3::Z;
        let radius = 2.0;
        let surface = CylindricalSurface::new(base_plane, radius, axis).unwrap();
        let offset = surface.offset(1.0).expect("offset should succeed");
        assert!((offset.radius() - 3.0).abs() < 1e-12);

        let p_original = surface.evaluate(Point2::new(0.0, 0.5));
        let p_offset = offset.evaluate(Point2::new(0.0, 0.5));
        assert!(((p_offset - p_original).length() - 1.0).abs() < 1e-6);

        assert!(
            surface.offset(-2.1).is_none(),
            "radius cannot become non-positive"
        );
    }
}

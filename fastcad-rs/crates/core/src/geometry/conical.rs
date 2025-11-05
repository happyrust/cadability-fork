//! 圆锥曲面实现。

use super::bspline::{ParameterRange, ParametricSurface, SurfaceDerivatives};
use crate::geometry::plane::PlaneSurface;
use crate::math::{normalize_or_zero, Point2, Point3, Vector3};
use serde::{Deserialize, Serialize};

/// 圆锥曲面，由顶点、轴线方向和半角定义。
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct ConicalSurface {
    /// 圆锥顶点（顶点）。
    apex: Point3,
    /// 轴线方向（从顶点向外，已归一化）。
    axis_direction: Vector3,
    /// 垂直于轴线的平面（定义圆锥的横截面）。
    base_plane: PlaneSurface,
    /// 半角（弧度），即圆锥半开角。
    semi_angle: f64,
}

const EPS: f64 = 1e-12;

impl ConicalSurface {
    /// 通过顶点、轴线方向和半角创建圆锥曲面。
    ///
    /// - `apex`: 圆锥顶点
    /// - `axis_direction`: 轴线方向（会被归一化）
    /// - `base_plane`: 垂直于轴线的平面（用于定义圆周方向）
    /// - `semi_angle`: 半角（弧度），必须 > 0 且 < π/2
    pub fn new(
        apex: Point3,
        axis_direction: Vector3,
        base_plane: PlaneSurface,
        semi_angle: f64,
    ) -> Option<Self> {
        if semi_angle <= 0.0
            || semi_angle >= std::f64::consts::PI / 2.0
            || semi_angle.is_infinite()
            || semi_angle.is_nan()
        {
            return None;
        }
        let axis = normalize_or_zero(axis_direction);
        if axis.length_squared() < 1e-24 {
            return None;
        }
        Some(Self {
            apex,
            axis_direction: axis,
            base_plane,
            semi_angle,
        })
    }

    /// 返回圆锥顶点。
    #[inline]
    pub fn apex(&self) -> Point3 {
        self.apex
    }

    /// 返回轴线方向（已归一化）。
    #[inline]
    pub fn axis_direction(&self) -> Vector3 {
        self.axis_direction
    }

    /// 返回基础平面。
    #[inline]
    pub fn base_plane(&self) -> PlaneSurface {
        self.base_plane
    }

    /// 返回半角（弧度）。
    #[inline]
    pub fn semi_angle(&self) -> f64 {
        self.semi_angle
    }

    /// 计算给定距离 v 处的半径（从顶点算起）。
    pub fn radius_at_distance(&self, v: f64) -> f64 {
        v * self.semi_angle.tan()
    }

    /// 基于法向偏移生成新的圆锥曲面。
    pub fn offset(&self, distance: f64) -> Option<Self> {
        let sin_a = self.semi_angle.sin();
        if sin_a.abs() <= EPS {
            return None;
        }
        let apex = self.apex - self.axis_direction * (distance / sin_a);
        Some(Self {
            apex,
            axis_direction: self.axis_direction,
            base_plane: self.base_plane,
            semi_angle: self.semi_angle,
        })
    }
}

impl ParametricSurface for ConicalSurface {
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
        ParameterRange::new(0.0, 1e10)
    }

    fn evaluate(&self, uv: Point2) -> Point3 {
        let u = uv.x;
        let v = uv.y.max(0.0); // v 必须 >= 0（从顶点开始）
        let sin_a = self.semi_angle.sin();
        let cos_a = self.semi_angle.cos();

        // 在垂直于轴线的平面内，计算圆周方向的单位向量
        let radial_dir = self.base_plane.u_axis() * u.cos() + self.base_plane.v_axis() * u.sin();

        // 圆锥上的点：顶点 + v * (sin(半角) * 径向方向 + cos(半角) * 轴线方向)
        self.apex + v * (sin_a * radial_dir + cos_a * self.axis_direction)
    }

    fn normal(&self, uv: Point2) -> Vector3 {
        let u = uv.x;
        let sin_a = self.semi_angle.sin();
        let cos_a = self.semi_angle.cos();

        // 径向方向（在基础平面内）
        let radial_dir = self.base_plane.u_axis() * u.cos() + self.base_plane.v_axis() * u.sin();

        // 法向量：垂直于圆锥表面
        // 法向量 = normalize(径向方向 - tan(半角) * 轴线方向)
        // 简化：法向量 = normalize(径向方向 * cos(半角) - 轴线方向 * sin(半角))
        let normal_vec = radial_dir * cos_a - self.axis_direction * sin_a;
        normalize_or_zero(normal_vec)
    }

    fn derivatives(&self, uv: Point2) -> SurfaceDerivatives {
        let u = uv.x;
        let v = uv.y.max(0.0);
        let sin_a = self.semi_angle.sin();
        let cos_a = self.semi_angle.cos();

        // U 方向导数：圆周切线方向
        let du = self.base_plane.u_axis() * (-v * sin_a * u.sin())
            + self.base_plane.v_axis() * (v * sin_a * u.cos());

        // V 方向导数：沿圆锥表面的方向（径向 + 轴向）
        let radial_dir = self.base_plane.u_axis() * u.cos() + self.base_plane.v_axis() * u.sin();
        let dv = sin_a * radial_dir + cos_a * self.axis_direction;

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
    fn test_conical_surface_creation() {
        let apex = Point3::ZERO;
        let axis = Vector3::Z;
        let origin = Point3::ZERO;
        let u_axis = Vector3::X;
        let v_axis = Vector3::Y;
        let base_plane = PlaneSurface::new(origin, u_axis, v_axis).unwrap();
        let semi_angle = std::f64::consts::PI / 4.0; // 45度
        let surface = ConicalSurface::new(apex, axis, base_plane, semi_angle);
        assert!(surface.is_some());
    }

    #[test]
    fn test_conical_surface_invalid_angle() {
        let apex = Point3::ZERO;
        let axis = Vector3::Z;
        let origin = Point3::ZERO;
        let u_axis = Vector3::X;
        let v_axis = Vector3::Y;
        let base_plane = PlaneSurface::new(origin, u_axis, v_axis).unwrap();

        // 半角必须 > 0 且 < π/2
        let surface1 = ConicalSurface::new(apex, axis, base_plane, 0.0);
        assert!(surface1.is_none());

        let surface2 = ConicalSurface::new(apex, axis, base_plane, std::f64::consts::PI / 2.0);
        assert!(surface2.is_none());
    }

    #[test]
    fn test_conical_surface_evaluate() {
        let apex = Point3::ZERO;
        let axis = Vector3::Z;
        let origin = Point3::ZERO;
        let u_axis = Vector3::X;
        let v_axis = Vector3::Y;
        let base_plane = PlaneSurface::new(origin, u_axis, v_axis).unwrap();
        let semi_angle = std::f64::consts::PI / 4.0; // 45度，tan(45°) = 1
        let surface = ConicalSurface::new(apex, axis, base_plane, semi_angle).unwrap();

        // u=0, v=√2 应在 (1, 0, 1)（因为 sin(45°) = cos(45°) = √2/2，v*sin(45°) = 1）
        let p00 = surface.evaluate(Point2::new(0.0, 2.0_f64.sqrt()));
        let expected = Point3::new(1.0, 0.0, 1.0);
        assert!((p00 - expected).length() < 1e-10);

        // u=π/2, v=√2 应在 (0, 1, 1)
        let p90 = surface.evaluate(Point2::new(std::f64::consts::PI / 2.0, 2.0_f64.sqrt()));
        let expected90 = Point3::new(0.0, 1.0, 1.0);
        assert!((p90 - expected90).length() < 1e-10);
    }

    #[test]
    fn test_conical_surface_radius_at_distance() {
        let apex = Point3::ZERO;
        let axis = Vector3::Z;
        let origin = Point3::ZERO;
        let u_axis = Vector3::X;
        let v_axis = Vector3::Y;
        let base_plane = PlaneSurface::new(origin, u_axis, v_axis).unwrap();
        let semi_angle = std::f64::consts::PI / 4.0; // 45度
        let surface = ConicalSurface::new(apex, axis, base_plane, semi_angle).unwrap();

        // 在距离 1 处，半径应为 tan(45°) = 1
        let radius = surface.radius_at_distance(1.0);
        assert!((radius - 1.0).abs() < 1e-10);
    }

    #[test]
    fn test_conical_surface_offset() {
        let apex = Point3::ZERO;
        let axis = Vector3::Z;
        let origin = Point3::ZERO;
        let u_axis = Vector3::X;
        let v_axis = Vector3::Y;
        let base_plane = PlaneSurface::new(origin, u_axis, v_axis).unwrap();
        let semi_angle = std::f64::consts::PI / 4.0; // 45度
        let surface = ConicalSurface::new(apex, axis, base_plane, semi_angle).unwrap();

        let offset = surface.offset(1.0).expect("offset should succeed");
        let sin_a = semi_angle.sin();
        let expected_apex = apex - axis * (1.0 / sin_a);
        assert!((offset.apex() - expected_apex).length() < 1e-9);

        let u = 0.3;
        let v = 2.0;
        let p_original = surface.evaluate(Point2::new(u, v));
        let p_offset = offset.evaluate(Point2::new(u, v));
        let normal = surface.normal(Point2::new(u, v));
        assert!(((p_offset - p_original).dot(normal) - 1.0).abs() < 1e-4);

        assert!(surface.offset(0.0).is_some());
    }
}

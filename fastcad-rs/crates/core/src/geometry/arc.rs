//! 圆弧曲线实现。

use super::bspline::{ParameterRange, ParametricCurve3D};
use crate::geometry::plane::PlaneSurface;
use crate::math::{Point3, Vector3};
use serde::{Deserialize, Serialize};

/// 三维圆弧曲线，位于指定平面内。
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Arc {
    plane: PlaneSurface,
    center: Point3,
    radius: f64,
    start_angle: f64,
    sweep_angle: f64,
}

impl Arc {
    /// 通过平面、中心、半径和角度范围创建圆弧。
    ///
    /// - `plane`: 包含圆弧的平面
    /// - `center`: 圆心（在平面内）
    /// - `radius`: 半径（必须 > 0）
    /// - `start_angle`: 起始角度（弧度）
    /// - `sweep_angle`: 扫掠角度（弧度），正值为逆时针
    pub fn new(
        plane: PlaneSurface,
        center: Point3,
        radius: f64,
        start_angle: f64,
        sweep_angle: f64,
    ) -> Option<Self> {
        if radius <= 0.0 || radius.is_infinite() || radius.is_nan() {
            return None;
        }
        Some(Self {
            plane,
            center,
            radius,
            start_angle,
            sweep_angle,
        })
    }

    /// 返回包含圆弧的平面。
    #[inline]
    pub fn plane(&self) -> PlaneSurface {
        self.plane
    }

    /// 返回圆心。
    #[inline]
    pub fn center(&self) -> Point3 {
        self.center
    }

    /// 返回半径。
    #[inline]
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// 返回起始角度（弧度）。
    #[inline]
    pub fn start_angle(&self) -> f64 {
        self.start_angle
    }

    /// 返回扫掠角度（弧度）。
    #[inline]
    pub fn sweep_angle(&self) -> f64 {
        self.sweep_angle
    }

    /// 计算给定角度对应的三维点。
    pub fn point_at_angle(&self, angle: f64) -> Point3 {
        let local_center = self.plane.to_local(self.center);
        use crate::math::Point2;
        let local_point = Point2::new(
            local_center.x + self.radius * angle.cos(),
            local_center.y + self.radius * angle.sin(),
        );
        self.plane.to_world(local_point)
    }
}

impl ParametricCurve3D for Arc {
    fn degree(&self) -> usize {
        2 // 圆弧是二次曲线
    }

    fn domain(&self) -> ParameterRange {
        ParameterRange::new(0.0, 1.0)
    }

    fn evaluate(&self, parameter: f64) -> Point3 {
        let t = parameter.clamp(0.0, 1.0);
        let angle = self.start_angle + t * self.sweep_angle;
        self.point_at_angle(angle)
    }

    fn derivative(&self, parameter: f64, order: usize) -> Vector3 {
        if order == 0 {
            return Vector3::ZERO;
        }
        if order > 2 {
            // 圆弧的三阶及以上导数为零
            return Vector3::ZERO;
        }
        let t = parameter.clamp(0.0, 1.0);
        let angle = self.start_angle + t * self.sweep_angle;
        if order == 1 {
            // 一阶导数：切向量
            let dx = -self.radius * angle.sin() * self.sweep_angle;
            let dy = self.radius * angle.cos() * self.sweep_angle;
            let local_dir = Vector3::new(dx, dy, 0.0);
            self.plane.u_axis() * local_dir.x + self.plane.v_axis() * local_dir.y
        } else {
            // 二阶导数：法向量
            let dx2 = -self.radius * angle.cos() * self.sweep_angle * self.sweep_angle;
            let dy2 = -self.radius * angle.sin() * self.sweep_angle * self.sweep_angle;
            let local_dir2 = Vector3::new(dx2, dy2, 0.0);
            self.plane.u_axis() * local_dir2.x + self.plane.v_axis() * local_dir2.y
        }
    }

    fn is_periodic(&self) -> bool {
        // 圆弧通常不是周期的，除非是完整圆（但参数范围仍为 0..1）
        false
    }

    fn clone_box(&self) -> Box<dyn ParametricCurve3D> {
        Box::new(*self)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_arc_creation() {
        let origin = Point3::ZERO;
        let u_axis = Vector3::X;
        let v_axis = Vector3::Y;
        let plane = PlaneSurface::new(origin, u_axis, v_axis).unwrap();
        let center = Point3::ZERO;
        let radius = 1.0;
        let arc = Arc::new(plane, center, radius, 0.0, std::f64::consts::PI / 2.0);
        assert!(arc.is_some());
    }

    #[test]
    fn test_arc_invalid_radius() {
        let origin = Point3::ZERO;
        let u_axis = Vector3::X;
        let v_axis = Vector3::Y;
        let plane = PlaneSurface::new(origin, u_axis, v_axis).unwrap();
        let center = Point3::ZERO;
        let arc = Arc::new(plane, center, -1.0, 0.0, std::f64::consts::PI / 2.0);
        assert!(arc.is_none());
    }

    #[test]
    fn test_arc_evaluate() {
        let origin = Point3::ZERO;
        let u_axis = Vector3::X;
        let v_axis = Vector3::Y;
        let plane = PlaneSurface::new(origin, u_axis, v_axis).unwrap();
        let center = Point3::ZERO;
        let radius = 1.0;
        let arc = Arc::new(plane, center, radius, 0.0, std::f64::consts::PI / 2.0).unwrap();

        // 起始点应在 (1, 0, 0)
        let p0 = arc.evaluate(0.0);
        let expected_start = Point3::new(1.0, 0.0, 0.0);
        assert!((p0 - expected_start).length() < 1e-10);

        // 参数 0.5 应位于四分之一圆的中点（45°）
        let p05 = arc.evaluate(0.5);
        let expected_mid = Point3::new(
            std::f64::consts::FRAC_1_SQRT_2,
            std::f64::consts::FRAC_1_SQRT_2,
            0.0,
        );
        assert!((p05 - expected_mid).length() < 1e-10);

        // 终点应在 (0, 1, 0) 附近（π/2）
        let p1 = arc.evaluate(1.0);
        let expected_end = Point3::new(0.0, 1.0, 0.0);
        assert!((p1 - expected_end).length() < 1e-10);
    }

    #[test]
    fn test_arc_derivative() {
        let origin = Point3::ZERO;
        let u_axis = Vector3::X;
        let v_axis = Vector3::Y;
        let plane = PlaneSurface::new(origin, u_axis, v_axis).unwrap();
        let center = Point3::ZERO;
        let radius = 1.0;
        let arc = Arc::new(plane, center, radius, 0.0, std::f64::consts::PI / 2.0).unwrap();

        // 在起始点，切线方向应为 (0, 1, 0)
        let deriv = arc.derivative(0.0, 1);
        let expected_dir = Vector3::new(0.0, std::f64::consts::PI / 2.0, 0.0);
        assert!((deriv.normalize() - expected_dir.normalize()).length() < 1e-10);
    }
}

//! 直线曲线实现。

use super::bspline::{ParameterRange, ParametricCurve3D};
use crate::math::{normalize_or_zero, Point3, Vector3};
use serde::{Deserialize, Serialize};

/// 三维直线段曲线，由起点和终点定义。
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Line {
    start: Point3,
    end: Point3,
}

impl Line {
    /// 通过起点和终点创建直线。
    pub fn new(start: Point3, end: Point3) -> Self {
        Self { start, end }
    }

    /// 返回起点。
    #[inline]
    pub fn start(&self) -> Point3 {
        self.start
    }

    /// 返回终点。
    #[inline]
    pub fn end(&self) -> Point3 {
        self.end
    }

    /// 返回直线方向向量（已归一化）。
    pub fn direction(&self) -> Vector3 {
        normalize_or_zero(self.end - self.start)
    }

    /// 返回直线长度。
    #[inline]
    pub fn length(&self) -> f64 {
        (self.end - self.start).length()
    }
}

impl ParametricCurve3D for Line {
    fn degree(&self) -> usize {
        1
    }

    fn domain(&self) -> ParameterRange {
        ParameterRange::new(0.0, 1.0)
    }

    fn evaluate(&self, parameter: f64) -> Point3 {
        let t = parameter.clamp(0.0, 1.0);
        self.start + t * (self.end - self.start)
    }

    fn derivative(&self, _parameter: f64, order: usize) -> Vector3 {
        if order == 0 {
            return Vector3::ZERO;
        }
        if order > 1 {
            // 直线的二阶及以上导数为零
            return Vector3::ZERO;
        }
        // 一阶导数：方向向量（与参数无关）
        self.end - self.start
    }

    fn is_periodic(&self) -> bool {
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
    fn test_line_creation() {
        let start = Point3::new(0.0, 0.0, 0.0);
        let end = Point3::new(1.0, 0.0, 0.0);
        let line = Line::new(start, end);
        assert_eq!(line.start(), start);
        assert_eq!(line.end(), end);
        assert_eq!(line.degree(), 1);
        assert!((line.length() - 1.0).abs() < 1e-10);
    }

    #[test]
    fn test_line_evaluate() {
        let start = Point3::new(0.0, 0.0, 0.0);
        let end = Point3::new(2.0, 0.0, 0.0);
        let line = Line::new(start, end);

        let p0 = line.evaluate(0.0);
        assert!((p0 - start).length() < 1e-10);

        let p1 = line.evaluate(1.0);
        assert!((p1 - end).length() < 1e-10);

        let p05 = line.evaluate(0.5);
        let expected = Point3::new(1.0, 0.0, 0.0);
        assert!((p05 - expected).length() < 1e-10);

        // 测试参数超出范围
        let p_out = line.evaluate(2.0);
        assert!((p_out - end).length() < 1e-10);
    }

    #[test]
    fn test_line_derivative() {
        let start = Point3::new(0.0, 0.0, 0.0);
        let end = Point3::new(1.0, 2.0, 3.0);
        let line = Line::new(start, end);

        let dir = line.derivative(0.0, 1);
        let expected = end - start;
        assert!((dir - expected).length() < 1e-10);

        // 二阶导数应为零
        let d2 = line.derivative(0.5, 2);
        assert!(d2.length() < 1e-10);
    }

    #[test]
    fn test_line_direction() {
        let start = Point3::new(0.0, 0.0, 0.0);
        let end = Point3::new(3.0, 4.0, 0.0);
        let line = Line::new(start, end);

        let dir = line.direction();
        let expected_len = (end - start).normalize();
        assert!((dir - expected_len).length() < 1e-10);
    }
}

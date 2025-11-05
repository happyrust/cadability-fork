//! 折线（2D/3D）工具。

use crate::{
    math::{Point2, Point3},
    tolerance::Tolerance,
};
use serde::{Deserialize, Serialize};

/// 折线最近点结果。
#[derive(Debug, Clone, PartialEq)]
pub struct ClosestPoint<T> {
    /// 投影点。
    pub point: T,
    /// 所在线段索引。
    pub segment: usize,
    /// 折线累计弧长参数。
    pub parameter: f64,
    /// 到目标点的距离。
    pub distance: f64,
}

/// 二维折线。
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Polyline2 {
    points: Vec<Point2>,
    closed: bool,
}

impl Polyline2 {
    /// 创建折线，自动检测首尾是否闭合。
    pub fn new<I: Into<Vec<Point2>>>(points: I, tol: Tolerance) -> Self {
        let mut pts = points.into();
        let closed = is_closed_2d(&pts, tol);
        if closed {
            pts.pop();
        }
        Self {
            points: pts,
            closed,
        }
    }

    /// 顶点数量。
    pub fn len(&self) -> usize {
        self.points.len()
    }

    /// 是否闭合。
    pub fn is_closed(&self) -> bool {
        self.closed
    }

    /// 总线段数。
    pub fn segment_count(&self) -> usize {
        segment_count(self.points.len(), self.closed)
    }

    /// 获取点列表。
    pub fn points(&self) -> &[Point2] {
        &self.points
    }

    /// 折线长度。
    pub fn length(&self) -> f64 {
        accumulate_length2(&self.points, self.closed)
    }

    /// 最近点查询。
    pub fn closest_point(&self, target: Point2) -> Option<ClosestPoint<Point2>> {
        closest_point_2d(&self.points, self.closed, target)
    }
}

/// 三维折线。
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Polyline3 {
    points: Vec<Point3>,
    closed: bool,
}

impl Polyline3 {
    /// 创建折线，自动检测首尾是否闭合。
    pub fn new<I: Into<Vec<Point3>>>(points: I, tol: Tolerance) -> Self {
        let mut pts = points.into();
        let closed = is_closed_3d(&pts, tol);
        if closed {
            pts.pop();
        }
        Self {
            points: pts,
            closed,
        }
    }

    /// 顶点数量。
    pub fn len(&self) -> usize {
        self.points.len()
    }

    /// 是否闭合。
    pub fn is_closed(&self) -> bool {
        self.closed
    }

    /// 总线段数。
    pub fn segment_count(&self) -> usize {
        segment_count(self.points.len(), self.closed)
    }

    /// 获取点列表。
    pub fn points(&self) -> &[Point3] {
        &self.points
    }

    /// 长度。
    pub fn length(&self) -> f64 {
        accumulate_length3(&self.points, self.closed)
    }

    /// 最近点查询。
    pub fn closest_point(&self, target: Point3) -> Option<ClosestPoint<Point3>> {
        closest_point_3d(&self.points, self.closed, target)
    }
}

fn is_closed_2d(points: &[Point2], tol: Tolerance) -> bool {
    if points.len() < 2 {
        return false;
    }
    let distance = points[0].distance(*points.last().unwrap());
    tol.equals_distance(distance, 0.0)
}

fn is_closed_3d(points: &[Point3], tol: Tolerance) -> bool {
    if points.len() < 2 {
        return false;
    }
    let distance = points[0].distance(*points.last().unwrap());
    tol.equals_distance(distance, 0.0)
}

fn segment_count(vertex_count: usize, closed: bool) -> usize {
    match vertex_count {
        0 | 1 => 0,
        n if closed => n,
        n => n - 1,
    }
}

fn accumulate_length2(points: &[Point2], closed: bool) -> f64 {
    if points.len() < 2 {
        return 0.0;
    }
    let mut length = 0.0;
    for win in points.windows(2) {
        length += win[1].distance(win[0]);
    }
    if closed {
        length += points[0].distance(*points.last().unwrap());
    }
    length
}

fn accumulate_length3(points: &[Point3], closed: bool) -> f64 {
    if points.len() < 2 {
        return 0.0;
    }
    let mut length = 0.0;
    for win in points.windows(2) {
        length += win[1].distance(win[0]);
    }
    if closed {
        length += points[0].distance(*points.last().unwrap());
    }
    length
}

fn closest_point_2d(
    points: &[Point2],
    closed: bool,
    target: Point2,
) -> Option<ClosestPoint<Point2>> {
    if points.len() < 2 {
        return None;
    }
    let mut best: Option<ClosestPoint<Point2>> = None;
    let mut accumulated = 0.0;
    let segments = segment_count(points.len(), closed);
    for i in 0..segments {
        let a = points[i];
        let b = if i + 1 < points.len() {
            points[i + 1]
        } else {
            points[0]
        };
        let dir = b - a;
        let len_sq = dir.length_squared();
        if len_sq <= f64::EPSILON {
            continue;
        }
        let seg_len = len_sq.sqrt();
        let t = ((target - a).dot(dir) / len_sq).clamp(0.0, 1.0);
        let proj = a + dir * t;
        let distance = (target - proj).length();
        let parameter = accumulated + seg_len * t;
        accumulated += seg_len;
        best = update_best(best, proj, distance, i, parameter);
    }
    best
}

fn closest_point_3d(
    points: &[Point3],
    closed: bool,
    target: Point3,
) -> Option<ClosestPoint<Point3>> {
    if points.len() < 2 {
        return None;
    }
    let mut best: Option<ClosestPoint<Point3>> = None;
    let mut accumulated = 0.0;
    let segments = segment_count(points.len(), closed);
    for i in 0..segments {
        let a = points[i];
        let b = if i + 1 < points.len() {
            points[i + 1]
        } else {
            points[0]
        };
        let dir = b - a;
        let len_sq = dir.length_squared();
        if len_sq <= f64::EPSILON {
            continue;
        }
        let seg_len = len_sq.sqrt();
        let t = ((target - a).dot(dir) / len_sq).clamp(0.0, 1.0);
        let proj = a + dir * t;
        let distance = (target - proj).length();
        let parameter = accumulated + seg_len * t;
        accumulated += seg_len;
        best = update_best(best, proj, distance, i, parameter);
    }
    best
}

fn update_best<T>(
    current: Option<ClosestPoint<T>>,
    point: T,
    distance: f64,
    segment: usize,
    parameter: f64,
) -> Option<ClosestPoint<T>> {
    match current {
        Some(best) if distance >= best.distance => Some(best),
        _ => Some(ClosestPoint {
            point,
            segment,
            parameter,
            distance,
        }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;

    #[test]
    fn length_and_closure() {
        let tol = Tolerance::default();
        let pl = Polyline2::new(
            vec![
                Point2::new(0.0, 0.0),
                Point2::new(1.0, 0.0),
                Point2::new(1.0, 1.0),
                Point2::new(0.0, 1.0),
                Point2::new(0.0, 0.0),
            ],
            tol,
        );
        assert!(pl.is_closed());
        assert_abs_diff_eq!(pl.length(), 4.0, epsilon = 1e-12);
    }

    #[test]
    fn closest_point_linear() {
        let tol = Tolerance::default();
        let pl = Polyline3::new(
            vec![Point3::new(0.0, 0.0, 0.0), Point3::new(2.0, 0.0, 0.0)],
            tol,
        );
        let target = Point3::new(0.5, 1.0, 0.0);
        let cp = pl.closest_point(target).unwrap();
        assert!((cp.point - Point3::new(0.5, 0.0, 0.0)).length() <= 1e-12);
        assert_abs_diff_eq!(cp.distance, 1.0, epsilon = 1e-12);
        assert_abs_diff_eq!(cp.parameter, 0.5, epsilon = 1e-12);
    }
}

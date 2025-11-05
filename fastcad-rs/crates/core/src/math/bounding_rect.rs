use super::{Point2, Vector2};

/// 二维轴对齐包围矩形。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoundingRect {
    left: f64,
    right: f64,
    bottom: f64,
    top: f64,
}

impl BoundingRect {
    /// 空矩形。
    pub fn empty() -> Self {
        Self {
            left: f64::INFINITY,
            right: f64::NEG_INFINITY,
            bottom: f64::INFINITY,
            top: f64::NEG_INFINITY,
        }
    }

    /// 无限矩形。
    pub fn infinite() -> Self {
        Self {
            left: f64::NEG_INFINITY,
            right: f64::INFINITY,
            bottom: f64::NEG_INFINITY,
            top: f64::INFINITY,
        }
    }

    /// 通过中心和半宽/半高构造。
    pub fn from_center_half_size(center: Point2, half_width: f64, half_height: f64) -> Self {
        Self {
            left: center.x - half_width.abs(),
            right: center.x + half_width.abs(),
            bottom: center.y - half_height.abs(),
            top: center.y + half_height.abs(),
        }
    }

    /// 通过左右下上边界构造。
    pub fn from_bounds(left: f64, bottom: f64, right: f64, top: f64) -> Self {
        Self {
            left: left.min(right),
            right: left.max(right),
            bottom: bottom.min(top),
            top: bottom.max(top),
        }
    }

    /// 通过点集合构造。
    pub fn from_points<I>(points: I) -> Option<Self>
    where
        I: IntoIterator<Item = Point2>,
    {
        let mut rect = Self::empty();
        let mut has = false;
        for p in points {
            rect.include_point(p);
            has = true;
        }
        if has {
            Some(rect)
        } else {
            None
        }
    }

    /// 左边界。
    pub fn left(&self) -> f64 {
        self.left
    }
    /// 右边界。
    pub fn right(&self) -> f64 {
        self.right
    }
    /// 下边界。
    pub fn bottom(&self) -> f64 {
        self.bottom
    }
    /// 上边界。
    pub fn top(&self) -> f64 {
        self.top
    }

    /// 宽度。
    pub fn width(&self) -> f64 {
        if self.is_empty() {
            0.0
        } else {
            self.right - self.left
        }
    }

    /// 高度。
    pub fn height(&self) -> f64 {
        if self.is_empty() {
            0.0
        } else {
            self.top - self.bottom
        }
    }

    /// 中心点。
    pub fn center(&self) -> Point2 {
        Point2::new(
            (self.left + self.right) * 0.5,
            (self.bottom + self.top) * 0.5,
        )
    }

    /// 判断是否为空。
    pub fn is_empty(&self) -> bool {
        self.left > self.right || self.bottom > self.top
    }

    /// 判断是否无限大。
    pub fn is_infinite(&self) -> bool {
        self.left.is_infinite()
            || self.right.is_infinite()
            || self.bottom.is_infinite()
            || self.top.is_infinite()
    }

    /// 扩展以包含指定点。
    pub fn include_point(&mut self, point: Point2) {
        if self.is_empty() {
            self.left = point.x;
            self.right = point.x;
            self.bottom = point.y;
            self.top = point.y;
        } else {
            if point.x < self.left {
                self.left = point.x;
            }
            if point.x > self.right {
                self.right = point.x;
            }
            if point.y < self.bottom {
                self.bottom = point.y;
            }
            if point.y > self.top {
                self.top = point.y;
            }
        }
    }

    /// 扩展以包含另一个矩形。
    pub fn include_rect(&mut self, other: &Self) {
        if other.is_empty() {
            return;
        }
        if self.is_empty() {
            *self = *other;
        } else {
            if other.left < self.left {
                self.left = other.left;
            }
            if other.right > self.right {
                self.right = other.right;
            }
            if other.bottom < self.bottom {
                self.bottom = other.bottom;
            }
            if other.top > self.top {
                self.top = other.top;
            }
        }
    }

    /// 判断是否包含点（考虑容差）。
    pub fn contains_point(&self, point: Point2, tol: f64) -> bool {
        if self.is_empty() {
            return false;
        }
        point.x >= self.left - tol
            && point.x <= self.right + tol
            && point.y >= self.bottom - tol
            && point.y <= self.top + tol
    }

    /// 判断是否与另一个矩形相交。
    pub fn intersects(&self, other: &Self, tol: f64) -> bool {
        if self.is_empty() || other.is_empty() {
            return false;
        }
        self.right + tol >= other.left
            && other.right + tol >= self.left
            && self.top + tol >= other.bottom
            && other.top + tol >= self.bottom
    }

    /// 以 `(min,max)` 返回边界点。
    pub fn as_bounds(&self) -> (Point2, Point2) {
        (
            Point2::new(self.left, self.bottom),
            Point2::new(self.right, self.top),
        )
    }

    /// 返回尺寸向量。
    pub fn size(&self) -> Vector2 {
        Vector2::new(self.width(), self.height())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bounding_rect_basic() {
        let mut rect = BoundingRect::empty();
        rect.include_point(Point2::new(1.0, 2.0));
        rect.include_point(Point2::new(-1.0, -3.0));
        assert_eq!(rect.left(), -1.0);
        assert_eq!(rect.right(), 1.0);
        assert_eq!(rect.bottom(), -3.0);
        assert_eq!(rect.top(), 2.0);
        assert!(rect.contains_point(Point2::new(0.0, -1.0), 1e-9));
        assert!(!rect.contains_point(Point2::new(3.0, 0.0), 1e-9));
    }

    #[test]
    fn bounding_rect_intersects() {
        let a = BoundingRect::from_bounds(0.0, 0.0, 2.0, 1.0);
        let b = BoundingRect::from_bounds(1.5, -0.5, 3.0, 0.5);
        assert!(a.intersects(&b, 1e-9));
        let c = BoundingRect::from_bounds(2.1, 0.0, 3.0, 1.0);
        assert!(!a.intersects(&c, 1e-9));
    }
}

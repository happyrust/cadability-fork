use super::{Point3, Vector3};

/// 轴对齐包围盒。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoundingBox {
    min: Point3,
    max: Point3,
}

impl BoundingBox {
    /// 创建空包围盒。
    pub fn empty() -> Self {
        Self {
            min: Point3::splat(f64::INFINITY),
            max: Point3::splat(f64::NEG_INFINITY),
        }
    }

    /// 根据点集合创建包围盒。
    pub fn from_points<I>(points: I) -> Option<Self>
    where
        I: IntoIterator<Item = Point3>,
    {
        let mut bbox = Self::empty();
        let mut has_point = false;
        for point in points {
            bbox.include_point(point);
            has_point = true;
        }
        if has_point {
            Some(bbox)
        } else {
            None
        }
    }

    /// 返回最小角点。
    pub fn min(&self) -> Point3 {
        self.min
    }

    /// 返回最大角点。
    pub fn max(&self) -> Point3 {
        self.max
    }

    /// 返回包围盒尺寸向量。
    pub fn size(&self) -> Vector3 {
        self.max - self.min
    }

    /// 返回包围盒中心。
    pub fn center(&self) -> Point3 {
        (self.min + self.max) * 0.5
    }

    /// 判断是否为空包围盒。
    pub fn is_empty(&self) -> bool {
        self.min.x > self.max.x || self.min.y > self.max.y || self.min.z > self.max.z
    }

    /// 扩展包围盒以包含指定点。
    pub fn include_point(&mut self, point: Point3) {
        if self.is_empty() {
            self.min = point;
            self.max = point;
        } else {
            self.min = self.min.min(point);
            self.max = self.max.max(point);
        }
    }

    /// 扩展包围盒以包含另一个包围盒。
    pub fn include_box(&mut self, other: &Self) {
        if other.is_empty() {
            return;
        }
        if self.is_empty() {
            *self = *other;
        } else {
            self.min = self.min.min(other.min);
            self.max = self.max.max(other.max);
        }
    }

    /// 判断是否包含给定点（考虑容差）。
    pub fn contains_point(&self, point: Point3, tol: f64) -> bool {
        if self.is_empty() {
            return false;
        }
        point.x >= self.min.x - tol
            && point.x <= self.max.x + tol
            && point.y >= self.min.y - tol
            && point.y <= self.max.y + tol
            && point.z >= self.min.z - tol
            && point.z <= self.max.z + tol
    }

    /// 判断是否与另一包围盒相交。
    pub fn intersects(&self, other: &Self, tol: f64) -> bool {
        if self.is_empty() || other.is_empty() {
            return false;
        }
        self.max.x + tol >= other.min.x
            && other.max.x + tol >= self.min.x
            && self.max.y + tol >= other.min.y
            && other.max.y + tol >= self.min.y
            && self.max.z + tol >= other.min.z
            && other.max.z + tol >= self.min.z
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bounding_box_from_points() {
        let points = [
            Point3::new(0.0, 1.0, 2.0),
            Point3::new(-1.0, 3.0, -2.0),
            Point3::new(2.5, -4.0, 0.5),
        ];
        let bbox = BoundingBox::from_points(points).expect("bbox");
        assert_eq!(bbox.min(), Point3::new(-1.0, -4.0, -2.0));
        assert_eq!(bbox.max(), Point3::new(2.5, 3.0, 2.0));
        let center = bbox.center();
        assert!((center - Point3::new(0.75, -0.5, 0.0)).length() <= 1e-12);
    }

    #[test]
    fn bounding_box_include_and_intersect() {
        let mut bbox = BoundingBox::empty();
        bbox.include_point(Point3::new(0.0, 0.0, 0.0));
        bbox.include_point(Point3::new(1.0, 2.0, 3.0));
        assert!(bbox.contains_point(Point3::new(0.5, 1.0, 1.5), 1e-9));
        assert!(!bbox.contains_point(Point3::new(1.1, 0.0, 0.0), 1e-9));

        let other =
            BoundingBox::from_points([Point3::new(0.5, -1.0, 1.0), Point3::new(2.0, 0.0, 2.0)])
                .expect("bbox");
        assert!(bbox.intersects(&other, 1e-9));
    }
}

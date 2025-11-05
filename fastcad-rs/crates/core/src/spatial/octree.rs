//! 八叉树空间索引实现。

use crate::math::{BoundingBox, Point3};
use std::{collections::HashSet, marker::PhantomData};

/// 可插入八叉树的对象必须实现的 trait。
pub trait OctTreeInsertable {
    /// 获取对象的包围盒。
    fn get_extent(&self, precision: f64) -> BoundingBox;

    /// 测试对象是否与给定包围盒相交。
    fn hit_test(&self, cube: &BoundingBox, precision: f64) -> bool;
}

/// 八叉树节点。
#[derive(Debug)]
struct Node<T: OctTreeInsertable> {
    /// 8个子节点：ppp, mpp, pmp, mmp, ppm, mpm, pmm, mmm
    /// 分别对应 (x+, y+, z+), (x-, y+, z+), ... 等8个象限
    children: Option<[Box<Node<T>>; 8]>,
    /// 当前节点包含的对象列表（叶子节点）。
    objects: Option<HashSet<usize>>,
    /// 父节点引用（使用弱引用避免循环）。
    parent: Option<*const Node<T>>,
    /// 节点深度。
    depth: usize,
    /// 节点中心。
    center: Point3,
    /// 节点大小（半边长）。
    size: f64,
    /// 节点包围盒。
    cube: BoundingBox,
    marker: PhantomData<T>,
}

impl<T: OctTreeInsertable> Node<T> {
    /// 创建根节点。
    fn new_root(center: Point3, size: f64) -> Self {
        let min = Point3::new(center.x - size, center.y - size, center.z - size);
        let max = Point3::new(center.x + size, center.y + size, center.z + size);
        let cube = BoundingBox::from_points([min, max]).unwrap();
        Self {
            children: None,
            objects: Some(HashSet::new()),
            parent: None,
            depth: 0,
            center,
            size,
            cube,
            marker: PhantomData,
        }
    }

    /// 创建子节点。
    fn new_child(parent: *const Node<T>, center: Point3, size: f64, depth: usize) -> Self {
        let min = Point3::new(center.x - size, center.y - size, center.z - size);
        let max = Point3::new(center.x + size, center.y + size, center.z + size);
        let cube = BoundingBox::from_points([min, max]).unwrap();
        Self {
            children: None,
            objects: Some(HashSet::new()),
            parent: Some(parent),
            depth,
            center,
            size,
            cube,
            marker: PhantomData,
        }
    }

    /// 判断是否为叶子节点。
    fn is_leaf(&self) -> bool {
        self.children.is_none()
    }

    /// 获取子节点索引（0-7）。
    fn get_child_index(&self, point: Point3) -> usize {
        let mut index = 0;
        if point.x >= self.center.x {
            index |= 1;
        }
        if point.y >= self.center.y {
            index |= 2;
        }
        if point.z >= self.center.z {
            index |= 4;
        }
        index
    }

    /// 创建8个子节点。
    fn split(&mut self) {
        if self.children.is_some() {
            return; // 已经分割
        }

        let half_size = self.size * 0.5;
        let new_depth = self.depth + 1;

        // 创建8个子节点
        let ppp = Box::new(Node::new_child(
            self as *const Node<T>,
            Point3::new(
                self.center.x + half_size,
                self.center.y + half_size,
                self.center.z + half_size,
            ),
            half_size,
            new_depth,
        ));
        let mpp = Box::new(Node::new_child(
            self as *const Node<T>,
            Point3::new(
                self.center.x - half_size,
                self.center.y + half_size,
                self.center.z + half_size,
            ),
            half_size,
            new_depth,
        ));
        let pmp = Box::new(Node::new_child(
            self as *const Node<T>,
            Point3::new(
                self.center.x + half_size,
                self.center.y - half_size,
                self.center.z + half_size,
            ),
            half_size,
            new_depth,
        ));
        let mmp = Box::new(Node::new_child(
            self as *const Node<T>,
            Point3::new(
                self.center.x - half_size,
                self.center.y - half_size,
                self.center.z + half_size,
            ),
            half_size,
            new_depth,
        ));
        let ppm = Box::new(Node::new_child(
            self as *const Node<T>,
            Point3::new(
                self.center.x + half_size,
                self.center.y + half_size,
                self.center.z - half_size,
            ),
            half_size,
            new_depth,
        ));
        let mpm = Box::new(Node::new_child(
            self as *const Node<T>,
            Point3::new(
                self.center.x - half_size,
                self.center.y + half_size,
                self.center.z - half_size,
            ),
            half_size,
            new_depth,
        ));
        let pmm = Box::new(Node::new_child(
            self as *const Node<T>,
            Point3::new(
                self.center.x + half_size,
                self.center.y - half_size,
                self.center.z - half_size,
            ),
            half_size,
            new_depth,
        ));
        let mmm = Box::new(Node::new_child(
            self as *const Node<T>,
            Point3::new(
                self.center.x - half_size,
                self.center.y - half_size,
                self.center.z - half_size,
            ),
            half_size,
            new_depth,
        ));

        self.children = Some([ppp, mpp, pmp, mmp, ppm, mpm, pmm, mmm]);
    }
}

/// 八叉树空间索引。
pub struct OctTree<T: OctTreeInsertable> {
    /// 根节点。
    root: Node<T>,
    /// 精度。
    precision: f64,
    /// 对象列表（使用索引引用）。
    objects: Vec<T>,
    /// 对象ID到索引的映射。
    object_ids: Vec<usize>,
    /// 最大深度（防止过度分割）。
    max_depth: usize,
}

impl<T: OctTreeInsertable> OctTree<T> {
    /// 创建新的八叉树。
    ///
    /// - `bounds`: 初始包围盒
    /// - `precision`: 精度
    pub fn new(bounds: BoundingBox, precision: f64) -> Self {
        let center = bounds.center();
        let size = {
            let s = bounds.size();
            s.x.max(s.y).max(s.z) * 0.5
        };
        let size = size.max(1.0); // 确保size > 0

        Self {
            root: Node::new_root(center, size),
            precision,
            objects: Vec::new(),
            object_ids: Vec::new(),
            max_depth: 20, // 默认最大深度
        }
    }

    /// 设置最大深度。
    pub fn set_max_depth(&mut self, depth: usize) {
        self.max_depth = depth;
    }

    /// 添加对象到八叉树。
    pub fn add_object(&mut self, object: T) -> usize {
        let id = self.objects.len();
        self.objects.push(object);
        self.object_ids.push(id);
        self.insert_object(id);
        id
    }

    /// 插入对象到树中。
    fn insert_object(&mut self, object_id: usize) {
        let object = &self.objects[object_id];
        let extent = object.get_extent(self.precision);

        if extent.is_empty() {
            return;
        }

        Self::insert_recursive(
            &mut self.root,
            object_id,
            &extent,
            self.precision,
            self.max_depth,
            &self.objects,
        );
    }

    /// 递归插入对象。
    fn insert_recursive(
        node: &mut Node<T>,
        object_id: usize,
        extent: &BoundingBox,
        precision: f64,
        max_depth: usize,
        objects: &[T],
    ) {
        // 检查对象是否与节点相交
        if !node.cube.intersects(extent, precision) {
            return;
        }

        if node.is_leaf() {
            // 叶子节点：添加到对象列表
            let objects_to_redistribute = if let Some(node_objects) = node.objects.as_mut() {
                node_objects.insert(object_id);

                // 如果对象数量过多且未达到最大深度，则分割节点
                if node_objects.len() > 10 && node.depth < max_depth {
                    let collected: Vec<_> = node_objects.iter().copied().collect();
                    node_objects.clear();
                    Some(collected)
                } else {
                    None
                }
            } else {
                None
            };

            if let Some(objects_to_redistribute) = objects_to_redistribute {
                node.split();
                if let Some(ref mut children) = node.children {
                    for obj_id in objects_to_redistribute {
                        let obj_extent = objects[obj_id].get_extent(precision);
                        for child in children.iter_mut() {
                            Self::insert_recursive(
                                child,
                                obj_id,
                                &obj_extent,
                                precision,
                                max_depth,
                                objects,
                            );
                        }
                    }
                }
            }
        } else {
            // 非叶子节点：递归插入到子节点
            if let Some(ref mut children) = node.children {
                for child in children.iter_mut() {
                    Self::insert_recursive(child, object_id, extent, precision, max_depth, objects);
                }
            }
        }
    }

    /// 查询与给定包围盒相交的所有对象。
    pub fn query(&self, bounds: &BoundingBox) -> Vec<usize> {
        let mut result = HashSet::new();
        Self::query_recursive(
            &self.root,
            bounds,
            self.precision,
            &self.objects,
            &mut result,
        );
        result.into_iter().collect()
    }

    /// 递归查询。
    fn query_recursive(
        node: &Node<T>,
        bounds: &BoundingBox,
        precision: f64,
        objects: &[T],
        result: &mut HashSet<usize>,
    ) {
        if !node.cube.intersects(bounds, precision) {
            return;
        }

        if node.is_leaf() {
            if let Some(ref node_objects) = node.objects {
                for &obj_id in node_objects {
                    let obj_extent = objects[obj_id].get_extent(precision);
                    if bounds.intersects(&obj_extent, precision)
                        && objects[obj_id].hit_test(bounds, precision)
                    {
                        result.insert(obj_id);
                    }
                }
            }
        } else {
            if let Some(ref children) = node.children {
                for child in children.iter() {
                    Self::query_recursive(child, bounds, precision, objects, result);
                }
            }
        }
    }

    /// 获取对象引用。
    pub fn get_object(&self, id: usize) -> Option<&T> {
        self.objects.get(id)
    }

    /// 返回所有对象。
    pub fn all_objects(&self) -> &[T] {
        &self.objects
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::BoundingBox;

    struct TestObject {
        bbox: BoundingBox,
    }

    impl OctTreeInsertable for TestObject {
        fn get_extent(&self, _precision: f64) -> BoundingBox {
            self.bbox
        }

        fn hit_test(&self, cube: &BoundingBox, precision: f64) -> bool {
            self.bbox.intersects(cube, precision)
        }
    }

    #[test]
    fn test_octree_basic() {
        let bounds =
            BoundingBox::from_points([Point3::new(0.0, 0.0, 0.0), Point3::new(10.0, 10.0, 10.0)])
                .unwrap();
        let mut tree = OctTree::new(bounds, 1e-9);

        let obj1 = TestObject {
            bbox: BoundingBox::from_points([
                Point3::new(1.0, 1.0, 1.0),
                Point3::new(2.0, 2.0, 2.0),
            ])
            .unwrap(),
        };
        let obj2 = TestObject {
            bbox: BoundingBox::from_points([
                Point3::new(3.0, 3.0, 3.0),
                Point3::new(4.0, 4.0, 4.0),
            ])
            .unwrap(),
        };

        let id1 = tree.add_object(obj1);
        let id2 = tree.add_object(obj2);

        // 查询包含obj1的区域
        let query_box =
            BoundingBox::from_points([Point3::new(0.5, 0.5, 0.5), Point3::new(2.5, 2.5, 2.5)])
                .unwrap();
        let results = tree.query(&query_box);
        assert!(results.contains(&id1));
        assert!(!results.contains(&id2));
    }
}

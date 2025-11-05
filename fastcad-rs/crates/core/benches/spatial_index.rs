//! 空间索引性能基准测试。

use criterion::{black_box, criterion_group, criterion_main, Criterion};
use fastcad_core::{
    math::{BoundingBox, Point3},
    spatial::{OctTree, OctTreeInsertable},
};

#[derive(Clone)]
struct TestObject {
    bbox: BoundingBox,
    id: usize,
}

impl OctTreeInsertable for TestObject {
    fn get_extent(&self, _precision: f64) -> BoundingBox {
        self.bbox
    }

    fn hit_test(&self, cube: &BoundingBox, precision: f64) -> bool {
        self.bbox.intersects(cube, precision)
    }
}

fn create_test_objects(count: usize) -> Vec<TestObject> {
    (0..count)
        .map(|i| {
            let x = (i % 10) as f64;
            let y = ((i / 10) % 10) as f64;
            let z = (i / 100) as f64;
            TestObject {
                bbox: BoundingBox::from_points([
                    Point3::new(x, y, z),
                    Point3::new(x + 0.5, y + 0.5, z + 0.5),
                ])
                .unwrap(),
                id: i,
            }
        })
        .collect()
}

fn bench_octree_insert(c: &mut Criterion) {
    let objects = create_test_objects(1000);
    let bounds =
        BoundingBox::from_points([Point3::new(0.0, 0.0, 0.0), Point3::new(10.0, 10.0, 10.0)])
            .unwrap();

    c.bench_function("octree_insert_1000", |b| {
        b.iter(|| {
            let mut tree = OctTree::new(black_box(bounds), 1e-9);
            for obj in &objects {
                tree.add_object(black_box(obj.clone()));
            }
            black_box(tree)
        })
    });
}

fn bench_octree_query(c: &mut Criterion) {
    let objects = create_test_objects(1000);
    let bounds =
        BoundingBox::from_points([Point3::new(0.0, 0.0, 0.0), Point3::new(10.0, 10.0, 10.0)])
            .unwrap();

    let mut tree = OctTree::new(bounds, 1e-9);
    for obj in &objects {
        tree.add_object(obj.clone());
    }

    let query_box =
        BoundingBox::from_points([Point3::new(2.0, 2.0, 2.0), Point3::new(4.0, 4.0, 4.0)]).unwrap();

    c.bench_function("octree_query", |b| {
        b.iter(|| {
            let results = tree.query(black_box(&query_box));
            black_box(results)
        })
    });
}

fn bench_octree_insert_and_query(c: &mut Criterion) {
    let objects = create_test_objects(500);
    let bounds =
        BoundingBox::from_points([Point3::new(0.0, 0.0, 0.0), Point3::new(10.0, 10.0, 10.0)])
            .unwrap();

    let query_box =
        BoundingBox::from_points([Point3::new(2.0, 2.0, 2.0), Point3::new(4.0, 4.0, 4.0)]).unwrap();

    c.bench_function("octree_insert_and_query_500", |b| {
        b.iter(|| {
            let mut tree = OctTree::new(black_box(bounds), 1e-9);
            for obj in &objects {
                tree.add_object(black_box(obj.clone()));
            }
            let results = tree.query(black_box(&query_box));
            black_box(results)
        })
    });
}

criterion_group! {
    name = spatial_benches;
    config = Criterion::default()
        .sample_size(100)
        .warm_up_time(std::time::Duration::from_secs(1))
        .measurement_time(std::time::Duration::from_secs(3));
    targets = bench_octree_insert,
              bench_octree_query,
              bench_octree_insert_and_query
}

criterion_main!(spatial_benches);

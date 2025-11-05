//! 布尔运算性能基准测试。

use criterion::{black_box, criterion_group, criterion_main, Criterion};
use fastcad_core::{
    boolean::{boolean_difference, boolean_intersection, boolean_union, BooleanOperation},
    math::Point3,
    tolerance::Tolerance,
    Solid,
};

fn create_test_box(min: Point3, max: Point3) -> Solid {
    Solid::axis_aligned_box(min, max).expect("create box")
}

fn bench_boolean_union(c: &mut Criterion) {
    let tol = Tolerance::default();
    let box_a = create_test_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0));
    let box_b = create_test_box(Point3::new(0.5, 0.5, 0.5), Point3::new(1.5, 1.5, 1.5));

    c.bench_function("boolean_union", |b| {
        b.iter(|| boolean_union(black_box(&box_a), black_box(&box_b), black_box(tol)))
    });
}

fn bench_boolean_intersection(c: &mut Criterion) {
    let tol = Tolerance::default();
    let box_a = create_test_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0));
    let box_b = create_test_box(Point3::new(0.5, 0.5, 0.5), Point3::new(1.5, 1.5, 1.5));

    c.bench_function("boolean_intersection", |b| {
        b.iter(|| boolean_intersection(black_box(&box_a), black_box(&box_b), black_box(tol)))
    });
}

fn bench_boolean_difference(c: &mut Criterion) {
    let tol = Tolerance::default();
    let box_a = create_test_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0));
    let box_b = create_test_box(Point3::new(0.25, 0.25, 0.25), Point3::new(0.75, 0.75, 0.75));

    c.bench_function("boolean_difference", |b| {
        b.iter(|| boolean_difference(black_box(&box_a), black_box(&box_b), black_box(tol)))
    });
}

fn bench_boolean_operation_enum(c: &mut Criterion) {
    let tol = Tolerance::default();
    let box_a = create_test_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0));
    let box_b = create_test_box(Point3::new(0.5, 0.5, 0.5), Point3::new(1.5, 1.5, 1.5));

    c.bench_function("boolean_operation_union", |b| {
        b.iter(|| {
            fastcad_core::boolean::boolean_operation(
                black_box(&box_a),
                black_box(&box_b),
                black_box(BooleanOperation::Union),
                black_box(tol),
            )
        })
    });

    c.bench_function("boolean_operation_intersection", |b| {
        b.iter(|| {
            fastcad_core::boolean::boolean_operation(
                black_box(&box_a),
                black_box(&box_b),
                black_box(BooleanOperation::Intersection),
                black_box(tol),
            )
        })
    });

    c.bench_function("boolean_operation_difference", |b| {
        b.iter(|| {
            fastcad_core::boolean::boolean_operation(
                black_box(&box_a),
                black_box(&box_b),
                black_box(BooleanOperation::Difference),
                black_box(tol),
            )
        })
    });
}

fn bench_multiple_operations(c: &mut Criterion) {
    let tol = Tolerance::default();
    let boxes: Vec<Solid> = (0..10)
        .map(|i| {
            create_test_box(
                Point3::new(i as f64 * 0.5, 0.0, 0.0),
                Point3::new(i as f64 * 0.5 + 1.0, 1.0, 1.0),
            )
        })
        .collect();

    c.bench_function("multiple_union_chain", |b| {
        b.iter(|| {
            let mut result = boxes[0].clone();
            for box_ in boxes.iter().skip(1) {
                let union_result =
                    boolean_union(black_box(&result), black_box(box_), black_box(tol))
                        .expect("union");
                if !union_result.is_empty() {
                    result = union_result[0].clone();
                }
            }
            black_box(result)
        })
    });
}

criterion_group! {
    name = boolean_benches;
    config = Criterion::default()
        .sample_size(100)
        .warm_up_time(std::time::Duration::from_secs(1))
        .measurement_time(std::time::Duration::from_secs(3));
    targets = bench_boolean_union,
              bench_boolean_intersection,
              bench_boolean_difference,
              bench_boolean_operation_enum,
              bench_multiple_operations
}

criterion_main!(boolean_benches);


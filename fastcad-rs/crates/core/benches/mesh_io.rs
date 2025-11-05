use criterion::{black_box, criterion_group, criterion_main, Criterion};
use fastcad_core::{
    brep::Solid, math::Point3, solid_to_obj, solid_to_trimesh, tolerance::Tolerance,
};

fn bench_mesh_exports(c: &mut Criterion) {
    let tol = Tolerance::default();
    let solid = Solid::axis_aligned_box(Point3::ZERO, Point3::new(1.0, 1.0, 1.0)).unwrap();

    c.bench_function("solid_to_obj_box", |b| {
        b.iter(|| {
            let obj = solid_to_obj(black_box(&solid), tol);
            black_box(obj);
        });
    });

    c.bench_function("solid_to_trimesh_box", |b| {
        b.iter(|| {
            let mesh = solid_to_trimesh(black_box(&solid), tol);
            black_box(mesh);
        });
    });
}

criterion_group!(mesh_io, bench_mesh_exports);
criterion_main!(mesh_io);

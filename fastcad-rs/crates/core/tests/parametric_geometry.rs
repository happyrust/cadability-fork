use fastcad_core::brep::{Edge, HalfEdgeHandle};
use fastcad_core::{
    Arc, ConicalSurface, CylindricalSurface, Line, ParametricCurve3D, ParametricSurface,
    PlaneSurface, Point2, Point3, Vector3,
};

fn assert_point3_close(actual: Point3, expected: Point3, epsilon: f64) {
    let diff = (actual - expected).length();
    assert!(
        diff <= epsilon,
        "点偏差超出容差: {:?} vs {:?}, diff={}",
        actual,
        expected,
        diff
    );
}

fn assert_vec3_close(actual: Vector3, expected: Vector3, epsilon: f64) {
    let diff = (actual - expected).length();
    assert!(
        diff <= epsilon,
        "向量偏差超出容差: {:?} vs {:?}, diff={}",
        actual,
        expected,
        diff
    );
}

#[test]
fn test_line_basic_evaluation() {
    let start = Point3::new(0.0, 0.0, 0.0);
    let end = Point3::new(2.0, 0.0, 0.0);
    let line = Line::new(start, end);

    // 测试起点
    let p0 = line.evaluate(0.0);
    assert_point3_close(p0, start, 1e-10);

    // 测试中点
    let p05 = line.evaluate(0.5);
    let expected_mid = Point3::new(1.0, 0.0, 0.0);
    assert_point3_close(p05, expected_mid, 1e-10);

    // 测试终点
    let p1 = line.evaluate(1.0);
    assert_point3_close(p1, end, 1e-10);

    // 测试导数
    let deriv = line.derivative(0.5, 1);
    let expected_dir = end - start;
    assert_vec3_close(deriv, expected_dir, 1e-10);
}

#[test]
fn test_line_3d() {
    let start = Point3::new(0.0, 0.0, 0.0);
    let end = Point3::new(1.0, 2.0, 3.0);
    let line = Line::new(start, end);

    let p05 = line.evaluate(0.5);
    let expected = Point3::new(0.5, 1.0, 1.5);
    assert_point3_close(p05, expected, 1e-10);
}

#[test]
fn test_arc_basic_evaluation() {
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
    assert_point3_close(p0, expected_start, 1e-10);

    // 参数 0.5 应位于四分之一圆的中点（45°）
    let p05 = arc.evaluate(0.5);
    let expected_mid = Point3::new(
        std::f64::consts::FRAC_1_SQRT_2,
        std::f64::consts::FRAC_1_SQRT_2,
        0.0,
    );
    assert_point3_close(p05, expected_mid, 1e-10);

    // 测试导数
    let deriv = arc.derivative(0.0, 1);
    // 在起始点，切线方向应为 (0, π/2, 0)
    assert!(deriv.y > 0.0, "切线应指向 y 正方向");
}

#[test]
fn test_arc_full_circle() {
    let origin = Point3::ZERO;
    let u_axis = Vector3::X;
    let v_axis = Vector3::Y;
    let plane = PlaneSurface::new(origin, u_axis, v_axis).unwrap();
    let center = Point3::ZERO;
    let radius = 1.0;
    let arc = Arc::new(plane, center, radius, 0.0, 2.0 * std::f64::consts::PI).unwrap();

    // 起始点和终点应该相同（完整圆）
    let p0 = arc.evaluate(0.0);
    let p1 = arc.evaluate(1.0);
    assert_point3_close(p0, p1, 1e-10);
}

#[test]
fn test_cylindrical_surface_basic() {
    let origin = Point3::ZERO;
    let u_axis = Vector3::X;
    let v_axis = Vector3::Y;
    let base_plane = PlaneSurface::new(origin, u_axis, v_axis).unwrap();
    let axis = Vector3::Z;
    let radius = 1.0;
    let surface = CylindricalSurface::new(base_plane, radius, axis).unwrap();

    // u=0, v=0 应在 (1, 0, 0)
    let p00 = surface.evaluate(Point2::new(0.0, 0.0));
    let expected = Point3::new(1.0, 0.0, 0.0);
    assert_point3_close(p00, expected, 1e-10);

    // u=π/2, v=0 应在 (0, 1, 0)
    let p90 = surface.evaluate(Point2::new(std::f64::consts::PI / 2.0, 0.0));
    let expected90 = Point3::new(0.0, 1.0, 0.0);
    assert_point3_close(p90, expected90, 1e-10);

    // u=0, v=2 应在 (1, 0, 2)
    let p02 = surface.evaluate(Point2::new(0.0, 2.0));
    let expected02 = Point3::new(1.0, 0.0, 2.0);
    assert_point3_close(p02, expected02, 1e-10);

    // 测试法向量
    let n00 = surface.normal(Point2::new(0.0, 0.0));
    let expected_normal = Vector3::X;
    assert_vec3_close(n00, expected_normal, 1e-10);

    // 测试导数
    let derivs = surface.derivatives(Point2::new(0.0, 0.0));
    assert_vec3_close(derivs.dv, axis, 1e-10); // V 方向导数应为轴线方向
}

#[test]
fn test_conical_surface_basic() {
    let apex = Point3::ZERO;
    let axis = Vector3::Z;
    let origin = Point3::ZERO;
    let u_axis = Vector3::X;
    let v_axis = Vector3::Y;
    let base_plane = PlaneSurface::new(origin, u_axis, v_axis).unwrap();
    let semi_angle = std::f64::consts::PI / 4.0; // 45度
    let surface = ConicalSurface::new(apex, axis, base_plane, semi_angle).unwrap();

    // u=0, v=√2 应在 (1, 0, 1)
    let p00 = surface.evaluate(Point2::new(0.0, 2.0_f64.sqrt()));
    let expected = Point3::new(1.0, 0.0, 1.0);
    assert_point3_close(p00, expected, 1e-10);

    // u=π/2, v=√2 应在 (0, 1, 1)
    let p90 = surface.evaluate(Point2::new(std::f64::consts::PI / 2.0, 2.0_f64.sqrt()));
    let expected90 = Point3::new(0.0, 1.0, 1.0);
    assert_point3_close(p90, expected90, 1e-10);

    // 测试导数
    let derivs = surface.derivatives(Point2::new(0.0, 1.0));
    assert!(derivs.dv.length() > 0.0, "V 方向导数不应为零");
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
fn test_edge_with_curve() {
    let start = Point3::new(0.0, 0.0, 0.0);
    let end = Point3::new(1.0, 0.0, 0.0);
    let line = Line::new(start, end);
    let curve: Box<dyn ParametricCurve3D> = Box::new(line);

    let half_edge = HalfEdgeHandle(0);
    let edge = Edge::with_curve(half_edge, curve);

    assert!(edge.curve().is_some());
    let curve_ref = edge.curve().unwrap();
    let p05 = curve_ref.evaluate(0.5);
    let expected = Point3::new(0.5, 0.0, 0.0);
    assert_point3_close(p05, expected, 1e-10);
}

#[test]
fn test_edge_without_curve() {
    let half_edge = HalfEdgeHandle(0);
    let edge = Edge::new(half_edge);

    assert!(edge.curve().is_none());
    assert_eq!(edge.half_edge(), half_edge);
}

#[test]
fn test_edge_set_curve() {
    let half_edge = HalfEdgeHandle(0);
    let mut edge = Edge::new(half_edge);

    assert!(edge.curve().is_none());

    let start = Point3::new(0.0, 0.0, 0.0);
    let end = Point3::new(1.0, 0.0, 0.0);
    let line = Line::new(start, end);
    let curve: Box<dyn ParametricCurve3D> = Box::new(line);
    edge.set_curve(Some(curve));

    assert!(edge.curve().is_some());
}

#[test]
fn test_cylindrical_surface_periodicity() {
    let origin = Point3::ZERO;
    let u_axis = Vector3::X;
    let v_axis = Vector3::Y;
    let base_plane = PlaneSurface::new(origin, u_axis, v_axis).unwrap();
    let axis = Vector3::Z;
    let radius = 1.0;
    let surface = CylindricalSurface::new(base_plane, radius, axis).unwrap();

    // u 方向应该是周期的
    assert!(surface.is_periodic_u());
    assert!(!surface.is_periodic_v());

    // u=0 和 u=2π 应该得到相同的点
    let p0 = surface.evaluate(Point2::new(0.0, 0.0));
    let p2pi = surface.evaluate(Point2::new(2.0 * std::f64::consts::PI, 0.0));
    assert_point3_close(p0, p2pi, 1e-10);
}

#[test]
fn test_conical_surface_periodicity() {
    let apex = Point3::ZERO;
    let axis = Vector3::Z;
    let origin = Point3::ZERO;
    let u_axis = Vector3::X;
    let v_axis = Vector3::Y;
    let base_plane = PlaneSurface::new(origin, u_axis, v_axis).unwrap();
    let semi_angle = std::f64::consts::PI / 6.0; // 30度
    let surface = ConicalSurface::new(apex, axis, base_plane, semi_angle).unwrap();

    // u 方向应该是周期的
    assert!(surface.is_periodic_u());
    assert!(!surface.is_periodic_v());

    // u=0 和 u=2π 应该得到相同的点（v 相同）
    let v = 1.0;
    let p0 = surface.evaluate(Point2::new(0.0, v));
    let p2pi = surface.evaluate(Point2::new(2.0 * std::f64::consts::PI, v));
    assert_point3_close(p0, p2pi, 1e-10);
}

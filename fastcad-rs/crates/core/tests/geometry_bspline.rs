use approx::assert_abs_diff_eq;
use fastcad_core::geometry::bspline::{BsplineCurve, BsplineSurface, KnotVector};
use fastcad_core::{ParametricCurve3D, ParametricSurface, Point2, Point3, Vector3};

fn knot_vec(values: &[f64], mults: &[usize]) -> KnotVector {
    KnotVector::new(values.to_vec(), mults.to_vec()).expect("有效的节点向量")
}

fn assert_vec3_close(actual: Vector3, expected: Vector3) {
    assert!(
        (actual - expected).length() <= 1e-9,
        "向量偏差超出容差: {:?} vs {:?}",
        actual,
        expected
    );
}

#[test]
fn quadratic_bspline_basic_evaluation() {
    let knots = knot_vec(&[0.0, 1.0], &[3, 3]);
    let curve = BsplineCurve::new(
        vec![
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
        ],
        None,
        knots,
        2,
        false,
    )
    .expect("构造曲线");

    assert_abs_diff_eq!(curve.evaluate(0.0).x, 0.0, epsilon = 1e-9);
    assert_abs_diff_eq!(curve.evaluate(0.0).y, 0.0, epsilon = 1e-9);

    let mid = curve.evaluate(0.5);
    assert_abs_diff_eq!(mid.x, 1.0, epsilon = 1e-9);
    assert_abs_diff_eq!(mid.y, 0.5, epsilon = 1e-9);

    assert_abs_diff_eq!(curve.evaluate(1.0).x, 2.0, epsilon = 1e-9);
    assert_abs_diff_eq!(curve.evaluate(1.0).y, 0.0, epsilon = 1e-9);

    let tangent = curve.derivative(0.5, 1);
    assert_abs_diff_eq!(tangent.x, 2.0, epsilon = 1e-9);
    assert_abs_diff_eq!(tangent.y, 0.0, epsilon = 1e-9);
}

#[test]
fn rational_quarter_circle_curve() {
    let knots = knot_vec(&[0.0, 1.0], &[3, 3]);
    let w = std::f64::consts::SQRT_2 / 2.0;
    let curve = BsplineCurve::new(
        vec![
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
        ],
        Some(vec![1.0, w, 1.0]),
        knots,
        2,
        false,
    )
    .expect("构造有理曲线");

    let sqrt2_over_2 = std::f64::consts::SQRT_2 / 2.0;
    let mid = curve.evaluate(0.5);
    assert_abs_diff_eq!(mid.x, sqrt2_over_2, epsilon = 1e-9);
    assert_abs_diff_eq!(mid.y, sqrt2_over_2, epsilon = 1e-9);

    let tangent = curve.derivative(0.5, 1).normalize();
    assert_abs_diff_eq!(tangent.x, -sqrt2_over_2, epsilon = 1e-9);
    assert_abs_diff_eq!(tangent.y, sqrt2_over_2, epsilon = 1e-9);
}

#[test]
fn periodic_bspline_curve_wraps_parameter() {
    let knots = knot_vec(&[0.0, 1.0], &[3, 3]);
    let curve = BsplineCurve::new(
        vec![
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
        ],
        None,
        knots,
        2,
        true,
    )
    .expect("构造周期曲线");

    let reference = curve.evaluate(0.25);
    let wrapped_positive = curve.evaluate(1.25);
    assert_abs_diff_eq!(wrapped_positive.x, reference.x, epsilon = 1e-9);
    assert_abs_diff_eq!(wrapped_positive.y, reference.y, epsilon = 1e-9);

    let reference_neg = curve.evaluate(0.75);
    let wrapped_negative = curve.evaluate(-0.25);
    assert_abs_diff_eq!(wrapped_negative.x, reference_neg.x, epsilon = 1e-9);
    assert_abs_diff_eq!(wrapped_negative.y, reference_neg.y, epsilon = 1e-9);

    let deriv_ref = curve.derivative(0.25, 1);
    let deriv_wrapped = curve.derivative(1.25, 1);
    assert_vec3_close(deriv_ref, deriv_wrapped);
}

#[test]
fn periodic_bspline_surface_wraps_parameter() {
    let knots = knot_vec(&[0.0, 1.0], &[2, 2]);
    let surface = BsplineSurface::new(
        vec![
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(1.0, 0.0, 1.0),
            Point3::new(1.0, 1.0, 1.0),
        ],
        2,
        2,
        None,
        knots.clone(),
        knots,
        1,
        1,
        true,
        false,
    )
    .expect("构造周期曲面");

    let reference = surface.evaluate(Point2::new(0.25, 0.5));
    let wrapped = surface.evaluate(Point2::new(1.25, 0.5));
    assert_abs_diff_eq!(wrapped.x, reference.x, epsilon = 1e-9);
    assert_abs_diff_eq!(wrapped.y, reference.y, epsilon = 1e-9);
    assert_abs_diff_eq!(wrapped.z, reference.z, epsilon = 1e-9);

    let deriv_ref = surface.derivatives(Point2::new(0.25, 0.5));
    let deriv_wrapped = surface.derivatives(Point2::new(1.25, 0.5));
    assert_vec3_close(deriv_ref.du, deriv_wrapped.du);
    assert_vec3_close(deriv_ref.dv, deriv_wrapped.dv);
}

#[test]
fn periodic_bspline_surface_periodic_v_derivatives() {
    let knots_u = knot_vec(&[0.0, 1.0], &[2, 2]);
    let knots_v = knot_vec(&[0.0, 1.0], &[2, 3]);
    let surface = BsplineSurface::new(
        vec![
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(0.0, 1.0, 0.1),
            Point3::new(0.0, 2.0, 0.2),
            Point3::new(1.0, 0.0, 0.3),
            Point3::new(1.0, 1.0, 0.4),
            Point3::new(1.0, 2.0, 0.5),
        ],
        2,
        3,
        None,
        knots_u,
        knots_v,
        1,
        1,
        false,
        true,
    )
    .expect("构造 periodic v 曲面");

    let base_uv = Point2::new(0.25, 0.25);
    let wrapped_uv = Point2::new(0.25, 1.25);
    let eval_base = surface.evaluate(base_uv);
    let eval_wrapped = surface.evaluate(wrapped_uv);
    assert_abs_diff_eq!(eval_base.x, eval_wrapped.x, epsilon = 1e-9);
    assert_abs_diff_eq!(eval_base.y, eval_wrapped.y, epsilon = 1e-9);
    assert_abs_diff_eq!(eval_base.z, eval_wrapped.z, epsilon = 1e-9);

    let deriv_base = surface.derivatives(base_uv);
    let deriv_wrapped = surface.derivatives(wrapped_uv);
    assert_vec3_close(deriv_base.du, deriv_wrapped.du);
    assert_vec3_close(deriv_base.dv, deriv_wrapped.dv);
}

#[test]
fn periodic_bspline_surface_dual_direction_derivatives() {
    let knots = knot_vec(&[0.0, 1.0], &[3, 3]);
    let control = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(0.0, 1.0, 0.3),
        Point3::new(0.0, 2.0, 0.1),
        Point3::new(1.0, 0.0, 0.5),
        Point3::new(1.0, 1.0, 0.6),
        Point3::new(1.0, 2.0, 0.2),
        Point3::new(2.0, 0.0, 0.3),
        Point3::new(2.0, 1.0, 0.1),
        Point3::new(2.0, 2.0, 0.0),
    ];
    let surface = BsplineSurface::new(control, 3, 3, None, knots.clone(), knots, 2, 2, true, true)
        .expect("构造双周期曲面");

    let uv = Point2::new(0.3, 0.4);
    let wrapped = Point2::new(1.3, 1.4);
    let base_point = surface.evaluate(uv);
    let wrapped_point = surface.evaluate(wrapped);
    assert_abs_diff_eq!(base_point.x, wrapped_point.x, epsilon = 1e-9);
    assert_abs_diff_eq!(base_point.y, wrapped_point.y, epsilon = 1e-9);
    assert_abs_diff_eq!(base_point.z, wrapped_point.z, epsilon = 1e-9);

    let base_deriv = surface.derivatives(uv);
    let wrapped_deriv = surface.derivatives(wrapped);
    assert_vec3_close(base_deriv.du, wrapped_deriv.du);
    assert_vec3_close(base_deriv.dv, wrapped_deriv.dv);
}

#[test]
fn bspline_clip_by_polygon_full_domain() {
    let knots = knot_vec(&[0.0, 1.0], &[2, 2]);
    let surface = BsplineSurface::new(
        vec![
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(1.0, 0.0, 1.0),
            Point3::new(1.0, 1.0, 1.0),
        ],
        2,
        2,
        None,
        knots.clone(),
        knots,
        1,
        1,
        false,
        false,
    )
    .expect("construct surface");

    let polygon = [
        Point2::new(0.0, 0.0),
        Point2::new(1.0, 0.0),
        Point2::new(1.0, 1.0),
        Point2::new(0.0, 1.0),
    ];
    let clipped = surface
        .clip_by_polygon(&polygon)
        .expect("full-domain polygon should be accepted");
    assert!(clipped.is_some(), "full domain should return a surface");
}

#[test]
fn bspline_clip_by_polygon_baseline_none() {
    let knots = knot_vec(&[0.0, 1.0], &[2, 2]);
    let surface = BsplineSurface::new(
        vec![
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(1.0, 0.0, 1.0),
            Point3::new(1.0, 1.0, 1.0),
        ],
        2,
        2,
        None,
        knots.clone(),
        knots,
        1,
        1,
        false,
        false,
    )
    .expect("construct surface");

    let polygon = [
        Point2::new(0.2, 0.2),
        Point2::new(0.8, 0.2),
        Point2::new(0.8, 0.8),
        Point2::new(0.2, 0.8),
    ];
    let clipped = surface
        .clip_by_polygon(&polygon)
        .expect("partial polygon should not panic");
    assert!(
        clipped.is_none(),
        "partial polygon currently rounds to None"
    );
}

#[test]
fn periodic_bspline_interpolation_closes_loop() {
    let points = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(2.0, 0.0, 0.0),
    ];
    let curve = BsplineCurve::interpolate_points(&points, 2, true, true).expect("周期插值应成功");

    let start = curve.evaluate(curve.domain().min);
    let end = curve.evaluate(curve.domain().max);
    assert_abs_diff_eq!(start.x, end.x, epsilon = 1e-9);
    assert_abs_diff_eq!(start.y, end.y, epsilon = 1e-9);
    assert_abs_diff_eq!(start.z, end.z, epsilon = 1e-9);

    let deriv_start = curve.derivative(curve.domain().min, 1);
    let deriv_end = curve.derivative(curve.domain().max, 1);
    assert_vec3_close(deriv_start, deriv_end);
}

#[test]
fn bspline_third_derivative_matches_difference() {
    let points = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 2.0, 0.0),
        Point3::new(2.0, 0.0, 0.0),
        Point3::new(3.0, -1.0, 0.0),
    ];
    let curve = BsplineCurve::interpolate_points(&points, 3, false, true).expect("三次插值应成功");

    let u = 0.5;
    let eps = 1e-4;
    let second_plus = curve.derivative(u + eps, 2);
    let second_minus = curve.derivative(u - eps, 2);
    let approx_third = (second_plus - second_minus) / (2.0 * eps);

    let actual_third = curve.derivative(u, 3);
    assert_vec3_close(actual_third, approx_third);
}

#[test]
fn bilinear_surface_evaluation() {
    let knots = knot_vec(&[0.0, 1.0], &[2, 2]);
    let surface = BsplineSurface::new(
        vec![
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(1.0, 0.0, 1.0),
            Point3::new(1.0, 1.0, 1.0),
        ],
        2,
        2,
        None,
        knots.clone(),
        knots,
        1,
        1,
        false,
        false,
    )
    .expect("构造双线性曲面");

    let uv = Point2::new(0.5, 0.5);
    let p = surface.evaluate(uv);
    assert_abs_diff_eq!(p.x, 0.5, epsilon = 1e-9);
    assert_abs_diff_eq!(p.y, 0.5, epsilon = 1e-9);
    assert_abs_diff_eq!(p.z, 0.5, epsilon = 1e-9);

    let derivs = surface.derivatives(uv);
    assert_vec3_close(derivs.du, Vector3::new(1.0, 0.0, 1.0));
    assert_vec3_close(derivs.dv, Vector3::new(0.0, 1.0, 0.0));

    let normal = surface.normal(uv);
    let expected = Vector3::new(-1.0, 0.0, 1.0).normalize();
    assert_vec3_close(normal, expected);
}

#[test]
fn rational_cylinder_patch() {
    let knots_u = knot_vec(&[0.0, 1.0], &[3, 3]);
    let knots_v = knot_vec(&[0.0, 1.0], &[2, 2]);
    let w = std::f64::consts::SQRT_2 / 2.0;
    let control = vec![
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(1.0, 0.0, 1.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(1.0, 1.0, 1.0),
        Point3::new(0.0, 1.0, 0.0),
        Point3::new(0.0, 1.0, 1.0),
    ];
    let weights = vec![1.0, 1.0, w, w, 1.0, 1.0];
    let surface = BsplineSurface::new(
        control,
        3,
        2,
        Some(weights),
        knots_u,
        knots_v,
        2,
        1,
        false,
        false,
    )
    .expect("构造圆柱曲面片");

    let uv = Point2::new(0.5, 0.5);
    let p = surface.evaluate(uv);
    let sqrt2_over_2 = std::f64::consts::SQRT_2 / 2.0;
    assert_abs_diff_eq!(p.x, sqrt2_over_2, epsilon = 1e-9);
    assert_abs_diff_eq!(p.y, sqrt2_over_2, epsilon = 1e-9);
    assert_abs_diff_eq!(p.z, 0.5, epsilon = 1e-9);

    let derivs = surface.derivatives(uv);
    let tangent_u = derivs.du.normalize();
    assert_abs_diff_eq!(tangent_u.x, -sqrt2_over_2, epsilon = 1e-9);
    assert_abs_diff_eq!(tangent_u.y, sqrt2_over_2, epsilon = 1e-9);
    assert_abs_diff_eq!(tangent_u.z, 0.0, epsilon = 1e-9);

    let tangent_v = derivs.dv.normalize();
    assert_abs_diff_eq!(tangent_v.x, 0.0, epsilon = 1e-9);
    assert_abs_diff_eq!(tangent_v.y, 0.0, epsilon = 1e-9);
    assert_abs_diff_eq!(tangent_v.z, 1.0, epsilon = 1e-9);

    let normal = surface.normal(uv);
    assert_abs_diff_eq!(normal.x, sqrt2_over_2, epsilon = 1e-9);
    assert_abs_diff_eq!(normal.y, sqrt2_over_2, epsilon = 1e-9);
    assert_abs_diff_eq!(normal.z, 0.0, epsilon = 1e-9);
}

#[test]
fn bspline_surface_offset_translates_plane() {
    let knots = knot_vec(&[0.0, 1.0], &[2, 2]);
    let surface = BsplineSurface::new(
        vec![
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
        ],
        2,
        2,
        None,
        knots.clone(),
        knots,
        1,
        1,
        false,
        false,
    )
    .expect("构造平面曲面");

    let offset = surface.offset(0.5).expect("平移应成功");
    let uv = Point2::new(0.3, 0.7);
    let p_original = surface.evaluate(uv);
    let p_offset = offset.evaluate(uv);
    let diff = p_offset - p_original;
    assert_abs_diff_eq!(diff.x, 0.0, epsilon = 1e-9);
    assert_abs_diff_eq!(diff.y, 0.0, epsilon = 1e-9);
    assert_abs_diff_eq!(diff.z, 0.5, epsilon = 1e-9);
    assert_abs_diff_eq!(offset.control_net()[0].z, 0.5, epsilon = 1e-9);
}

#[test]
fn bspline_surface_offset_preserves_weights() {
    let knots = knot_vec(&[0.0, 1.0], &[2, 2]);
    let weights = vec![1.0, 2.0, 3.0, 4.0];
    let surface = BsplineSurface::new(
        vec![
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(1.0, 0.0, 1.0),
            Point3::new(1.0, 1.0, 1.0),
        ],
        2,
        2,
        Some(weights.clone()),
        knots.clone(),
        knots,
        1,
        1,
        false,
        false,
    )
    .expect("构造有理曲面");

    let offset = surface.offset(0.25).expect("偏移应成功");
    assert_eq!(
        offset.weights().expect("偏移后应保留权重"),
        surface.weights().expect("原始权重存在")
    );
}

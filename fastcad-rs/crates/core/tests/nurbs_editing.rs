//! NURBS 编辑操作测试。

use fastcad_core::geometry::bspline::{BsplineCurve, BsplineError, KnotVector};
use fastcad_core::geometry::plane::PlaneSurface;
use fastcad_core::math::{Matrix3, Point3, Vector3};
use fastcad_core::ParametricCurve3D;

#[test]
fn test_knot_insertion_basic() {
    // 创建一个简单的三次B样条曲线
    let control_points = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(2.0, 1.0, 0.0),
        Point3::new(3.0, 0.0, 0.0),
    ];

    let knot_vector = KnotVector::new(vec![0.0, 1.0], vec![4, 4]).expect("knot vector");

    let curve =
        BsplineCurve::new(control_points, None, knot_vector, 3, false).expect("create curve");

    // 在参数0.5处插入一个结
    let (new_curve, _insert_index) = curve.insert_knot(0.5, 1).expect("insert knot");

    // 验证控制点数量增加
    assert_eq!(
        new_curve.control_points().len(),
        curve.control_points().len() + 1
    );

    // 验证曲线形状不变（在插入点处求值应该相同）
    let original_point = curve.evaluate(0.5);
    let new_point = new_curve.evaluate(0.5);
    let diff = (original_point - new_point).length();
    assert!(
        diff < 1e-9,
        "curve shape should not change after knot insertion"
    );
}

#[test]
fn test_knot_insertion_multiple() {
    // 测试多次插入结
    let control_points = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(2.0, 1.0, 0.0),
        Point3::new(3.0, 0.0, 0.0),
    ];

    let knot_vector = KnotVector::new(vec![0.0, 1.0], vec![4, 4]).expect("knot vector");

    let curve =
        BsplineCurve::new(control_points, None, knot_vector, 3, false).expect("create curve");

    // 插入3次结（对于degree=3，最多可以插入3次）
    let (new_curve, _) = curve
        .insert_knot(0.5, 3)
        .expect("insert knot multiple times");

    // 控制点应该增加3个
    assert_eq!(
        new_curve.control_points().len(),
        curve.control_points().len() + 3
    );
}

#[test]
fn test_interpolation_basic() {
    // 测试基本插值功能
    let points = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(2.0, 1.0, 0.0),
        Point3::new(3.0, 0.0, 0.0),
    ];

    // 使用均匀参数化和3次曲线
    let curve = BsplineCurve::interpolate_points(&points, 3, false, false)
        .expect("interpolation should succeed");

    // 验证曲线经过所有点（使用均匀参数化的参数值：0.0, 1/3, 2/3, 1.0）
    let params = vec![0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0];
    for (i, &param) in params.iter().enumerate() {
        let eval_point = curve.evaluate(param);
        let diff = (eval_point - points[i]).length();
        assert!(
            diff < 1e-5,
            "curve should pass through point {} at param {}: expected {:?}, got {:?}, diff={}",
            i,
            param,
            points[i],
            eval_point,
            diff
        );
    }
}

#[test]
fn test_interpolation_chord_length() {
    // 测试弦长参数化插值
    let points = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(3.0, 0.0, 0.0), // 更长的间距
        Point3::new(4.0, 1.0, 0.0),
    ];

    let curve = BsplineCurve::interpolate_points(&points, 3, false, true)
        .expect("interpolation should succeed");

    // 验证曲线经过首尾点
    let start_point = curve.evaluate(curve.domain().min);
    let end_point = curve.evaluate(curve.domain().max);
    let diff_start = (start_point - points[0]).length();
    let diff_end = (end_point - points[points.len() - 1]).length();
    assert!(diff_start < 1e-6, "curve should pass through first point");
    assert!(diff_end < 1e-6, "curve should pass through last point");
}

#[test]
fn test_interpolation_linear() {
    // 测试线性插值（degree=1）
    let points = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(2.0, 0.0, 0.0),
    ];

    let curve = BsplineCurve::interpolate_points(&points, 1, false, false)
        .expect("interpolation should succeed");

    // 线性插值应该是分段线性的
    let mid_point = curve.evaluate(0.5);
    let expected_mid = (points[0] + points[2]) * 0.5;
    let diff = (mid_point - expected_mid).length();
    assert!(diff < 1e-6, "linear interpolation should be correct");
}

#[test]
fn test_interpolation_insufficient_points() {
    // 测试点数不足的情况
    let points = vec![Point3::new(0.0, 0.0, 0.0)];

    let result = BsplineCurve::interpolate_points(&points, 1, false, false);
    assert!(result.is_err(), "should fail with insufficient points");
}

#[test]
fn test_interpolation_degree_too_high() {
    // 测试次数过高的情况（应该自动调整）
    let points = vec![Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 0.0)];

    // 请求degree=5，但只有2个点，最大degree应该是1
    let curve = BsplineCurve::interpolate_points(&points, 5, false, false)
        .expect("should auto-adjust degree");

    assert_eq!(curve.degree(), 1, "degree should be adjusted to 1");
}

#[test]
fn test_interpolation_closed_curve() {
    let points = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(0.0, 1.0, 0.0),
    ];

    let curve =
        BsplineCurve::interpolate_points(&points, 3, true, true).expect("closed interpolation");

    let domain = curve.domain();
    let start_point = curve.evaluate(domain.min);
    let end_point = curve.evaluate(domain.max - 1e-9);
    assert!(
        (start_point - end_point).length() < 1e-5,
        "closed interpolation should join start and end"
    );

    // 采样多个位置，验证曲线穿过原始点。
    let mut cumulative = vec![0.0];
    let mut total_length = 0.0;
    for i in 0..points.len() {
        let next = if i + 1 == points.len() {
            points[0]
        } else {
            points[i + 1]
        };
        let dist = (next - points[i]).length();
        total_length += dist;
        cumulative.push(total_length);
    }
    for (i, cum) in cumulative.iter().enumerate().take(points.len()) {
        let param = if total_length > 1e-12 {
            cum / total_length
        } else {
            0.0
        };
        let eval_point = curve.evaluate(param * (domain.max - domain.min) + domain.min);
        let expected = points[i % points.len()];
        assert!(
            (eval_point - expected).length() < 1e-5,
            "closed curve should pass through control point {}",
            i
        );
    }
}

#[test]
fn test_split_basic() {
    let control_points = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(2.0, 1.0, 0.0),
        Point3::new(3.0, 0.0, 0.0),
    ];
    let knot_vector = KnotVector::new(vec![0.0, 1.0], vec![4, 4]).expect("knot vector");

    let curve =
        BsplineCurve::new(control_points, None, knot_vector, 3, false).expect("create curve");

    let (left, right) = curve.split(0.5).expect("split curve");

    assert!(
        (left.domain().min - 0.0).abs() < 1e-9,
        "left domain min should match start"
    );
    assert!(
        (left.domain().max - 0.5).abs() < 1e-9,
        "left domain max should be split value"
    );
    assert!(
        (right.domain().min - 0.5).abs() < 1e-9,
        "right domain min should be split value"
    );
    assert!(
        (right.domain().max - 1.0).abs() < 1e-9,
        "right domain max should match end"
    );

    let sample_left = 0.25;
    let sample_right = 0.75;
    let original_left = curve.evaluate(sample_left);
    let original_right = curve.evaluate(sample_right);
    let left_eval = left.evaluate(sample_left);
    let right_eval = right.evaluate(sample_right);
    assert!(
        (left_eval - original_left).length() < 1e-9,
        "left segment should match original at {}",
        sample_left
    );
    assert!(
        (right_eval - original_right).length() < 1e-9,
        "right segment should match original at {}",
        sample_right
    );

    let join_eval_original = curve.evaluate(0.5);
    let join_eval_left = left.evaluate(left.domain().max - 1e-9);
    let join_eval_right = right.evaluate(right.domain().min + 1e-9);
    assert!(
        (join_eval_left - join_eval_original).length() < 1e-6,
        "left end should match split point"
    );
    assert!(
        (join_eval_right - join_eval_original).length() < 1e-6,
        "right start should match split point"
    );

    assert!(
        left.control_points().len() >= curve.degree() + 1,
        "left segment should keep enough control points"
    );
    assert!(
        right.control_points().len() >= curve.degree() + 1,
        "right segment should keep enough control points"
    );
}

#[test]
fn test_split_with_weights() {
    let control_points = vec![
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(0.0, 1.0, 0.0),
        Point3::new(-1.0, 1.0, 0.0),
    ];
    let weights = vec![1.0, 0.70710678118, 0.70710678118, 1.0];
    let knot_vector = KnotVector::new(vec![0.0, 1.0], vec![4, 4]).expect("knot vector");
    let curve = BsplineCurve::new(control_points, Some(weights), knot_vector, 3, false)
        .expect("create rational curve");

    let (left, right) = curve.split(0.5).expect("split rational curve");

    assert!(
        left.weights().is_some() && right.weights().is_some(),
        "weights should be preserved"
    );
    assert_eq!(
        left.weights().unwrap().len(),
        left.control_points().len(),
        "left weights count should match control points"
    );
    assert_eq!(
        right.weights().unwrap().len(),
        right.control_points().len(),
        "right weights count should match control points"
    );

    let sample_points = [0.25, 0.5, 0.75];
    for &t in &sample_points {
        let original = curve.evaluate(t);
        let segment = if t <= 0.5 {
            left.evaluate(t)
        } else {
            right.evaluate(t)
        };
        assert!(
            (segment - original).length() < 1e-6,
            "rational split should reproduce original at {}",
            t
        );
    }
}

#[test]
fn test_trim_basic() {
    let control_points = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(2.0, 1.0, 0.0),
        Point3::new(3.0, 0.0, 0.0),
    ];
    let knot_vector = KnotVector::new(vec![0.0, 1.0], vec![4, 4]).expect("knot vector");
    let curve =
        BsplineCurve::new(control_points, None, knot_vector, 3, false).expect("create curve");

    let trimmed = curve.trim(0.25, 0.75).expect("trim curve");

    assert!(
        (trimmed.domain().min - 0.25).abs() < 1e-9,
        "trimmed domain min should match start"
    );
    assert!(
        (trimmed.domain().max - 0.75).abs() < 1e-9,
        "trimmed domain max should match end"
    );

    let samples = [0.25, 0.5, 0.75];
    for &t in &samples {
        let original = curve.evaluate(t);
        let trimmed_eval = trimmed.evaluate(t);
        assert!(
            (trimmed_eval - original).length() < 1e-9,
            "trimmed curve should match original at {}",
            t
        );
    }
}

#[test]
fn test_trim_touching_bounds() {
    let control_points = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(2.0, 1.0, 0.0),
        Point3::new(3.0, 0.0, 0.0),
    ];
    let knot_vector = KnotVector::new(vec![0.0, 1.0], vec![4, 4]).expect("knot vector");
    let curve =
        BsplineCurve::new(control_points, None, knot_vector, 3, false).expect("create curve");

    let trimmed = curve.trim(0.0, 0.5).expect("trim from start");
    assert!((trimmed.domain().min - 0.0).abs() < 1e-9);
    assert!((trimmed.domain().max - 0.5).abs() < 1e-9);
    let original = curve.evaluate(0.4);
    let trimmed_eval = trimmed.evaluate(0.4);
    assert!(
        (trimmed_eval - original).length() < 1e-9,
        "trim touching start should match original"
    );

    let trimmed_end = curve.trim(0.5, 1.0).expect("trim to end");
    assert!((trimmed_end.domain().min - 0.5).abs() < 1e-9);
    assert!((trimmed_end.domain().max - 1.0).abs() < 1e-9);
    let original_end = curve.evaluate(0.9);
    let trimmed_eval_end = trimmed_end.evaluate(0.9);
    assert!(
        (trimmed_eval_end - original_end).length() < 1e-9,
        "trim touching end should match original"
    );
}

#[test]
fn test_trim_reverse_range() {
    let control_points = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(2.0, 1.0, 0.0),
        Point3::new(3.0, 0.0, 0.0),
    ];
    let knot_vector = KnotVector::new(vec![0.0, 1.0], vec![4, 4]).expect("knot vector");
    let curve =
        BsplineCurve::new(control_points, None, knot_vector, 3, false).expect("create curve");

    let trimmed = curve
        .trim(0.8, 0.3)
        .expect("trim should reverse orientation");
    assert!(
        (trimmed.domain().min - 0.3).abs() < 1e-9,
        "trimmed domain should clamp to smaller value"
    );
    assert!(
        (trimmed.domain().max - 0.8).abs() < 1e-9,
        "trimmed domain should clamp to larger value"
    );
    let start_eval = trimmed.evaluate(trimmed.domain().min);
    let end_eval = trimmed.evaluate(trimmed.domain().max);
    let original_end = curve.evaluate(0.8);
    let original_start = curve.evaluate(0.3);
    assert!(
        (start_eval - original_end).length() < 1e-9,
        "reversed trim start should match original end"
    );
    assert!(
        (end_eval - original_start).length() < 1e-9,
        "reversed trim end should match original start"
    );
}

#[test]
fn test_trim_out_of_range() {
    let control_points = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(2.0, 1.0, 0.0),
        Point3::new(3.0, 0.0, 0.0),
    ];
    let knot_vector = KnotVector::new(vec![0.0, 1.0], vec![4, 4]).expect("knot vector");
    let curve =
        BsplineCurve::new(control_points, None, knot_vector, 3, false).expect("create curve");

    let err = curve
        .trim(-0.1, 0.4)
        .expect_err("start before domain should fail");
    assert!(
        matches!(err, BsplineError::ParameterOutOfRange { .. }),
        "expected parameter out of range error"
    );
}

#[test]
fn test_reverse_curve() {
    let control_points = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(2.0, 1.0, 0.0),
        Point3::new(3.0, 0.0, 0.0),
    ];
    let knot_vector = KnotVector::new(vec![0.0, 1.0], vec![4, 4]).expect("knot vector");
    let curve =
        BsplineCurve::new(control_points, None, knot_vector, 3, false).expect("create curve");

    let reversed = curve.reversed().expect("reverse curve");
    assert!(
        (reversed.domain().min - curve.domain().min).abs() < 1e-9,
        "reversed curve should keep domain min"
    );
    assert!(
        (reversed.domain().max - curve.domain().max).abs() < 1e-9,
        "reversed curve should keep domain max"
    );

    let min = curve.domain().min;
    let max = curve.domain().max;
    let sum = min + max;

    let start_eval = reversed.evaluate(min);
    let end_eval = reversed.evaluate(max);
    assert!(
        (start_eval - curve.evaluate(max)).length() < 1e-9,
        "reversed start should match original end"
    );
    assert!(
        (end_eval - curve.evaluate(min)).length() < 1e-9,
        "reversed end should match original start"
    );

    let mid = (min + max) * 0.5;
    let reversed_mid = reversed.evaluate(mid);
    let original_mirrored = curve.evaluate(sum - mid);
    assert!(
        (reversed_mid - original_mirrored).length() < 1e-9,
        "reversed curve should mirror evaluation for interior points"
    );
}

#[test]
fn test_transform_curve() {
    let control_points = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(2.0, 1.0, 0.0),
        Point3::new(3.0, 1.0, 0.0),
    ];
    let knot_vector = KnotVector::new(vec![0.0, 1.0], vec![4, 4]).expect("knot vector");
    let curve =
        BsplineCurve::new(control_points, None, knot_vector, 3, false).expect("create curve");

    let mut translated = curve.clone();
    let translation = Vector3::new(2.0, -1.0, 0.5);
    translated.transform(Matrix3::IDENTITY, translation);

    let sample = 0.6;
    let original_point = curve.evaluate(sample);
    let translated_point = translated.evaluate(sample);
    assert!(
        (translated_point - (original_point + translation)).length() < 1e-9,
        "translation should shift curve points"
    );

    let mut rotated = curve.clone();
    let rotation = Matrix3::from_rotation_z(std::f64::consts::FRAC_PI_2);
    rotated.transform(rotation, Vector3::ZERO);
    let rotated_point = rotated.evaluate(sample);
    let expected_rotation = rotation * original_point;
    assert!(
        (rotated_point - expected_rotation).length() < 1e-9,
        "rotation should apply to control points"
    );
}

#[test]
fn test_point_and_derivative() {
    let points = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(2.0, 1.0, 0.0),
        Point3::new(3.0, 0.0, 0.0),
    ];
    let curve =
        BsplineCurve::interpolate_points(&points, 3, false, true).expect("interpolation ok");

    let parameter = 0.4;
    let (point, derivative) = curve.point_and_derivative(parameter);
    let eval_point = curve.evaluate(parameter);
    assert!(
        (point - eval_point).length() < 1e-9,
        "point_and_derivative should return same position as evaluate"
    );

    let h = 1e-6;
    let forward = curve.evaluate(parameter + h);
    let finite_diff = (forward - point) / h;
    assert!(
        (derivative - finite_diff).length() < 1e-4,
        "derivative should match finite difference approximation"
    );
}

#[test]
fn test_interpolation_with_tangents_basic() {
    let points = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 2.0, 0.0),
        Point3::new(3.0, 3.0, 0.0),
    ];
    let tangents = vec![
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(1.0, 1.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
    ];
    let curve = BsplineCurve::interpolate_with_tangents(&points, &tangents, false, true)
        .expect("hermite interpolation");

    let domain = curve.domain();
    for (i, point) in points.iter().enumerate() {
        let t = i as f64 / (points.len() - 1) as f64;
        let eval = curve.evaluate(domain.min + (domain.max - domain.min) * t);
        assert!(
            (eval - *point).length() < 1e-6,
            "curve should pass through point {}",
            i
        );
    }

    let start_derivative = curve.derivative(domain.min, 1);
    assert!(
        start_derivative.angle_between(tangents[0]) < 1e-3,
        "start derivative should align with provided tangent"
    );
}

#[test]
fn test_second_derivative_line_curve() {
    let points = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(2.0, 0.0, 0.0),
        Point3::new(3.0, 0.0, 0.0),
    ];
    let curve =
        BsplineCurve::interpolate_points(&points, 3, false, false).expect("line interpolation");
    let domain = curve.domain();
    let mid = (domain.min + domain.max) * 0.5;
    let second = curve.derivative(mid, 2);
    assert!(
        second.length() < 1e-8,
        "second derivative of straight line should be zero"
    );
}

#[test]
fn test_derivative_rational_matches_finite_difference() {
    let control_points = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 2.0, 0.0),
        Point3::new(2.0, 1.0, 0.0),
        Point3::new(3.0, 0.5, 0.0),
    ];
    let weights = vec![1.0, 2.0, 0.5, 1.5];
    let knot_vector =
        KnotVector::new(vec![0.0, 1.0], vec![4, 4]).expect("knot vector for rational curve");
    let curve = BsplineCurve::new(control_points, Some(weights), knot_vector, 3, false)
        .expect("create rational curve");

    let domain = curve.domain();
    let u = (domain.min + domain.max) * 0.6;
    let first = curve.derivative(u, 1);
    let h = 1e-6;
    let forward = curve.evaluate(u + h);
    let point = curve.evaluate(u);
    let finite = (forward - point) / h;
    assert!(
        (first - finite).length() < 1e-4,
        "rational derivative should match finite difference"
    );
}

#[test]
fn test_planar_offset_line_curve() {
    let points = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(2.0, 0.0, 0.0),
        Point3::new(3.0, 0.0, 0.0),
    ];
    let curve = BsplineCurve::interpolate_points(&points, 3, false, false)
        .expect("interpolation should succeed");
    let plane = PlaneSurface::from_normal(Point3::ZERO, Vector3::Z).unwrap();
    let offset = curve
        .planar_offset(&plane, 1.0, 5)
        .expect("offset should succeed");

    let domain = offset.domain();
    let start = offset.evaluate(domain.min);
    let end = offset.evaluate(domain.max);
    assert!((start - Point3::new(0.0, 1.0, 0.0)).length() < 1e-6);
    assert!((end - Point3::new(3.0, 1.0, 0.0)).length() < 1e-6);

    let err = curve.planar_offset(&plane, 1.0, 1).unwrap_err();
    assert!(matches!(err, BsplineError::InsufficientSamples(1)));
}

#[test]
fn test_split_out_of_range() {
    let control_points = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(2.0, 1.0, 0.0),
        Point3::new(3.0, 0.0, 0.0),
    ];
    let knot_vector = KnotVector::new(vec![0.0, 1.0], vec![4, 4]).expect("knot vector");
    let curve =
        BsplineCurve::new(control_points, None, knot_vector, 3, false).expect("create curve");

    let err_start = curve.split(0.0).expect_err("split at start should fail");
    assert!(
        matches!(err_start, BsplineError::ParameterOutOfRange { .. }),
        "expected ParameterOutOfRange at start"
    );

    let err_end = curve.split(1.0).expect_err("split at end should fail");
    assert!(
        matches!(err_end, BsplineError::ParameterOutOfRange { .. }),
        "expected ParameterOutOfRange at end"
    );
}

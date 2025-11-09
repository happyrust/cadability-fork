//! B-Spline 曲线与曲面定义与算法基础。

use crate::{
    geometry::plane::PlaneSurface,
    math::{normalize_or_zero, Matrix3, Point2, Point3, Vector3},
};
use thiserror::Error;

const EPS: f64 = 1e-12;
const PARAM_EPS: f64 = 1e-9;

fn find_span_generic(degree: usize, parameter: f64, knots: &[f64], control_count: usize) -> usize {
    let n = control_count - 1;
    if parameter <= knots[degree] {
        return degree;
    }
    if parameter >= knots[n + 1] {
        return n;
    }
    let mut low = degree;
    let mut high = n + 1;
    let mut mid = (low + high) / 2;
    while parameter < knots[mid] || parameter >= knots[mid + 1] {
        if parameter < knots[mid] {
            high = mid;
        } else {
            low = mid;
        }
        mid = (low + high) / 2;
    }
    mid
}

fn basis_functions_generic(degree: usize, span: usize, parameter: f64, knots: &[f64]) -> Vec<f64> {
    let mut basis = vec![0.0; degree + 1];
    let mut left = vec![0.0; degree + 1];
    let mut right = vec![0.0; degree + 1];
    basis[0] = 1.0;
    for j in 1..=degree {
        left[j] = parameter - knots[span + 1 - j];
        right[j] = knots[span + j] - parameter;
        let mut saved = 0.0;
        for r in 0..j {
            let denom = right[r + 1] + left[j - r];
            let temp = if denom.abs() <= EPS {
                0.0
            } else {
                basis[r] / denom
            };
            basis[r] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        basis[j] = saved;
    }
    basis
}

fn basis_functions_with_derivative_generic(
    degree: usize,
    span: usize,
    parameter: f64,
    knots: &[f64],
) -> (Vec<f64>, Vec<f64>) {
    let basis = basis_functions_generic(degree, span, parameter, knots);
    if degree == 0 {
        return (basis, vec![0.0]);
    }
    let lower_basis = basis_functions_generic(degree - 1, span, parameter, knots);
    let mut derivatives = vec![0.0; degree + 1];
    let degree_f = degree as f64;
    for j in 0..=degree {
        let mut derivative = 0.0;
        let i = span - degree + j;
        if j > 0 {
            let denom = knots[i + degree] - knots[i];
            if denom.abs() > EPS {
                derivative += degree_f * lower_basis[j - 1] / denom;
            }
        }
        if j < degree {
            let denom = knots[i + degree + 1] - knots[i + 1];
            if denom.abs() > EPS {
                derivative -= degree_f * lower_basis[j] / denom;
            }
        }
        derivatives[j] = derivative;
    }
    (basis, derivatives)
}

/// 曲线/曲面参数区间。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ParameterRange {
    /// 区间起点。
    pub min: f64,
    /// 区间终点。
    pub max: f64,
}

impl ParameterRange {
    /// 创建区间，要求 `min <= max`。
    pub fn new(min: f64, max: f64) -> Self {
        assert!(min <= max, "parameter range requires min <= max");
        Self { min, max }
    }
}

fn clamp_parameter(range: ParameterRange, mut parameter: f64) -> f64 {
    if parameter < range.min {
        parameter = range.min;
    }
    if parameter > range.max {
        parameter = range.max;
    }
    if (parameter - range.max).abs() <= PARAM_EPS {
        let length = range.max - range.min;
        if length > PARAM_EPS {
            parameter = range.max - PARAM_EPS.min(length * 0.5);
        }
    }
    parameter
}

fn binomial(n: usize, k: usize) -> usize {
    if k > n {
        return 0;
    }
    let k = k.min(n - k);
    let mut result = 1;
    for i in 0..k {
        result = result * (n - i) / (i + 1);
    }
    result
}

fn wrap_periodic_parameter(range: ParameterRange, parameter: f64) -> f64 {
    let length = range.max - range.min;
    if length <= PARAM_EPS {
        return range.min;
    }
    let offset = (parameter - range.min).rem_euclid(length);
    let mut wrapped = range.min + offset;
    if (wrapped - range.max).abs() <= PARAM_EPS {
        wrapped = range.max - PARAM_EPS.min(length * 0.5);
    }
    wrapped
}

fn normalize_parameter(range: ParameterRange, parameter: f64, periodic: bool) -> f64 {
    if periodic {
        wrap_periodic_parameter(range, parameter)
    } else {
        clamp_parameter(range, parameter)
    }
}

/// 曲面一阶导数结果。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceDerivatives {
    /// 对 `u` 的偏导。
    pub du: Vector3,
    /// 对 `v` 的偏导。
    pub dv: Vector3,
}

/// 三维参数曲线接口。
pub trait ParametricCurve3D {
    /// 曲线次数（degree）。
    fn degree(&self) -> usize;
    /// 参数区间。
    fn domain(&self) -> ParameterRange;
    /// 计算给定参数的三维坐标。
    fn evaluate(&self, parameter: f64) -> Point3;
    /// 返回给定阶数的导数向量（目前仅支持一阶）。
    fn derivative(&self, parameter: f64, order: usize) -> Vector3;
    /// 是否在参数方向上周期。
    fn is_periodic(&self) -> bool;
    /// 克隆当前曲线并返回 trait 对象。
    fn clone_box(&self) -> Box<dyn ParametricCurve3D>;
}

impl Clone for Box<dyn ParametricCurve3D> {
    fn clone(&self) -> Self {
        self.clone_box()
    }
}

/// 参数曲面接口。
pub trait ParametricSurface {
    /// `u` 方向次数。
    fn u_degree(&self) -> usize;
    /// `v` 方向次数。
    fn v_degree(&self) -> usize;
    /// `u` 参数区间。
    fn u_range(&self) -> ParameterRange;
    /// `v` 参数区间。
    fn v_range(&self) -> ParameterRange;
    /// 给定参数求三维点。
    fn evaluate(&self, uv: Point2) -> Point3;
    /// 曲面法向。
    fn normal(&self, uv: Point2) -> Vector3;
    /// 一阶导数。
    fn derivatives(&self, uv: Point2) -> SurfaceDerivatives;
    /// `u` 方向是否周期。
    fn is_periodic_u(&self) -> bool;
    /// `v` 方向是否周期。
    fn is_periodic_v(&self) -> bool;
}

/// B-Spline 构造错误。
#[derive(Debug, Error)]
pub enum BsplineError {
    /// Degree 非法。
    #[error("degree must be positive and less than control point count")]
    InvalidDegree,
    /// Knot 向量长度不一致。
    #[error("knot values and multiplicities must have identical length")]
    KnotLengthMismatch,
    /// Knot 序列必须非递减。
    #[error("knot sequence must be non-decreasing")]
    KnotNotSorted,
    /// 权重数量与控制点不符。
    #[error("weights length must match control point count")]
    InvalidWeightLength,
    /// 控制网尺寸不匹配。
    #[error("control net dimensions mismatch")]
    InvalidControlNet,
    /// 插值失败（点数量不足或求解失败）。
    #[error("interpolation failed: {0}")]
    InterpolationFailed(String),
    /// 点与导数数量不一致。
    #[error("points ({points}) and tangents ({tangents}) must have identical length")]
    InconsistentTangentCount {
        /// 点数量。
        points: usize,
        /// 导数数量。
        tangents: usize,
    },
    /// 采样点数量不足。
    #[error("offset requires at least 2 samples, got {0}")]
    InsufficientSamples(usize),
    /// 参数区间非法。
    #[error("invalid parameter range: start {start}, end {end}")]
    InvalidParameterRange {
        /// 起始参数。
        start: f64,
        /// 结束参数。
        end: f64,
    },
    /// 裁剪多边形需要至少 3 个点。
    #[error("clip polygon must contain at least 3 points")]
    InvalidClipPolygon,
    /// 裁剪当前暂不支持（例如多边形未覆盖整个参数域）。
    #[error("clip polygon is not yet supported for the provided domain")]
    ClipNotSupported,
    /// 参数超出定义域。
    #[error("parameter {parameter} outside domain [{min}, {max}]")]
    ParameterOutOfRange {
        /// 输入参数。
        parameter: f64,
        /// 区间下界。
        min: f64,
        /// 区间上界。
        max: f64,
    },
    /// 当前实现暂不支持周期 B-Spline 操作。
    #[error("operation not supported for periodic B-spline curves")]
    PeriodicNotSupported,
}

/// B-Spline knot 向量描述。
#[derive(Debug, Clone, PartialEq)]
pub struct KnotVector {
    values: Vec<f64>,
    multiplicities: Vec<usize>,
}

impl KnotVector {
    /// 构造 knot 向量。
    pub fn new(values: Vec<f64>, multiplicities: Vec<usize>) -> Result<Self, BsplineError> {
        if values.len() != multiplicities.len() {
            return Err(BsplineError::KnotLengthMismatch);
        }
        if values
            .windows(2)
            .any(|w| w[0].is_nan() || w[1].is_nan() || w[0] > w[1])
        {
            return Err(BsplineError::KnotNotSorted);
        }
        Ok(Self {
            values,
            multiplicities,
        })
    }

    /// 返回原始 knot 值。
    pub fn values(&self) -> &[f64] {
        &self.values
    }

    /// 返回各节点重数。
    pub fn multiplicities(&self) -> &[usize] {
        &self.multiplicities
    }

    /// 总节点个数（按重数统计）。
    pub fn knot_count(&self) -> usize {
        self.multiplicities.iter().sum()
    }

    /// Knot 区间。
    pub fn span(&self) -> ParameterRange {
        ParameterRange::new(
            self.values.first().copied().unwrap_or(0.0),
            self.values.last().copied().unwrap_or(0.0),
        )
    }

    /// 展平后的 knot 序列（考虑重数）。
    pub fn flattened(&self) -> Vec<f64> {
        let mut flattened = Vec::with_capacity(self.knot_count());
        for (&value, &mult) in self.values.iter().zip(self.multiplicities.iter()) {
            flattened.extend(std::iter::repeat(value).take(mult));
        }
        flattened
    }
}

fn knot_vector_from_flattened(flat: &[f64]) -> Result<KnotVector, BsplineError> {
    if flat.is_empty() {
        return Err(BsplineError::InterpolationFailed(
            "knot vector cannot be empty".to_string(),
        ));
    }
    let mut values: Vec<f64> = Vec::new();
    let mut multiplicities: Vec<usize> = Vec::new();
    for &value in flat {
        if let Some(last) = values.last() {
            if (value - *last).abs() < EPS {
                *multiplicities.last_mut().unwrap() += 1;
            } else {
                values.push(value);
                multiplicities.push(1);
            }
        } else {
            values.push(value);
            multiplicities.push(1);
        }
    }
    KnotVector::new(values, multiplicities)
}

fn assign_weighted_point(
    target_idx: usize,
    source_idx: usize,
    points: &mut [Point3],
    weights: &mut Option<Vec<f64>>,
    weighted_points: &[Point3],
    weighted_weights: &Option<Vec<f64>>,
) {
    if let Some(weighted_w) = weighted_weights {
        let weight = weighted_w[source_idx];
        if let Some(ref mut w) = weights.as_mut() {
            w[target_idx] = weight;
        }
        if weight.abs() > EPS {
            points[target_idx] = weighted_points[source_idx] / weight;
        } else {
            points[target_idx] = weighted_points[source_idx];
        }
    } else {
        points[target_idx] = weighted_points[source_idx];
    }
}

fn derivative_control_nets_vec3(
    points: &[Point3],
    knots: &[f64],
    degree: usize,
    order: usize,
) -> (Vec<Vec<Point3>>, Vec<Vec<f64>>) {
    let mut nets = Vec::with_capacity(order + 1);
    let mut knot_levels = Vec::with_capacity(order + 1);
    nets.push(points.to_vec());
    knot_levels.push(knots.to_vec());

    let mut current_points = points.to_vec();
    let mut current_knots = knots.to_vec();
    let mut current_degree = degree;

    for _ in 1..=order {
        if current_degree == 0 || current_points.len() < 2 {
            nets.push(vec![Point3::ZERO; current_points.len().saturating_sub(1)]);
            knot_levels.push(current_knots.clone());
            current_points = Vec::new();
            current_knots = Vec::new();
            current_degree = 0;
            continue;
        }

        let mut next_points = Vec::with_capacity(current_points.len() - 1);
        for i in 0..(current_points.len() - 1) {
            let denom = current_knots[i + current_degree + 1] - current_knots[i + 1];
            let factor = if denom.abs() > EPS {
                current_degree as f64 / denom
            } else {
                0.0
            };
            next_points.push((current_points[i + 1] - current_points[i]) * factor);
        }
        let next_knots = if current_knots.len() > 2 {
            current_knots[1..current_knots.len() - 1].to_vec()
        } else {
            Vec::new()
        };

        nets.push(next_points.clone());
        knot_levels.push(next_knots.clone());
        current_points = next_points;
        current_knots = next_knots;
        current_degree -= 1;
    }

    (nets, knot_levels)
}

fn derivative_control_nets_scalar(
    points: &[f64],
    knots: &[f64],
    degree: usize,
    order: usize,
) -> (Vec<Vec<f64>>, Vec<Vec<f64>>) {
    let mut nets = Vec::with_capacity(order + 1);
    let mut knot_levels = Vec::with_capacity(order + 1);
    nets.push(points.to_vec());
    knot_levels.push(knots.to_vec());

    let mut current_points = points.to_vec();
    let mut current_knots = knots.to_vec();
    let mut current_degree = degree;

    for _ in 1..=order {
        if current_degree == 0 || current_points.len() < 2 {
            nets.push(vec![0.0; current_points.len().saturating_sub(1)]);
            knot_levels.push(current_knots.clone());
            current_points = Vec::new();
            current_knots = Vec::new();
            current_degree = 0;
            continue;
        }

        let mut next_points = Vec::with_capacity(current_points.len() - 1);
        for i in 0..(current_points.len() - 1) {
            let denom = current_knots[i + current_degree + 1] - current_knots[i + 1];
            let factor = if denom.abs() > EPS {
                current_degree as f64 / denom
            } else {
                0.0
            };
            next_points.push((current_points[i + 1] - current_points[i]) * factor);
        }
        let next_knots = if current_knots.len() > 2 {
            current_knots[1..current_knots.len() - 1].to_vec()
        } else {
            Vec::new()
        };

        nets.push(next_points.clone());
        knot_levels.push(next_knots.clone());
        current_points = next_points;
        current_knots = next_knots;
        current_degree -= 1;
    }

    (nets, knot_levels)
}

fn evaluate_bspline_vec3(
    control_points: &[Point3],
    knots: &[f64],
    degree: usize,
    u: f64,
) -> Vector3 {
    if control_points.is_empty() {
        return Vector3::ZERO;
    }
    if degree == 0 || control_points.len() == 1 {
        return control_points[0];
    }
    let span = find_span_generic(degree, u, knots, control_points.len());
    let basis = basis_functions_generic(degree, span, u, knots);
    let mut point = Point3::ZERO;
    for (j, n) in basis.iter().enumerate() {
        let idx = span - degree + j;
        point += control_points[idx] * *n;
    }
    point
}

fn evaluate_bspline_scalar(control_points: &[f64], knots: &[f64], degree: usize, u: f64) -> f64 {
    if control_points.is_empty() {
        return 0.0;
    }
    if degree == 0 || control_points.len() == 1 {
        return control_points[0];
    }
    let span = find_span_generic(degree, u, knots, control_points.len());
    let basis = basis_functions_generic(degree, span, u, knots);
    let mut value = 0.0;
    for (j, n) in basis.iter().enumerate() {
        let idx = span - degree + j;
        value += control_points[idx] * *n;
    }
    value
}

/// B-Spline 曲线描述。
#[derive(Debug, Clone)]
pub struct BsplineCurve {
    control_points: Vec<Point3>,
    weights: Option<Vec<f64>>,
    knot_vector: KnotVector,
    degree: usize,
    periodic: bool,
    domain: ParameterRange,
}

impl BsplineCurve {
    /// 使用给定控制点、权重和 knot 构造 B-Spline 曲线。
    pub fn new(
        control_points: Vec<Point3>,
        weights: Option<Vec<f64>>,
        knot_vector: KnotVector,
        degree: usize,
        periodic: bool,
    ) -> Result<Self, BsplineError> {
        if degree == 0 || control_points.len() <= degree {
            return Err(BsplineError::InvalidDegree);
        }
        if let Some(ref w) = weights {
            if w.len() != control_points.len() {
                return Err(BsplineError::InvalidWeightLength);
            }
        }
        let domain = knot_vector.span();
        Ok(Self {
            control_points,
            weights,
            knot_vector,
            degree,
            periodic,
            domain,
        })
    }

    /// 控制点列表。
    pub fn control_points(&self) -> &[Point3] {
        &self.control_points
    }

    /// 可选权重列表。
    pub fn weights(&self) -> Option<&[f64]> {
        self.weights.as_deref()
    }

    /// knot 信息。
    pub fn knot_vector(&self) -> &KnotVector {
        &self.knot_vector
    }

    /// 曲线次数。
    pub fn degree(&self) -> usize {
        self.degree
    }

    fn flattened_knots(&self) -> Vec<f64> {
        self.knot_vector.flattened()
    }

    fn adjust_parameter(&self, parameter: f64) -> f64 {
        normalize_parameter(self.domain, parameter, self.periodic)
    }

    fn find_span(&self, u: f64, knots: &[f64]) -> usize {
        find_span_generic(self.degree, u, knots, self.control_points.len())
    }

    fn basis_functions(&self, span: usize, u: f64, degree: usize, knots: &[f64]) -> Vec<f64> {
        basis_functions_generic(degree, span, u, knots)
    }

    /// 插入结（knot insertion）。
    ///
    /// 在参数 `u` 处插入 `r` 次结，增加控制点数量但不改变曲线形状。
    ///
    /// - `u`: 要插入的结参数值
    /// - `r`: 插入次数（默认1次）
    ///
    /// 返回插入结后的新曲线，以及插入位置的索引。
    pub fn insert_knot(&self, u: f64, r: usize) -> Result<(Self, usize), BsplineError> {
        if r == 0 {
            return Ok((self.clone(), 0));
        }
        if self.periodic {
            return Err(BsplineError::PeriodicNotSupported);
        }

        let knots = self.flattened_knots();
        let domain = self.domain;

        if u <= domain.min || u >= domain.max {
            return Err(BsplineError::ParameterOutOfRange {
                parameter: u,
                min: domain.min,
                max: domain.max,
            });
        }

        let p = self.degree;
        let n = self.control_points.len() - 1;
        let m = n + p + 1;
        let k = self.find_span(u, &knots);

        let mut s = 0;
        let mut idx = k;
        while idx > 0 && (knots[idx] - u).abs() < EPS {
            s += 1;
            if idx == 0 {
                break;
            }
            idx -= 1;
        }

        if s >= p {
            return Ok((self.clone(), k - s));
        }

        let r_actual = r.min(p - s);
        if r_actual == 0 {
            return Ok((self.clone(), k - s));
        }

        let new_n = n + r_actual;
        let mut new_knots = vec![0.0; m + r_actual + 1];
        let mut new_points = vec![Point3::ZERO; new_n + 1];
        let mut new_weights = self.weights.as_ref().map(|_| vec![0.0; new_n + 1]);

        for i in 0..=k {
            new_knots[i] = knots[i];
        }
        for i in 1..=r_actual {
            new_knots[k + i] = u;
        }
        for i in (k + 1)..=m {
            new_knots[i + r_actual] = knots[i];
        }

        for i in 0..=(k - p) {
            new_points[i] = self.control_points[i];
            if let Some(ref mut nw) = new_weights {
                nw[i] = self.weights.as_ref().unwrap()[i];
            }
        }
        for i in (k - s)..=n {
            new_points[i + r_actual] = self.control_points[i];
            if let Some(ref mut nw) = new_weights {
                nw[i + r_actual] = self.weights.as_ref().unwrap()[i];
            }
        }

        let last_index = self.control_points.len() - 1;
        let mut rw_points = Vec::with_capacity(p + 1);
        let mut rw_weights = self.weights.as_ref().map(|_| Vec::with_capacity(p + 1));

        for i in 0..=p {
            let src_index = (k - p + i).min(last_index);
            let point = self.control_points[src_index];
            if let Some(weights) = self.weights.as_ref() {
                let weight = weights[src_index];
                rw_points.push(point * weight);
                if let Some(ref mut rw) = rw_weights {
                    rw.push(weight);
                }
            } else {
                rw_points.push(point);
            }
        }

        let mut l_index = 0;
        for j in 1..=r_actual {
            l_index = k - p + j;
            let upper = p - j - s;
            for i in 0..=upper {
                let denom = knots[i + k + 1] - knots[l_index + i];
                let alpha = if denom.abs() > EPS {
                    (u - knots[l_index + i]) / denom
                } else {
                    0.0
                };
                let next_point = rw_points[i + 1];
                let current_point = rw_points[i];
                rw_points[i] = current_point * (1.0 - alpha) + next_point * alpha;
                if let Some(ref mut rw) = rw_weights {
                    let current_weight = rw[i];
                    let next_weight = rw[i + 1];
                    rw[i] = (1.0 - alpha) * current_weight + alpha * next_weight;
                }
            }

            assign_weighted_point(
                l_index,
                0,
                &mut new_points,
                &mut new_weights,
                &rw_points,
                &rw_weights,
            );
            let dest = k + r_actual - j - s;
            let source = (p - j - s) as usize;
            assign_weighted_point(
                dest,
                source,
                &mut new_points,
                &mut new_weights,
                &rw_points,
                &rw_weights,
            );
        }

        for i in (l_index + 1)..(k - s) {
            let source = (i - l_index) as usize;
            assign_weighted_point(
                i,
                source,
                &mut new_points,
                &mut new_weights,
                &rw_points,
                &rw_weights,
            );
        }

        let new_knot_vector = knot_vector_from_flattened(&new_knots)?;
        let new_curve = BsplineCurve::new(
            new_points,
            new_weights,
            new_knot_vector,
            self.degree,
            self.periodic,
        )?;

        Ok((new_curve, k - s))
    }

    /// 将曲线在参数 `u` 处分割为左右两段。
    ///
    /// 通过在 `u` 处填充到最高重数，再拆分产生两个新的 B-Spline 曲线。
    pub fn split(&self, u: f64) -> Result<(Self, Self), BsplineError> {
        if self.periodic {
            return Err(BsplineError::PeriodicNotSupported);
        }
        let domain = self.domain;
        if u <= domain.min || u >= domain.max {
            return Err(BsplineError::ParameterOutOfRange {
                parameter: u,
                min: domain.min,
                max: domain.max,
            });
        }

        let (refined, _) = self.insert_knot(u, self.degree)?;
        let refined_knots = refined.flattened_knots();
        let span = refined.find_span(u, &refined_knots);
        let index = span.checked_sub(self.degree).ok_or_else(|| {
            BsplineError::InterpolationFailed("split span index underflow".to_string())
        })?;

        let all_points = refined.control_points();
        if index >= all_points.len() {
            return Err(BsplineError::InterpolationFailed(
                "split produced invalid control point index".to_string(),
            ));
        }

        let left_points = all_points[..=index].to_vec();
        let right_points = all_points[index..].to_vec();

        let (left_weights, right_weights) = if let Some(weights) = refined.weights() {
            let mut lw = Vec::with_capacity(index + 1);
            lw.extend_from_slice(&weights[..=index]);
            let mut rw = Vec::with_capacity(weights.len() - index);
            rw.extend_from_slice(&weights[index..]);
            (Some(lw), Some(rw))
        } else {
            (None, None)
        };

        let left_knot_count = left_points.len() + self.degree + 1;
        let right_knot_count = right_points.len() + self.degree + 1;
        if refined_knots.len() < left_knot_count || refined_knots.len() < right_knot_count {
            return Err(BsplineError::InterpolationFailed(
                "split produced inconsistent knot vector lengths".to_string(),
            ));
        }

        let mut left_flat = refined_knots[..left_knot_count].to_vec();
        let mut right_flat = refined_knots[refined_knots.len() - right_knot_count..].to_vec();

        // 归一化分割点附近的数值，避免浮点微差导致的重复 knot 判断失败。
        for value in &mut left_flat {
            if (*value - u).abs() < EPS {
                *value = u;
            }
            if (*value - domain.min).abs() < EPS {
                *value = domain.min;
            }
        }
        for value in &mut right_flat {
            if (*value - u).abs() < EPS {
                *value = u;
            }
            if (*value - domain.max).abs() < EPS {
                *value = domain.max;
            }
        }

        // 确保端点精确匹配。
        if let Some(first) = left_flat.first_mut() {
            *first = domain.min;
        }
        if let Some(last) = left_flat.last_mut() {
            *last = u;
        }
        if let Some(first) = right_flat.first_mut() {
            *first = u;
        }
        if let Some(last) = right_flat.last_mut() {
            *last = domain.max;
        }

        let left_knots = knot_vector_from_flattened(&left_flat)?;
        let right_knots = knot_vector_from_flattened(&right_flat)?;

        let left_curve = BsplineCurve::new(
            left_points,
            left_weights,
            left_knots,
            self.degree,
            self.periodic,
        )?;
        let right_curve = BsplineCurve::new(
            right_points,
            right_weights,
            right_knots,
            self.degree,
            self.periodic,
        )?;

        Ok((left_curve, right_curve))
    }

    /// 返回参数方向相反的曲线副本。
    pub fn reversed(&self) -> Result<Self, BsplineError> {
        if self.periodic {
            return Err(BsplineError::PeriodicNotSupported);
        }
        let reversed_points: Vec<Point3> = self.control_points.iter().copied().rev().collect();
        let reversed_weights = self
            .weights
            .as_ref()
            .map(|w| w.iter().copied().rev().collect::<Vec<f64>>());
        let flat = self.flattened_knots();
        if flat.is_empty() {
            return Err(BsplineError::InterpolationFailed(
                "knot vector cannot be empty".to_string(),
            ));
        }
        let min = flat.first().copied().unwrap();
        let max = flat.last().copied().unwrap();
        let sum = min + max;
        let mut mirrored: Vec<f64> = flat.iter().map(|k| sum - k).collect();
        mirrored.reverse();
        let new_knot_vector = knot_vector_from_flattened(&mirrored)?;
        BsplineCurve::new(
            reversed_points,
            reversed_weights,
            new_knot_vector,
            self.degree,
            self.periodic,
        )
    }

    /// 对曲线应用线性变换与平移。
    pub fn transform(&mut self, rotation: Matrix3, translation: Vector3) {
        for point in &mut self.control_points {
            *point = rotation * *point + translation;
        }
        // 权重在仿射变换下保持不变，无需处理。
    }

    /// 返回给定参数处的点与一阶导数（切向量）。
    pub fn point_and_derivative(&self, parameter: f64) -> (Point3, Vector3) {
        let point = self.evaluate(parameter);
        let tangent = self.derivative(parameter, 1);
        (point, tangent)
    }

    /// 在给定平面内对曲线进行法向偏移，返回新的 B-Spline 曲线。
    pub fn planar_offset(
        &self,
        plane: &PlaneSurface,
        distance: f64,
        samples: usize,
    ) -> Result<Self, BsplineError> {
        if samples < 2 {
            return Err(BsplineError::InsufficientSamples(samples));
        }
        if self.periodic {
            return self.planar_offset_periodic(plane, distance);
        }

        let domain = self.domain;
        let mut points = Vec::with_capacity(samples);
        let mut tangents = Vec::with_capacity(samples);
        let plane_normal = plane.normal();

        for i in 0..samples {
            let t = i as f64 / (samples - 1) as f64;
            let u = domain.min + (domain.max - domain.min) * t;
            let (point, tangent_vec) = self.point_and_derivative(u);
            let tangent = normalize_or_zero(tangent_vec);
            let mut offset_dir = normalize_or_zero(plane_normal.cross(tangent));
            if offset_dir.length_squared() <= EPS {
                // fallback：使用平面 U 轴的正交方向
                offset_dir = normalize_or_zero(plane.u_axis());
                if offset_dir.length_squared() <= EPS {
                    offset_dir = normalize_or_zero(plane.v_axis());
                }
            }

            points.push(point + offset_dir * distance);
            tangents.push(tangent_vec);
        }

        BsplineCurve::interpolate_with_tangents(&points, &tangents, false, true)
    }

    fn planar_offset_periodic(
        &self,
        plane: &PlaneSurface,
        distance: f64,
    ) -> Result<Self, BsplineError> {
        if self.control_points.is_empty() {
            return Err(BsplineError::InvalidControlNet);
        }

        let plane_normal = plane.normal();
        let domain = self.domain;
        let sample_count = self.control_points.len().max(2);
        let mut offset_dirs = Vec::with_capacity(sample_count);

        for i in 0..sample_count {
            let t = i as f64 / sample_count as f64;
            let u = domain.min + (domain.max - domain.min) * t;
            let tangent_vec = self.derivative(u, 1);
            let tangent = normalize_or_zero(tangent_vec);
            let mut offset_dir = normalize_or_zero(plane_normal.cross(tangent));
            if offset_dir.length_squared() <= EPS {
                offset_dir = normalize_or_zero(plane.u_axis());
                if offset_dir.length_squared() <= EPS {
                    offset_dir = normalize_or_zero(plane.v_axis());
                }
            }
            offset_dirs.push(offset_dir);
        }

        let mut offset_points = self.control_points.clone();
        let len = offset_points.len();
        for (idx, point) in offset_points.iter_mut().enumerate() {
            let ratio = idx as f64 / len as f64;
            let sample_idx = ((ratio * sample_count as f64).floor() as usize)
                .min(sample_count.saturating_sub(1));
            let dir = offset_dirs[sample_idx];
            *point = *point + dir * distance;
        }

        BsplineCurve::new(
            offset_points,
            self.weights.clone(),
            self.knot_vector.clone(),
            self.degree,
            true,
        )
    }

    /// 在参数区间 `[start, end]` 上裁剪曲线。
    ///
    /// 返回的曲线保留原始参数域，且在端点插入必要的结以确保几何连续。
    pub fn trim(&self, start: f64, end: f64) -> Result<Self, BsplineError> {
        if self.periodic {
            return Err(BsplineError::PeriodicNotSupported);
        }
        let domain = self.domain;
        let mut start_param = start;
        let mut end_param = end;
        let mut need_reverse = false;

        // 将参数限定在容差范围内。
        let clamp = |value: f64| -> Result<f64, BsplineError> {
            if value < domain.min - PARAM_EPS || value > domain.max + PARAM_EPS {
                return Err(BsplineError::ParameterOutOfRange {
                    parameter: value,
                    min: domain.min,
                    max: domain.max,
                });
            }
            if (value - domain.min).abs() <= PARAM_EPS {
                Ok(domain.min)
            } else if (value - domain.max).abs() <= PARAM_EPS {
                Ok(domain.max)
            } else {
                Ok(value)
            }
        };

        start_param = clamp(start_param)?;
        end_param = clamp(end_param)?;

        if start_param > end_param {
            std::mem::swap(&mut start_param, &mut end_param);
            need_reverse = true;
        }

        if (end_param - start_param).abs() <= PARAM_EPS {
            return Err(BsplineError::InvalidParameterRange {
                start: start_param,
                end: end_param,
            });
        }

        if (start_param - domain.min).abs() <= PARAM_EPS
            && (end_param - domain.max).abs() <= PARAM_EPS
        {
            return Ok(self.clone());
        }

        let mut result = self.clone();

        if end_param < domain.max - PARAM_EPS {
            let (left, _) = result.split(end_param)?;
            result = left;
        }

        if start_param > domain.min + PARAM_EPS {
            let (_, right) = result.split(start_param)?;
            result = right;
        }

        if need_reverse {
            result = result.reversed()?;
        }

        Ok(result)
    }

    /// 从点集插值生成 B-Spline 曲线。
    ///
    /// 使用全局插值算法，生成经过所有给定点的 B-Spline 曲线。
    ///
    /// # 参数
    /// - `points`: 要插值的点集（至少需要2个点）
    /// - `degree`: 曲线次数（必须在 [1, points.len()-1] 范围内）
    /// - `closed`: 是否生成闭合曲线
    /// - `chord_length_param`: 是否使用弦长参数化（true）或均匀参数化（false）
    ///
    /// # 返回
    /// 返回生成的 B-Spline 曲线，或错误信息。
    pub fn interpolate_points(
        points: &[Point3],
        degree: usize,
        closed: bool,
        chord_length_param: bool,
    ) -> Result<Self, BsplineError> {
        let mut input_points: Vec<Point3> = points.to_vec();
        if closed {
            if input_points.len() < 3 {
                return Err(BsplineError::InterpolationFailed(
                    "closed curve interpolation requires at least 3 points".to_string(),
                ));
            }
            let first = input_points.first().copied().unwrap();
            let last = input_points.last().copied().unwrap();
            if (first - last).length() > EPS {
                input_points.push(first);
            }
        }

        let n = input_points.len();

        if n < 2 {
            return Err(BsplineError::InterpolationFailed(
                "at least 2 points required".to_string(),
            ));
        }

        let max_degree = n - 1;
        let p = degree.min(max_degree);

        if p == 0 {
            return Err(BsplineError::InterpolationFailed(
                "degree must be at least 1".to_string(),
            ));
        }

        // 计算参数值（弦长或均匀参数化）
        let mut params = Vec::with_capacity(n);
        if chord_length_param {
            // 弦长参数化
            let mut total_length = 0.0;
            let mut lengths = Vec::with_capacity(n - 1);
            for i in 0..(n - 1) {
                let dist = (input_points[i + 1] - input_points[i]).length();
                lengths.push(dist);
                total_length += dist;
            }

            params.push(0.0);
            let mut accum = 0.0;
            for &len in &lengths {
                accum += len;
                if total_length > EPS {
                    params.push(accum / total_length);
                } else {
                    // 如果所有点重合，使用均匀参数化
                    params.push(accum / (n - 1) as f64);
                }
            }
        } else {
            // 均匀参数化
            if n > 1 {
                for i in 0..n {
                    params.push(i as f64 / (n - 1) as f64);
                }
            } else {
                params.push(0.0);
            }
        }

        // 对于闭合曲线，需要额外处理
        if closed {
            // 对循环参数进行归一化，移除可能重复的终点。
            if let Some(last) = params.last() {
                if (*last - 1.0).abs() > EPS {
                    params[n - 1] = 1.0;
                }
            }
        }

        // 构建 knot 向量
        // 对于 n 个插值点，需要 n 个控制点，因此需要 n + p + 1 个 knot 值
        // 使用累积弦长方法或均匀分布
        let num_control = n;

        // 对于开放曲线，首尾 knot 有重数 p+1
        // 内部 knot 使用参数值的平均值
        let mut knot_values = Vec::new();
        let mut knot_mults = Vec::new();

        // 第一个 knot：重数 p+1，值为 params[0]
        knot_values.push(params[0]);
        knot_mults.push(p + 1);

        // 内部 knots：使用参数值的平均值
        // 对于 n 个点，有 n-1 个区间，内部需要 n-p 个 knot
        if n > p + 1 {
            for i in 0..(n - p) {
                let mut sum = 0.0;
                for j in 0..p {
                    sum += params[i + j + 1];
                }
                let avg_param = sum / p as f64;

                // 检查是否与前一个 knot 值相同
                if let Some(&last_val) = knot_values.last() {
                    if (avg_param - last_val).abs() < EPS {
                        *knot_mults.last_mut().unwrap() += 1;
                    } else {
                        knot_values.push(avg_param);
                        knot_mults.push(1);
                    }
                } else {
                    knot_values.push(avg_param);
                    knot_mults.push(1);
                }
            }
        }

        // 最后一个 knot：重数 p+1，值为 params[n-1]
        if let Some(&last_param) = params.last() {
            if let Some(&last_knot) = knot_values.last() {
                if (last_param - last_knot).abs() < EPS {
                    *knot_mults.last_mut().unwrap() += 1;
                } else {
                    knot_values.push(last_param);
                    knot_mults.push(p + 1);
                }
            } else {
                knot_values.push(last_param);
                knot_mults.push(p + 1);
            }
        }

        let knot_vector = KnotVector::new(knot_values, knot_mults)?;
        let flattened_knots = knot_vector.flattened();

        // 构建基础函数矩阵并求解线性方程组
        // A * Q = P，其中 A 是基础函数矩阵，Q 是控制点，P 是插值点
        let mut matrix = vec![vec![0.0; num_control]; n];

        for i in 0..n {
            let u = params[i];
            let span = find_span_generic(p, u, &flattened_knots, num_control);
            let basis = basis_functions_generic(p, span, u, &flattened_knots);

            for (j, &b) in basis.iter().enumerate() {
                let ctrl_idx = span - p + j;
                if ctrl_idx < num_control {
                    matrix[i][ctrl_idx] = b;
                }
            }
        }

        // 使用高斯消元法求解线性方程组
        let control_points = solve_linear_system(&matrix, &input_points)?;

        // 闭合曲线使用开放表示，periodic 标记仍为 false（当前不支持周期曲线 evaluate）。
        BsplineCurve::new(control_points, None, knot_vector, p, closed)
    }

    /// 利用给定点与一阶导数进行三次 Hermite 插值，生成 B-Spline 曲线。
    pub fn interpolate_with_tangents(
        points: &[Point3],
        tangents: &[Vector3],
        closed: bool,
        chord_length_param: bool,
    ) -> Result<Self, BsplineError> {
        if points.len() < 2 {
            return Err(BsplineError::InterpolationFailed(
                "at least 2 points required".to_string(),
            ));
        }
        if points.len() != tangents.len() {
            return Err(BsplineError::InconsistentTangentCount {
                points: points.len(),
                tangents: tangents.len(),
            });
        }
        if closed {
            return Err(BsplineError::InterpolationFailed(
                "closed curve tangent interpolation not yet implemented".to_string(),
            ));
        }

        let mut params = Vec::with_capacity(points.len());
        params.push(0.0);
        if chord_length_param {
            let mut accum = 0.0;
            for i in 0..(points.len() - 1) {
                accum += (points[i + 1] - points[i]).length();
                params.push(accum);
            }
            if let Some(last) = params.last().copied() {
                if last > EPS {
                    for value in params.iter_mut() {
                        *value /= last;
                    }
                } else {
                    for (i, value) in params.iter_mut().enumerate() {
                        *value = i as f64 / (points.len() - 1) as f64;
                    }
                }
            }
        } else {
            for i in 1..points.len() {
                params.push(i as f64 / (points.len() - 1) as f64);
            }
        }

        let mut control_points = Vec::with_capacity(3 * (points.len() - 1) + 1);
        let mut knots = Vec::with_capacity(3 * (points.len() - 1) + 8);

        // clamped knot vector for cubic segments
        knots.extend_from_slice(&[0.0, 0.0, 0.0, 0.0]);

        control_points.push(points[0]);
        if points.len() == 2 {
            let dt = (params[1] - params[0]).max(1e-6);
            control_points.push(points[0] + tangents[0] * (dt / 3.0));
            control_points.push(points[1] - tangents[1] * (dt / 3.0));
            control_points.push(points[1]);
            knots.extend_from_slice(&[1.0, 1.0, 1.0, 1.0]);
        } else {
            for i in 0..(points.len() - 1) {
                let dt = (params[i + 1] - params[i]).max(1e-6);
                let p0 = points[i];
                let p1 = points[i + 1];
                let d0 = tangents[i];
                let d1 = tangents[i + 1];
                let b1 = p0 + d0 * (dt / 3.0);
                let b2 = p1 - d1 * (dt / 3.0);
                if i == 0 {
                    control_points.push(b1);
                    control_points.push(b2);
                    control_points.push(p1);
                } else {
                    control_points.push(b1);
                    control_points.push(b2);
                    control_points.push(p1);
                }
                if i < points.len() - 2 {
                    let u = params[i + 1];
                    knots.extend_from_slice(&[u, u, u]);
                }
            }
            knots.extend_from_slice(&[1.0, 1.0, 1.0, 1.0]);
        }

        let knot_vector = knot_vector_from_flattened(&knots)?;
        BsplineCurve::new(control_points, None, knot_vector, 3, false)
    }
}

/// 使用高斯消元法求解线性方程组 A * X = B
/// 其中 A 是 n x n 矩阵，B 是 n 个点的向量，X 是 n 个控制点
fn solve_linear_system(a: &[Vec<f64>], b: &[Point3]) -> Result<Vec<Point3>, BsplineError> {
    let n = a.len();
    if n == 0 || a[0].len() != n {
        return Err(BsplineError::InterpolationFailed(
            "matrix dimensions mismatch".to_string(),
        ));
    }

    // 复制矩阵和右端项
    let mut matrix = a.to_vec();
    let mut rhs = b.to_vec();

    // 前向消元
    for i in 0..n {
        // 寻找主元（列主元）
        let mut max_row = i;
        let mut max_val = matrix[i][i].abs();
        for k in (i + 1)..n {
            if matrix[k][i].abs() > max_val {
                max_val = matrix[k][i].abs();
                max_row = k;
            }
        }

        if max_val < EPS {
            return Err(BsplineError::InterpolationFailed(
                "singular matrix or near-singular matrix".to_string(),
            ));
        }

        // 交换行
        if max_row != i {
            matrix.swap(i, max_row);
            rhs.swap(i, max_row);
        }

        // 消元
        let pivot = matrix[i][i];
        let rhs_i = rhs[i];
        for k in (i + 1)..n {
            let factor = matrix[k][i] / pivot;
            for j in i..n {
                matrix[k][j] -= factor * matrix[i][j];
            }
            rhs[k] -= rhs_i * factor;
        }
    }

    // 回代
    let mut x = vec![Point3::ZERO; n];
    for i in (0..n).rev() {
        let mut sum = rhs[i];
        for j in (i + 1)..n {
            sum -= x[j] * matrix[i][j];
        }
        if matrix[i][i].abs() < EPS {
            return Err(BsplineError::InterpolationFailed(
                "zero pivot during back substitution".to_string(),
            ));
        }
        x[i] = sum / matrix[i][i];
    }

    Ok(x)
}

impl ParametricCurve3D for BsplineCurve {
    fn degree(&self) -> usize {
        self.degree
    }

    fn domain(&self) -> ParameterRange {
        self.domain
    }

    fn evaluate(&self, parameter: f64) -> Point3 {
        let range = self.domain;
        if !self.periodic {
            if parameter <= range.min {
                return self.control_points[0];
            }
            if parameter >= range.max {
                return *self.control_points.last().unwrap();
            }
        }
        let knots = self.flattened_knots();
        let u = self.adjust_parameter(parameter);
        let span = self.find_span(u, &knots);
        let basis = self.basis_functions(span, u, self.degree, &knots);
        if let Some(weights) = &self.weights {
            let mut numerator = Point3::ZERO;
            let mut denom = 0.0;
            for (j, n) in basis.iter().enumerate() {
                let idx = span - self.degree + j;
                let coeff = *n * weights[idx];
                numerator += self.control_points[idx] * coeff;
                denom += coeff;
            }
            if denom.abs() <= EPS {
                self.control_points[span - self.degree]
            } else {
                numerator / denom
            }
        } else {
            let mut point = Point3::ZERO;
            for (j, n) in basis.iter().enumerate() {
                let idx = span - self.degree + j;
                point += self.control_points[idx] * *n;
            }
            point
        }
    }

    fn derivative(&self, parameter: f64, order: usize) -> Vector3 {
        if order == 0 {
            return Vector3::ZERO;
        }
        if self.degree < order {
            return Vector3::ZERO;
        }

        let u = self.adjust_parameter(parameter);

        let knots = self.flattened_knots();
        if let Some(weights) = &self.weights {
            let weighted_points: Vec<Point3> = self
                .control_points
                .iter()
                .zip(weights.iter())
                .map(|(p, &w)| *p * w)
                .collect();
            let (vec_nets, vec_knots) =
                derivative_control_nets_vec3(&weighted_points, &knots, self.degree, order);
            let (w_nets, w_knots) =
                derivative_control_nets_scalar(weights, &knots, self.degree, order);

            let mut vec_derivs = Vec::with_capacity(order + 1);
            let mut w_derivs = Vec::with_capacity(order + 1);
            for k in 0..=order {
                let degree_k = self.degree - k;
                vec_derivs.push(evaluate_bspline_vec3(
                    &vec_nets[k],
                    &vec_knots[k],
                    degree_k,
                    u,
                ));
                w_derivs.push(evaluate_bspline_scalar(
                    &w_nets[k],
                    &w_knots[k],
                    degree_k,
                    u,
                ));
            }

            let w0 = w_derivs[0];
            if w0.abs() <= EPS {
                return Vector3::ZERO;
            }
            let mut rational_derivs = vec![Vector3::ZERO; order + 1];
            rational_derivs[0] = vec_derivs[0] / w0;
            for k in 1..=order {
                let mut numerator = vec_derivs[k];
                for i in 1..=k {
                    let coeff = binomial(k, i) as f64;
                    numerator -= rational_derivs[k - i] * (coeff * w_derivs[i]);
                }
                rational_derivs[k] = numerator / w0;
            }
            rational_derivs[order]
        } else {
            let (nets, knot_levels) =
                derivative_control_nets_vec3(&self.control_points, &knots, self.degree, order);
            let degree_k = self.degree - order;
            evaluate_bspline_vec3(&nets[order], &knot_levels[order], degree_k, u)
        }
    }

    fn is_periodic(&self) -> bool {
        self.periodic
    }

    fn clone_box(&self) -> Box<dyn ParametricCurve3D> {
        Box::new(self.clone())
    }
}

/// B-Spline 曲面描述。
#[derive(Debug, Clone)]
pub struct BsplineSurface {
    control_net: Vec<Point3>,
    u_count: usize,
    v_count: usize,
    weights: Option<Vec<f64>>,
    u_knots: KnotVector,
    v_knots: KnotVector,
    u_degree: usize,
    v_degree: usize,
    periodic_u: bool,
    periodic_v: bool,
}

impl BsplineSurface {
    /// 构造 B-Spline 曲面。
    pub fn new(
        control_net: Vec<Point3>,
        u_count: usize,
        v_count: usize,
        weights: Option<Vec<f64>>,
        u_knots: KnotVector,
        v_knots: KnotVector,
        u_degree: usize,
        v_degree: usize,
        periodic_u: bool,
        periodic_v: bool,
    ) -> Result<Self, BsplineError> {
        if u_count == 0 || v_count == 0 || control_net.len() != u_count * v_count {
            return Err(BsplineError::InvalidControlNet);
        }
        if u_degree == 0 || v_degree == 0 || u_count <= u_degree || v_count <= v_degree {
            return Err(BsplineError::InvalidDegree);
        }
        if let Some(ref w) = weights {
            if w.len() != control_net.len() {
                return Err(BsplineError::InvalidWeightLength);
            }
        }
        Ok(Self {
            control_net,
            u_count,
            v_count,
            weights,
            u_knots,
            v_knots,
            u_degree,
            v_degree,
            periodic_u,
            periodic_v,
        })
    }

    /// 控制点个数（`u_count * v_count`）。
    pub fn control_net(&self) -> &[Point3] {
        &self.control_net
    }

    /// 控制网权重。
    pub fn weights(&self) -> Option<&[f64]> {
        self.weights.as_deref()
    }

    /// `u` 方向控制点数量。
    pub fn u_count(&self) -> usize {
        self.u_count
    }

    /// `v` 方向控制点数量。
    pub fn v_count(&self) -> usize {
        self.v_count
    }

    /// `u` 方向 knot。
    pub fn u_knots(&self) -> &KnotVector {
        &self.u_knots
    }

    /// `v` 方向 knot。
    pub fn v_knots(&self) -> &KnotVector {
        &self.v_knots
    }

    /// 基于局部法向偏移控制网，生成新的 B-Spline 曲面。
    ///
    /// 该实现与 C# `NurbsSurface.GetOffsetSurface` 对齐：对每个控制点估算其对应的参数位置，
    /// 计算曲面法向并按指定距离平移控制点，保留权重与 knot 向量。
    pub fn offset(&self, distance: f64) -> Result<Self, BsplineError> {
        if self.control_net.is_empty() || self.u_count <= 1 || self.v_count <= 1 {
            return Err(BsplineError::InvalidControlNet);
        }

        let u_knots = self.flattened_u_knots();
        let v_knots = self.flattened_v_knots();

        if u_knots.len() < 2 || v_knots.len() < 2 {
            return Err(BsplineError::InvalidControlNet);
        }

        let param_from_index = |index: usize, count: usize, knots: &[f64]| -> f64 {
            if knots.is_empty() {
                return 0.0;
            }
            if count <= 1 || knots.len() == 1 {
                return knots[0];
            }
            let span = (knots.len() - 1) as f64;
            let step = span / (count.saturating_sub(1)) as f64;
            let scaled = index as f64 * step;
            let base = scaled.floor() as usize;
            let base_idx = base.min(knots.len() - 1);
            let frac = scaled - base as f64;
            let current = knots[base_idx];
            if base_idx + 1 < knots.len() {
                let next = knots[base_idx + 1];
                current + frac * (next - current)
            } else {
                current
            }
        };

        let mut offset_net = self.control_net.clone();

        for i in 0..self.u_count {
            let u = param_from_index(i, self.u_count, &u_knots);
            for j in 0..self.v_count {
                let v = param_from_index(j, self.v_count, &v_knots);
                let uv = Point2::new(u, v);
                let derivs = self.derivatives(uv);
                let normal = normalize_or_zero(derivs.du.cross(derivs.dv));
                if normal.length_squared() <= EPS {
                    continue;
                }
                let idx = i * self.v_count + j;
                offset_net[idx] = offset_net[idx] + normal * distance;
            }
        }

        Self::new(
            offset_net,
            self.u_count,
            self.v_count,
            self.weights.clone(),
            self.u_knots.clone(),
            self.v_knots.clone(),
            self.u_degree,
            self.v_degree,
            self.periodic_u,
            self.periodic_v,
        )
    }

    /// 通过参数多边形裁剪曲面。
    ///
    /// 当前原型仅在参数多边形完全覆盖曲面域时返回曲面克隆；其他情况返回 `None`，
    /// 表示采样/精准裁剪支持尚未完成（参考 `docs/boolean_mvp.md` 中的设计）。
    pub fn clip_by_polygon(&self, polygon: &[Point2]) -> Result<Option<Self>, BsplineError> {
        if polygon.len() < 3 {
            return Err(BsplineError::InvalidClipPolygon);
        }
        let mut min_u = f64::INFINITY;
        let mut max_u = f64::NEG_INFINITY;
        let mut min_v = f64::INFINITY;
        let mut max_v = f64::NEG_INFINITY;
        for uv in polygon {
            if uv.x.is_nan() || uv.y.is_nan() {
                return Err(BsplineError::ClipNotSupported);
            }
            min_u = min_u.min(uv.x);
            max_u = max_u.max(uv.x);
            min_v = min_v.min(uv.y);
            max_v = max_v.max(uv.y);
        }
        let u_range = self.u_range();
        let v_range = self.v_range();
        let covers_u = min_u <= u_range.min + EPS && max_u >= u_range.max - EPS;
        let covers_v = min_v <= v_range.min + EPS && max_v >= v_range.max - EPS;
        if covers_u && covers_v {
            return Ok(Some(self.clone()));
        }
        Ok(None)
    }

    /// 对控制网施加线性变换与平移。
    pub fn transform(&mut self, rotation: Matrix3, translation: Vector3) {
        for point in &mut self.control_net {
            *point = rotation * *point + translation;
        }
    }

    fn flattened_u_knots(&self) -> Vec<f64> {
        self.u_knots.flattened()
    }

    fn flattened_v_knots(&self) -> Vec<f64> {
        self.v_knots.flattened()
    }

    fn adjust_u(&self, u: f64) -> f64 {
        normalize_parameter(self.u_range(), u, self.periodic_u)
    }

    fn adjust_v(&self, v: f64) -> f64 {
        normalize_parameter(self.v_range(), v, self.periodic_v)
    }
}

impl ParametricSurface for BsplineSurface {
    fn u_degree(&self) -> usize {
        self.u_degree
    }

    fn v_degree(&self) -> usize {
        self.v_degree
    }

    fn u_range(&self) -> ParameterRange {
        self.u_knots.span()
    }

    fn v_range(&self) -> ParameterRange {
        self.v_knots.span()
    }

    fn evaluate(&self, uv: Point2) -> Point3 {
        let u = self.adjust_u(uv.x);
        let v = self.adjust_v(uv.y);
        let u_knots = self.flattened_u_knots();
        let v_knots = self.flattened_v_knots();
        let span_u = find_span_generic(self.u_degree, u, &u_knots, self.u_count);
        let span_v = find_span_generic(self.v_degree, v, &v_knots, self.v_count);
        let basis_u = basis_functions_generic(self.u_degree, span_u, u, &u_knots);
        let basis_v = basis_functions_generic(self.v_degree, span_v, v, &v_knots);
        if let Some(weights) = &self.weights {
            let mut numerator = Point3::ZERO;
            let mut denom = 0.0;
            for (iu, n_u) in basis_u.iter().enumerate() {
                let i = span_u - self.u_degree + iu;
                for (iv, n_v) in basis_v.iter().enumerate() {
                    let j = span_v - self.v_degree + iv;
                    let idx = i * self.v_count + j;
                    let coeff = *n_u * *n_v * weights[idx];
                    numerator += self.control_net[idx] * coeff;
                    denom += coeff;
                }
            }
            if denom.abs() <= EPS {
                self.control_net[span_u * self.v_count + span_v]
            } else {
                numerator / denom
            }
        } else {
            let mut point = Point3::ZERO;
            for (iu, n_u) in basis_u.iter().enumerate() {
                let i = span_u - self.u_degree + iu;
                for (iv, n_v) in basis_v.iter().enumerate() {
                    let j = span_v - self.v_degree + iv;
                    let idx = i * self.v_count + j;
                    point += self.control_net[idx] * (*n_u * *n_v);
                }
            }
            point
        }
    }

    fn normal(&self, uv: Point2) -> Vector3 {
        let derivs = self.derivatives(uv);
        normalize_or_zero(derivs.du.cross(derivs.dv))
    }

    fn derivatives(&self, uv: Point2) -> SurfaceDerivatives {
        let u = self.adjust_u(uv.x);
        let v = self.adjust_v(uv.y);
        let u_knots = self.flattened_u_knots();
        let v_knots = self.flattened_v_knots();
        let span_u = find_span_generic(self.u_degree, u, &u_knots, self.u_count);
        let span_v = find_span_generic(self.v_degree, v, &v_knots, self.v_count);
        let (basis_u, deriv_u) =
            basis_functions_with_derivative_generic(self.u_degree, span_u, u, &u_knots);
        let (basis_v, deriv_v) =
            basis_functions_with_derivative_generic(self.v_degree, span_v, v, &v_knots);

        if let Some(weights) = &self.weights {
            let mut numerator = Point3::ZERO;
            let mut denom = 0.0;
            let mut numerator_du = Vector3::ZERO;
            let mut numerator_dv = Vector3::ZERO;
            let mut denom_du = 0.0;
            let mut denom_dv = 0.0;
            for (iu, n_u) in basis_u.iter().enumerate() {
                let i = span_u - self.u_degree + iu;
                for (iv, n_v) in basis_v.iter().enumerate() {
                    let j = span_v - self.v_degree + iv;
                    let idx = i * self.v_count + j;
                    let weight = weights[idx];
                    let coeff = *n_u * *n_v;
                    let coeff_du = deriv_u[iu] * *n_v;
                    let coeff_dv = *n_u * deriv_v[iv];
                    numerator += self.control_net[idx] * (coeff * weight);
                    denom += coeff * weight;
                    numerator_du += self.control_net[idx] * (coeff_du * weight);
                    numerator_dv += self.control_net[idx] * (coeff_dv * weight);
                    denom_du += coeff_du * weight;
                    denom_dv += coeff_dv * weight;
                }
            }
            if denom.abs() <= EPS {
                SurfaceDerivatives {
                    du: Vector3::ZERO,
                    dv: Vector3::ZERO,
                }
            } else {
                let point = numerator / denom;
                let du = (numerator_du / denom) - point * (denom_du / denom);
                let dv = (numerator_dv / denom) - point * (denom_dv / denom);
                SurfaceDerivatives { du, dv }
            }
        } else {
            let mut du = Vector3::ZERO;
            let mut dv = Vector3::ZERO;
            for (iu, n_u) in basis_u.iter().enumerate() {
                let i = span_u - self.u_degree + iu;
                for (iv, n_v) in basis_v.iter().enumerate() {
                    let j = span_v - self.v_degree + iv;
                    let idx = i * self.v_count + j;
                    let coeff_du = deriv_u[iu] * *n_v;
                    let coeff_dv = *n_u * deriv_v[iv];
                    du += self.control_net[idx] * coeff_du;
                    dv += self.control_net[idx] * coeff_dv;
                }
            }
            SurfaceDerivatives { du, dv }
        }
    }

    fn is_periodic_u(&self) -> bool {
        self.periodic_u
    }

    fn is_periodic_v(&self) -> bool {
        self.periodic_v
    }
}

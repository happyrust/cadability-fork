//! 核心错误类型。

use thiserror::Error;

/// 几何内核通用错误。
#[derive(Debug, Error)]
pub enum KernelError {
    /// 拓扑结构非法。
    #[error("invalid topology: {0}")]
    Topology(&'static str),
    /// 数值计算失败。
    #[error("numerical issue: {0}")]
    Numerical(&'static str),
}

/// 半边拆分错误。
#[derive(Debug, Error)]
pub enum HalfEdgeSplitError {
    /// 半边缺少孪生边。
    #[error("missing twin half-edge {half_edge}")]
    MissingTwin {
        /// 半边索引。
        half_edge: usize,
    },
    /// 指定位置与现有顶点重合。
    #[error("split position duplicates existing vertex")]
    DuplicateVertex,
}

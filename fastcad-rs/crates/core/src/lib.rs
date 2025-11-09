#![deny(missing_docs)]
#![cfg_attr(docsrs, feature(doc_cfg))]

//! FastCAD 核心库。
//!
//! 该 crate 提供布尔运算所需的基础几何、B-Rep 数据结构与容差策略。

pub mod boolean;
pub mod brep;
pub mod error;
pub mod geometry;
pub mod math;
pub mod mesh;
pub mod spatial;
pub mod tolerance;

pub use boolean::{
    boolean_difference, boolean_intersection, boolean_operation, boolean_union,
    face_projection_with_intersections, intersect_face_loops_classified, intersect_faces,
    intersect_faces_detail, intersect_faces_loops, intersect_faces_loops_classified,
    intersect_line_with_face, intersect_planar_faces, BooleanOperation, FaceIntersectionDetail,
    FaceIntersectionLoop,
};
pub use brep::{
    FaceHandle, FaceLoopResult, FaceSurface, HalfEdgeHandle, Shell, Solid, VertexHandle,
};
pub use geometry::arc::Arc;
pub use geometry::bspline::{
    BsplineCurve, BsplineError, BsplineSurface, KnotVector, ParameterRange, ParametricCurve3D,
    ParametricSurface, SurfaceDerivatives,
};
pub use geometry::conical::ConicalSurface;
pub use geometry::cylindrical::CylindricalSurface;
pub use geometry::line::Line;
pub use geometry::plane::PlaneSurface;
pub use geometry::polyline::{Polyline2, Polyline3};
pub use math::{Point2, Point3, Vector2, Vector3};
pub use mesh::{shell_to_trimesh, solid_to_obj, solid_to_trimesh, TriMesh};
pub use spatial::{OctTree, OctTreeInsertable};
pub use tolerance::Tolerance;

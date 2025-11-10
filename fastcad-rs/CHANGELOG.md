# Changelog

All notable changes to the FastCAD Rust project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added
- boolean::collect_face_vertex_loops / minimal_covering_arc / collect_{cylindrical,conical}_face_ranges：根据原始曲面环推导角度区间，驱动 `clip_by_cylindrical_surface` / `clip_by_conical_surface` 仅在必要扇区采样裁剪平面，避免厚壳贴片差集被整圈剃除
- tests/brep_boolean.rs::thickened_cylindrical_difference - 新增实际差集回归，验证厚壳圆柱贴片与轴对齐盒体的布尔差能够保留割面几何与包围盒
- boolean_face.rs::intersect_faces_returns_single_segment - 断言允许并行线段以任意顺序返回，同时输出调试信息，覆盖新的布尔交线顺序
- boolean::collect_plane_face_intersections 现允许与圆柱/圆锥等曲面组合使用，并通过新测试覆盖平面剪裁圆柱/圆锥实体的差集与交集结果，确保 plane-split 流程可在复杂曲面场景下产生稳定输出
- boolean::rebuild_shell_from_splits 现在可以基于交线环重建曲面（圆柱/圆锥）面片，新 helper `create_curved_faces_from_loops` 负责在原曲面上生成新的边界，从而在平面对曲面裁剪时对被裁曲面产生真实的子面
- general_boolean.rs 新增 plane-split union 差 curved fragment 回归测试，比较 plane-split 结果与 polyhedral union_fragments，确保多碎片合并在曲面场景下保持一致
- boolean_union 现在会基于包围盒去重（dedup_solids_by_bbox），避免 plane-split 组合差集/交集时产生重复碎片
- create_plane_faces_from_loops / create_curved_faces_from_loops 现在会对重复的环签名去重，避免 plane-split 在同一平面生成重复碎片
- tests/general_boolean.rs::test_plane_cylinder_intersection_end_to_end - 新增平面×圆柱交线端到端回归，分别检验平行轴线与倾斜面 (椭圆+圆) 场景，并引入 `tests/fixtures/plane_cylinder_intersection.json` 作为期望线段数量基线
- fastcad-viewer - 现在加载 `brep_rotated_boolean.json` 与 `brep_hole_boolean.json`，按面类型着色、通过右上角按钮控制 Fixture 显隐，并提供法向可视化开关
- fastcad-viewer - 渲染 UV 参数线条并在切换 Fixture 时快速聚焦相机，以便更快比对 Rust 与 C# 的布尔结果
- tests/general_boolean.rs::thickened_conical_difference - 新增平面差圆锥回归，验证 `subtract_polyhedral` 在圆锥壳裁剪上的片段计数与基线 `tests/fixtures/conical_shell_difference.json`
- .github/workflows/fastcad-rs.yml - 基于 GitHub Actions 的 nightly CI，执行 `cargo fmt` 与 `cargo test`
- docs/dotnet_integration_contract.md - 定义 Rust ↔ .NET 的 FFI 契约草案
- FastCAD.RustBridge (.NET) - 新增 `IRustKernel`/`RustSolidHandle` 包装，封装 FFI 的版本查询、AABB 构造、布尔运算与点内测试
- tests/CADability.Tests/FastCadBRepTests.cs - 新增跨语言参数几何基线测试，覆盖直线/圆弧/圆柱/圆锥
- crates/ffi（fastcad-ffi）- 暴露 C ABI（布尔运算、点内测试、AABB 构造、OBJ/三角网格导出与 JSON/OBJ 导入，OBJ 支持多边形自动扇形三角化）并提供句柄生命周期管理
- crates/ffi OBJ 导入现在解析贴图坐标与法线索引，并校验负索引/越界场景
- crates/ffi 单元测试覆盖 OBJ 导入时的纹理/法线索引解析与越界校验，确保跨语言调用的输入安全
- crates/core/benches/mesh_io.rs - Criterion 基准覆盖 `solid_to_obj` / `solid_to_trimesh`
- Shell::as_axis_aligned_box() - 检测轴对齐盒体的方法
- Shell::face_loops_indices() - 面拓扑分析，返回面的轮廓与孔洞
- face_normal() - 辅助函数用于计算面的法向量
- intersect_solids() - 通用实体交集运算
- FaceLoopResult 类型导出到公共 API
- boolean::intersect_plane_cylinder 单元测试，覆盖平行与垂直平面的交线场景，确保圆柱裁剪结果一致性
- BsplineCurve::split() - 支持按参数拆分 B-Spline/NURBS 曲线，并保持控制点与权重连续
- BsplineCurve::reversed() - 支持生成参数方向相反的曲线副本，保持 knot 区间与权重一致
- BsplineCurve::trim() - 支持按参数区间裁剪曲线，复用结插入与拆分逻辑保持精确参数域
- BsplineCurve::transform() - 支持对曲线控制点施加旋转与平移，兼容 NURBS 权重
- BsplineCurve::interpolate_points() 现支持闭合曲线插值
- BsplineCurve::point_and_derivative() - 同步返回曲线点与一阶导数向量
- BsplineCurve::interpolate_with_tangents() - 基于点与切向量的三次 Hermite 插值
- BsplineCurve::derivative() - 支持计算至二阶导数，兼容 NURBS 曲线
- BsplineCurve::planar_offset() - 在指定平面内生成偏移曲线
- BsplineCurve::planar_offset() 现在也支持周期曲线，通过沿法向偏移控制点并复用原始 knot/periodic 属性保持闭合
- BsplineCurve::interpolate_points() 现能为闭合点集生成周期曲线（`closed=true`），返回的曲线在参数域两端值及导数一致
- BsplineCurve::derivative() 可计算任意阶导数（包括高于二阶），同时保持有理曲线和周期曲线的鲁棒性
- BsplineSurface::evaluate()/derivatives() 完全支持 `periodic_u`/`periodic_v` 的 wrap 行为，新增多方向边界回归测试确保点/导数在任意周期参数上保持一致
- BsplineSurface::clip_by_polygon() - 原型裁剪接口，先在参数域全覆盖时返回原曲面，后续扩展到基于参数环的局部采样/牛顿求交（设计记录在 `docs/boolean_mvp.md` 第 6 节）
- FaceProjection::from_face 现在兼容 B-Spline 表面，借助参数化投影获取 UV 环（`project_loop_parametric`）供裁剪/面拆分重用
- CylindricalSurface::offset() - 基于半径调整的圆柱偏移曲面
- ConicalSurface::offset() - 依据法向偏移的圆锥曲面
- nurbs_editing.rs 中新增拆分、裁剪、变换、闭合插值与导数场景测试，覆盖无权重与有权重曲线
- boolean_difference / subtract_polyhedral 现支持圆柱与圆锥曲面的裁剪（扇形平面近似），未支持的 B-Spline 曲面会返回明确拓扑错误
- geometry::bspline 增加周期参数归一与 wrap 实现，使周期曲线/曲面在 `[min,max]` 外的 evaluate/derivative 自动闭环，并通过新测试验证边界一致性

### Changed
- boolean_face 交线测试允许对调端点顺序，减少因排序策略变动导致的误报
- 清理 fastcad-core 中未使用变量与导入，确保 `cargo test` 无警告
- fastcad-core 布尔运算封装支持 FFI 循环复用，配合句柄池合并多壳体结果
- 重构 intersect_axis_aligned_box_bounds() 为共享工具函数
- 改进代码格式和结构
- 扩展布尔运算测试覆盖率
- boolean::build_face_loops_from_segments 现在根据 segments 生成闭合的 `FaceIntersectionLoop`、合并近邻点，并作为 plane-split 的 fallback，确保 `FaceSplitRecord` 始终提供真实闭合环，行为与 C# `splitEdges/combineVertices` 保持一致
- boolean::collect_plane_face_intersections / boolean::intersect_faces_detail 现在会根据面类型（平面/圆柱/圆锥/样条）选择专用容差（`Tolerance::for_surface_kind`）并过滤掉与已有边重复的环，保证 plane-split 操作在多类型曲面上保持一致性
- boolean::collect_plane_face_intersections 现在会在记录中去重重复交线对并过滤与当前面已有边相同的环，同时 `boolean_operation` 在切分前调用 `Shell::validate()`（`ShellValidationReport` + 单测）作为拓扑门槛，避免 plane-split 重建重复边

### Fixed
- 优化差集结果的体素合并策略
- 修复轴对齐盒体点内测试，保证 `Solid::contains_point` 在简单体上返回正确结果

### Documentation
- 新增根目录 `ARCHITECTURE.md`，总结 .NET 与 Rust 双栈架构，并在 `docs/` 中补充布尔算法 MVP、移植对照表与流程图文档，便于后续重构追踪
- 新增 `docs/ffi_usage.md`，说明 FFI 状态码、缓冲释放策略与示例调用
- 更新 `docs/boolean_mvp.md`，首次记录 B-Spline 曲面裁剪策略（参数环、采样 vs 精确、`BsplineSurface::clip_by_polygon` 原型）

## [0.1.0] - 2025-02-14

### Added
- 建立 `fastcad-core` 工作空间，迁入 CAD 算法与 B-Rep 结构
- 实现基础数学类型：Point3, Vector3, Point2, Vector2, Matrix3, Quaternion
- 实现 B-Rep 拓扑结构：Shell, Solid, Vertex, HalfEdge, Edge, Face
- 实现 PlaneSurface（平面曲面）及完整的坐标变换
- 实现 Polyline2/Polyline3（2D/3D 折线）及最近点查询
- 实现轴对齐盒体布尔运算：交集、并集、差集
- 实现半边拆分操作（split_half_edge）
- 添加容差管理系统（Tolerance）
- 添加错误处理体系（KernelError, HalfEdgeSplitError）
- 生成 `tests/fixtures/brep_solids.json` 基线测试文件
- 添加与 CADability MSTest 的跨语言对比测试
- 完整的单元测试覆盖（cargo test 全部通过）

### Documentation
- 添加中文 docstring 注释
- 添加 CHANGELOG.md
- 添加 README（待完善）

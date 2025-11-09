# Rust 移植对照表

本文记录 CADability C# 几何内核在 `fastcad-rs` 中的移植进度与对应关系，方便后续补全数据结构与算法。

## 数据结构映射
| C# 类型 | 位置 | Rust 对应 | 说明 |
| --- | --- | --- | --- |
| `GeoPoint` | `CADability/GeoPoint.cs` | `math::Point3` (`glam::DVec3`) | 采用 glam 双精度向量，所有点坐标均使用列向量语义。 |
| `GeoVector` | `CADability/GeoPoint.cs` | `math::Vector3` | 与 `Point3` 共用底层，实现 `normalize_or_zero`、向量运算。 |
| `BoundingCube` | `CADability/BoundingCube.cs` | `math::BoundingBox` | 已拆分为独立模块，提供 `empty`/`from_points`/`include_point`/`intersects` 等 API，对应 C# `MinMax/Contains`. |
| `BoundingRect` | `CADability/BoundingRect.cs` | `math::BoundingRect` | 新增 2D 包围矩形类型，覆盖 `MinMax`、`contains_point`、`intersects` 等操作。 |
| `PlaneSurface` | `CADability/PlaneSurface.cs` | `geometry::plane::PlaneSurface` | 已实现坐标变换、投影、法向获取，并新增 `transform` 与 `intersection_line`。 |
| `Face`/`Shell`/`Solid` | `CADability/GeoObject` | `brep::Face/Shell/Solid` | 半边结构保持与 C# 相同的拓扑关系，提供 `split_half_edge(_multi)` 与包围盒计算。 |
| `FaceLoop`/`FaceEnumerator` | `CADability/Modeler/Face.cs` | `boolean::FaceProjection`/`FaceLoop2D` | 支持面轮廓映射到 UV 平面、孔洞识别与三维回放，供布尔裁剪重建使用。 |
| `Line` | `CADability/Line.cs` | `geometry::line::Line` | 实现 `ParametricCurve3D` trait，支持起点-终点定义、求值与导数。 |
| `Arc` | `CADability/Ellipse.cs` | `geometry::arc::Arc` | 实现 `ParametricCurve3D` trait，支持平面、中心、半径、角度范围。 |
| `CylindricalSurface` | `CADability/CylindricalSurface.cs` | `geometry::cylindrical::CylindricalSurface` | 实现 `ParametricSurface` trait，支持基础平面、半径、轴线方向，u 方向周期。 |
| `ConicalSurface` | `CADability/ConicalSurface.cs` | `geometry::conical::ConicalSurface` | 实现 `ParametricSurface` trait，支持顶点、轴线方向、半角，u 方向周期。 |
| `OctTree` | `CADability/OctTree.cs` | `spatial::octree::OctTree` | 八叉树空间索引，支持对象插入与空间查询，用于快速碰撞检测。

## 核心算法与模块
- **轴对齐布尔**：`boolean.rs` 中的 `union_axis_aligned / subtract_axis_aligned / intersect_axis_aligned` 对应 C# `BooleanOperation` 的体素化流程，用于快速验证。
- **旋转盒体裁剪**：测试 `brep_rotated_boolean.rs` 利用 `Polyhedron` 裁剪模拟 C# `BRepIntersection` 的平面求交步骤，并生成 `brep_rotated_boolean.json` 基线。
- **平面面片交线**：`boolean::intersect_planar_faces` 对应 `BooleanOperation.AddFaceFaceIntersection` 中的平面求交，提供 UV 裁剪并返回 3D 线段结果，当前支持无孔平面。
- **平面与参数曲面交线**：`boolean::intersect_planar_faces` 已扩展支持平面与圆柱的交线计算（平行轴线：两条直线；不平行轴线：椭圆/圆），以及平面与圆锥的交线计算（通过顶点：两条直线；不通过顶点：椭圆/抛物线/双曲线，使用采样方法）。
- **面投影与环重建**：`boolean::FaceProjection` 与 `build_loops_from_segments` 对应 `BooleanOperation.ProjectBoundingLoops`/`LoopFromSegments`，完成面 UV 映射、孔洞取向调整与线段重组，Rust/C# 可共享基线。已扩展支持圆柱和圆锥面的UV投影。
- **通用布尔运算**：`boolean::boolean_operation` 提供统一的并/交/差 API，使用多面体裁剪方法，当前支持平面面的裁剪，参数曲面裁剪待完善。
- **参数化曲线**：`geometry::line::Line`、`geometry::arc::Arc` 实现 `ParametricCurve3D` trait，支持求值、导数计算。
- **参数化曲面**：`geometry::cylindrical::CylindricalSurface`、`geometry::conical::ConicalSurface` 实现 `ParametricSurface` trait，支持求值、法向、导数。
- **B-Rep 参数绑定**：`brep::Edge` 支持可选参数化曲线引用，`brep::FaceSurface` 支持圆柱和圆锥曲面类型。
- **三角化与 OBJ 导出**：`mesh::shell_to_trimesh`/`solid_to_trimesh` 提供通用三角网格生成，`solid_to_obj` 输出标准 OBJ，可供基线与可视化共享。

## 测试与跨语言基线
- Rust 端：`brep_boolean.rs`、`brep_transforms.rs`、`brep_rotated_boolean.rs`、`brep_hole_boolean.rs`、`boolean_face.rs`、`parametric_geometry.rs`、`general_boolean.rs`、`tolerance_tests.rs`、`point_in_solid.rs`、`export_obj.rs`；其中 `general_boolean.rs` 验证通用布尔运算API（并/交/差）的正确性，`tolerance_tests.rs` 验证容差判定方法的正确性，`point_in_solid.rs` 验证点内测试功能，`export_obj.rs` 校验 OBJ 导出结果，可通过 `cargo test --test export_obj` 单独运行。新增 `planar_shell_thicken_rectangular_plate`、`planar_shell_thicken_symmetric`、`thickened_plate_with_cutouts_matches_fixture`、`cylindrical_patch_thicken_matches_fixture`、`conical_patch_thicken_matches_fixture` 等测试，覆盖平面/圆柱/圆锥壳体增厚流程，并将结果写入 `tests/fixtures/thickened_plate.json`、`cylindrical_patch_thicken.json`、`conical_patch_thicken.json`。
- FFI 端：`fastcad-ffi` 单元测试覆盖 OBJ 导入时的纹理坐标与法线索引解析，以及负/越界索引的输入校验，保证 C ABI 使用安全。
- C# 端：`FastCadBRepTests` 中新增 `BrepTransforms_MatchFixture`、`BrepRotatedIntersection_MatchesFixture`、`BrepHoleDifference_MatchesFixture` 与 `ParametricGeometry_MatchesFixture`（待实现），覆盖平移、旋转、孔洞差集与参数化几何基线。
- 共享基线：`tests/fixtures/brep_solids.json`、`brep_transforms.json`、`brep_rotated_boolean.json`、`brep_hole_boolean.json`、`parametric_geometry.json`、`axis_box.obj`（OBJ 样例）。
 
## 子树仓库同步流程（fastcad-only）

当需要将本仓库中 `fastcad-rs/` 子目录的最新改动同步到独立仓库 `happyrust/fastcad-rs` 时，推荐使用 `git subtree split` 生成仅包含该目录历史的分支 `fastcad-only`，再推送到目标仓库。这样可以避免与 C# 代码历史发生冲突，保持 Rust 子树的独立演进。

快速步骤
- 本地一次性设置远端：`git remote add fastcad https://github.com/happyrust/fastcad-rs`
- 从 `master` 生成并推送：
  - `git checkout master && git pull`
  - `git branch -D fastcad-only; git subtree split --prefix=fastcad-rs -b fastcad-only`
  - 安全推送到新分支：`git push fastcad fastcad-only:fastcad-only`
  - 在 GitHub 发起 PR：`https://github.com/happyrust/fastcad-rs/pull/new/fastcad-only`

一键脚本
- 运行 `bash scripts/sync-fastcad-only.sh` 即可完成上述步骤（默认远端名 `fastcad`）。

强制覆盖（谨慎）
- 如需将目标仓库的 `master` 历史替换为 `fastcad-only`（会重写历史）：
  - `git push --force fastcad fastcad-only:master`
  - 建议先确认团队共识与备份。

## 待移植/规划
- 体素裁剪向 B-Rep 正式模块迁移，并补充差集基线。
- 更多 C# 辅助类（如 `OctTree`, `BoundingRect`）需要对应 Rust 实现，以支撑完整布尔管线。

后续更新应在此文档追加条目，保持 C# 与 Rust 功能映射的可追踪性。***
## 移植迭代计划（2024 Q3 更新）

| 阶段 | 目标 | 关键交付物 |
| --- | --- | --- |
| 阶段 1（✅ 已完成） | 奠定核心架构 | `fastcad-core` 半边拓扑、轴对齐布尔原型、跨语言基线框架 |
| 阶段 2（✅ 已完成） | 参数化几何接入 | 曲线/曲面族接口、B-Rep 参数绑定、几何/拓扑单测与 JSON 基线 |
| 阶段 3（✅ 已完成） | 通用布尔 MVP | 面对面交线、拓扑拆分、并/交/差全流程、Rust/C# 双端验证 |
| 阶段 4（✅ 已完成） | 精度与性能 | 容差策略统一、空间索引、体内测试、性能基准 |
| 阶段 5（🔄 进行中） | 高级建模与可视化 | NURBS 编辑、偏移/厚壳等操作、Bevy 调试工具增强 |

### 阶段 2：参数化几何接入（✅ 已完成）
1. **曲线/曲面族**：✅ 已实现 `Line`、`Arc`、`CylindricalSurface`、`ConicalSurface`，均实现 `ParametricCurve3D`/`ParametricSurface` trait，支持求值、法向与导数接口。
2. **拓扑绑定**：✅ 已为 `Edge` 添加可选参数化曲线引用（`Option<Box<dyn ParametricCurve3D>>`），为 `FaceSurface` 添加 `Cylindrical` 和 `Conical` 变体。
3. **基线同步**：✅ 已新增 Rust 集成测试 `parametric_geometry.rs`，创建 `tests/fixtures/parametric_geometry.json` 基线，C# 端已添加 `ParametricGeometry_MatchesFixture` 测试方法框架。

### 阶段 3：通用布尔 MVP（✅ 已完成）
1. **交线生成**：✅ 已扩展 `intersect_planar_faces` 支持平面与圆柱的交线计算（平行轴线：两条直线；不平行轴线：椭圆/圆）。✅ 已实现平面与圆锥的交线计算（通过顶点：两条直线；不通过顶点：椭圆/抛物线/双曲线，使用采样方法）。
2. **半边拆分与裁剪**：✅ 已扩展 `FaceProjection` 支持圆柱和圆锥面的UV投影（`project_point_to_cylinder`、`project_point_to_cone`）。环分类功能（`classify_uv_loops`）已存在。✅ 已实现通用布尔运算API（`boolean_operation`、`boolean_union`、`boolean_intersection`、`boolean_difference`），当前支持平面面的裁剪。
   - ✅ 差集流程新增圆柱/圆锥曲面裁剪近似，未支持的 B-Spline 曲面会返回清晰错误并避免运行时 panic。
3. **验证矩阵**：✅ 已创建 `general_boolean.rs` 测试文件，包含并/交/差运算的测试用例，验证通用布尔运算API的正确性。

### 阶段 4：精度与性能（✅ 已完成）
1. **容差策略**：✅ 已扩展 `Tolerance` 模块，添加 `is_equal_points`、`same_direction`、`is_perpendicular`、`is_point_on_plane`、`is_collinear` 等判定方法，对应 C# `Precision` 类的核心功能。已创建 `tolerance_tests.rs` 测试文件。
2. **空间索引与点测**：✅ 已实现 `OctTree` 空间索引结构（`spatial::octree`），支持对象插入、空间查询，可用于快速面对碰撞检测。✅ 已实现点内测试（`Solid::contains_point`、`Shell::contains_point`），使用简化的射线投射算法判断点是否在实体内部。已创建 `point_in_solid.rs` 测试文件。
3. **性能/压力测试**：✅ 已建立 `cargo criterion` 基准测试框架，包含布尔运算性能基准（`benches/boolean_operations.rs`）和空间索引性能基准（`benches/spatial_index.rs`），可监控布尔流程耗时与内存使用。

### 阶段 5：高级建模与可视化（🔄 进行中）
1. **高级几何**：
   - ✅ 已实现 NURBS 结插入功能（`BsplineCurve::insert_knot`），支持在指定参数处插入结，增加控制点数量但不改变曲线形状。
   - ✅ 已实现 B-spline 曲线插值功能（`BsplineCurve::interpolate_points`），支持从点集生成插值曲线，使用弦长或均匀参数化，并通过全局插值算法求解控制点。
   - ✅ 已实现曲线细分（`BsplineCurve::split`），可在指定参数将曲线拆分为左右两段并保留共享控制点/权重。
   - ✅ 已实现曲线反向与裁剪（`BsplineCurve::reversed`/`BsplineCurve::trim`），支持保留指定参数区间并在需要时自动翻转方向，同时维持原始参数域。
   - ✅ 已实现曲线仿射变换（`BsplineCurve::transform`），可对控制点应用旋转和平移，兼容 NURBS 权重。
   - ✅ 已实现闭合插值（`BsplineCurve::interpolate_points(_, true, _)`），允许从封闭点集生成光滑闭合曲线。
   - ✅ 已实现点与切向量查询（`BsplineCurve::point_and_derivative`），便于与 C# `PointDirAtParam` 接口对齐。
   - ✅ 已实现 Hermite 插值（`BsplineCurve::interpolate_with_tangents`），支持在指定点集及切向量约束下生成三次曲线。
   - ✅ 已实现曲线/曲面偏移基础能力：`BsplineCurve::planar_offset` 支持在给定平面内生成偏移曲线，`CylindricalSurface::offset` 与 `ConicalSurface::offset` 可按法向生成旋转曲面偏移，新增 `BsplineSurface::offset` 通过局部法向平移控制网来对齐 C# Nurbs 偏移实现。
   - ✅ 完成壳体增厚：`Shell::thicken_planar` 与通用 `Shell::thicken` 基于偏移壳体映射与边界桥接生成闭合实体，覆盖平面增厚、开槽回归用例（`tests/fixtures/thickened_plate.json`）及与平面实现的对照测试。新增圆柱/圆锥贴片厚壳基线（`cylindrical_patch_thicken.json`、`conical_patch_thicken.json`）确保曲面偏移可回归。
   - ✅ `subtract_polyhedral`/`boolean_difference` 现已支持根据曲面环覆盖角度自适应裁剪圆柱/圆锥曲面，可在厚壳贴片差集中保持有效残留；新增 `thickened_cylindrical_difference` 断言差集非空并验证割面顶点。
   - ⏳ 下一步扩展至 NURBS 面厚壳与混合壳体布尔流程，补充圆锥/混合壳差集基线，并减少生成多边形的冗余顶点。
- 2. **可视化增强**：待在 Bevy Viewer 中加载样条面、显示法向/拓扑调试视图，支持交互式对比 C# 结果。

#### 阶段 5 近期优先事项
1. **曲面偏移与壳化补完**：`BsplineSurface::offset` ✅、`Shell::thicken_planar`/`Shell::thicken` ✅（平面增厚与通用 API 单测就绪），下一步扩展厚壳逻辑至圆柱/圆锥/NURBS 面并串联差集后壳体增厚流程。
2. **布尔高阶基准**：扩展 `tests/fixtures`，覆盖圆柱/圆锥混合布尔与多孔模型，形成 Stage 3→5 的回归集。
   - ✅ 新增圆柱/圆锥壳体厚化构造，并通过 `thickened_cylindrical_difference` 验证曲面差集可生成有效多面体。
   - 🔜 追加圆锥差集与 NURBS 壳差集基线，验证角度裁剪策略在更多曲率组合下的稳定性。
3. **Bevy 调试升级**：
   - 在 `fastcad-rs/crates/viewer` 中加载 `brep_rotated_boolean.json`、`brep_hole_boolean.json` 基线，允许按名称着色与显隐切换。
   - 增加法向向量与 UV 网格渲染选项，辅助比对参数曲面。
4. **FFI 集成触发点**：随着 Rust 布尔与偏移能力完善，将 `FastCAD.RustBridge` 接入 CADability `Solid` 操作链，首批覆盖并/交/差与点内测试。
5. **B-Spline 曲面布尔支撑**：设计 B-Spline 面的裁剪管线（采样或精确求交），为 Stage 3/5 的高阶实体运算做准备；同步评估将角度裁剪策略扩展到可参数化环集合的可能性。

### 调试与导出提示
- 运行 `cargo run -p fastcad-core --example export_box_obj -- output.obj` 可快速生成测试盒体的 OBJ 文件，默认输出到当前目录。
- OBJ 导出底层复用了 `mesh::TriMesh` 的三角化结果，与 Bevy Viewer 调试视图共享数据来源，如需比较 C# 结果可直接导入同一 OBJ。

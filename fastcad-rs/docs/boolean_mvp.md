# Boolean MVP 迁移计划

本文根据 C# 版 `CADability/BooleanOperation.cs`、`CADability/BRepOperation.cs` 等实现梳理出首个 Rust 布尔运算最小产品（MVP）所需的拓扑与几何能力，并明确后续迭代步骤。

## 1. C# 实现要点

- **面对面碰撞检测**：使用 OctTree 搜索两壳体间相交的面对；先剔除同面几何（重叠）或取向一致的冗余对，再计算真实交线。
- **交线生成与端点管理**：每个面在自身参数域（u/v）内维护交线；新顶点写入 OctTree，避免重复创建，并为后续拆边提供索引。
- **拆分与裁剪**：交线端点插入原始边，形成新的 “面 2D 图”；通过图遍历找出闭合环，区分外轮廓与洞，再据此裁剪面片。
- **结果聚合**：以裁剪后的面片为种子，不断连接未用面，保证输出壳体边界封闭。操作类型（并集 / 交集 / 差集）通过半边取向来决定最终保留面。

## 2. Rust MVP 需求

| 能力 | 说明 |
| --- | --- |
| B-Rep 数据模型 | 已有 `Vertex/Edge/HalfEdge/Face/Shell/Solid`，MVP 需补充面参数域（Plane/NURBS）接口、半边互查工具。 |
| Octree / 空间索引 | 需要基础 AABB 接口：插入面、查询潜在相交对（可先实现简化的 AABB 碰撞，后续替换为 Octree）。 |
| 面参数域运算 | 对平面曲面先行支持：坐标变换（global ↔ local）、法向计算、面内曲线表示。 |
| 边拆分 | 半边需支持插入新顶点并生成子边，保持双向链接和回路完整性。 |
| 图遍历 | 根据面 2D 图找闭合环。首版可直接在 `Vec<Polyline>` 上执行，有待抽象。 |
| 结果分类 | 并集/交集判定可通过体内点测试（点 → 另一壳体 `contains`），MVP 可限定盒体测试。 |

## 3. MVP 边界条件

- 曲面类型：仅支持 `PlaneSurface`，禁止 NURBS/周期面。
- 输入壳体：限定为**封闭多面盒体**（顶点无共面冗余）。
- 容差策略：沿用 `Tolerance::default()`，针对浮点比较开放 `1e-9`。
- 布尔类型：优先实现 `Union`、`Intersection`，差集等下一阶段扩展。

## 4. 迭代路线

1. **数据结构补强**  
   - `fastcad-core::brep` 中新增回路迭代器、半边拆分 API、面局部（u/v）参数存取。  
   - 引入轻量级 AABB 盒和 `Grid` / `Octree` 框架（先实现分层网格）。
2. **工具函数落地**  
   - 点在壳体内测试（平面三角剖分或射线计数）。  
   - 面-平面、面-线段等辅助求交函数，先针对平面面片实现。
3. **布尔流程实现**  
   - 生成潜在面对列表 → 计算交线 → 拆分边 → 裁剪面 → 筛选输出面。  
   - 输出 `Solid` 新壳体，并复用现有 `validate()` 校验。
4. **测试与基线**  
   - 新增 Rust/C# 双端测试：立方体并集、交集（含相切、完全包含场景）。  
   - 在 `tests/fixtures/brep_solids.json` 中扩充布尔结果基线，C# 侧使用相同数据验证。

## 5. 近期工作项（优先级）

1. 为 `fastcad-core` 添加 `brep::HalfEdge::split_at`、`Face::localize_point` 等低层 API。  
2. 实现平面面片求交与半边拆分逻辑，并构建最小端到端（盒体交集）流程。  
3. 编写 `cargo test` 单元 + `dotnet` 基线测试，确保数值一致。  
4. 迭代引入 Octree/更丰富曲面支撑，为差集、复杂体做准备。

## 6. B-Spline 曲面裁剪策略（阶段 2.3）

当前布尔路径已经能处理平面/圆柱/圆锥面，下一步需将 B-Spline 曲面也纳入裁剪管线。设计思路如下：

1. **参数域环集合**  
   - `FaceIntersectionDetail` 提供 3D 交线段；结合 `FaceProjection` 将交线投影到面局部 UV 域，得到参数化环集合（`FaceLoop2D`/`FaceIntersectionLoop`）。  
   - 对于 B-Spline 面，这些环可视为裁剪多边形（或多个环/孔）的参数路径。
   - `FaceProjection::from_face` 已拓展到 B-Spline 曲面（借助 `project_loop_parametric`），可直接为裁剪流程提供参数多边形。

2. **裁剪策略：采样 vs 精确**  
   - **采样**：在 UV 域上按分辨率采样点、判断是否位于多边形内部（使用 `point_in_polygon_2d`），有效构建网格化顶点并重构面片，可快速恢复拓扑。  
   - **精确**：利用 B-Spline 曲面库（`BsplineSurface::evaluate` + `derivatives`）配合 Newton/拟牛顿求解的 UV 交点，直接沿交线重构补片，适用于高精度场景。  
   - 初期优先使用采样，并在 `BsplineSurface::clip_by_polygon` 原型中验证边界判定；后期再切换到精确求解（Newton + 参数箭头，处理交线重建和闭合环）。

3. **角度裁剪扩展**  
   - `collect_cylindrical_face_ranges` 已基于角度区间限制裁剪采样，现在计划将角度裁剪策略抽象为“参数环”接口，为 B-Spline 参数域（UV）提供一致的输入表示。  
   - 后续可将这些参数环 feed 给 `BsplineSurface::clip_by_polygon`，并在 `clip_by_cylindrical_surface`/`clip_by_conical_surface` 复用相同投影/环分类 pipeline。

4. **接口原型**  
   - `BsplineSurface::clip_by_polygon(&[Point2])` 当前在 `geometry/bspline.rs` 中提供原型：基础实现先检验 polygon 是否覆盖整个参数域并返回克隆，方便在裁剪流程中插桩。  
   - 未来版本会返回被裁剪的多个 `BsplineSurface`，或改写为 `ClipResult`（包含参数环 + 采样网格）。  
   - 此接口为 Stage 2.3 环节的入口，后续可添加 `clip_by_loop` 变种、支持带洞多边形与孔洞环的拓扑分类。

5. **测试与基线**  
   - 基于 `tests/fixtures` 记录 B-Spline 面裁剪之后的网格或基线（例如 `brep_rotated_boolean.json` 已包含面拓扑信息）。  
   - `test_plane_cylinder_intersection_end_to_end` 以及 `thickened_conical_difference` 等案例已有多面组合测试，可直接复用 `FaceIntersectionLoop` 进行 B-Spline validation。

---

如需扩展到 NURBS / 复杂拓扑，再进一步引入：  
- 通用曲面投影、参数域图构建工具；  
- 高精度根求解（Newton/Bisection）；  
- 环境映射（面→壳体→布尔树）等。

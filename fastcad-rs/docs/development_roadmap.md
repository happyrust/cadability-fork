# fastcad-rs 分阶段开发计划

## 总体概述
将 CADability C# 几何内核迁移至 Rust (`fastcad-rs`)，分 5 个阶段实施：
- **阶段 1-4 已完成** ✅ (核心架构、参数化几何、通用布尔 MVP、精度与性能)
- **阶段 5 进行中** 🔄 (高级建模与可视化)
- **未来阶段 2-5** 🔜 (B-Rep 拓扑操作、厚化偏移、FFI 集成、样条库健壮化)

---

## 📋 当前优先级：阶段 5 剩余任务

### 1. 周期性 B-spline 曲线/曲面支撑 (高优先级)
**目标**: 补全 `geometry/bspline.rs` 中的 `todo!()` 项
 - [x] 实现周期参数归一与 wrap 逻辑，支持周期曲线/曲面在 `[min,max]` 外的 evaluate/derivative，配套单元测试保证边界一致性
 - [x] 实现周期性曲线的平面偏移 (`planar_offset`)（通过控制点沿法向偏移并复用原始 knot/periodic flag）
 - [x] 实现周期性曲线的插值算法（`interpolate_points` 支持 `closed` 并返回周期曲线）
 - [x] 实现高阶导数计算 (2阶及以上)
 - [x] 实现周期性 B-spline 曲面的求值与导数（通过 wrap 辅助函数完成 u/v 周期 evaluate/derivatives，并补充多方向边界测试）
 - [x] 添加单元测试验证周期性边界条件（新增曲线/曲面 wrap 和导数一致性测试）

**验收**: `cargo test --lib geometry::bspline` 全部通过，无 `todo!()` panic

---

### 2. 布尔运算曲面支撑补完 (高优先级)
**目标**: 扩展 `boolean/` 模块处理更多曲面类型

#### 2.1 平面×圆柱交线端到端测试
- [x] 补全 `tests/general_boolean.rs::test_plane_cylinder_intersection_end_to_end`，覆盖平面/圆柱交线在布尔管线中的落地
- [x] 验证平行轴线(2条直线) 与 非平行轴线(椭圆) 两种参数化场景
- [x] 创建基线文件 `tests/fixtures/plane_cylinder_intersection.json`（记录期望的线段数量）

#### 2.2 圆锥差集与混合壳差集
- [x] 扩展 `subtract_polyhedral` 支持圆锥差集基线
- [x] 新增 `thickened_conical_difference` 测试，并对比 `tests/fixtures/conical_shell_difference.json`
- [x] 创建基线 `tests/fixtures/conical_shell_difference.json`
- [ ] 补充 NURBS 壳差集基线 (可选)

#### 2.3 B-Spline 曲面裁剪管线设计
- [x] 设计 B-Spline 面的裁剪策略 (采样 vs 精确求交)，并规划基于参数环的流程
- [x] 原型实现 `BsplineSurface::clip_by_polygon`（先行支持同域多边形）
- [x] 扩展角度裁剪策略到参数化环集合（FaceProjection 已为 Bspline 面提供参数环）
- [x] 文档记录设计决策到 `docs/boolean_mvp.md`
- [x] 复刻 C# `splitEdges`/`combineVertices` 逻辑：先把交线段拼接为闭合 `FaceIntersectionLoop`，再合并近邻节点，保证 `FaceSplitRecord` 始终返回真实环，plane-split 与 C# 结果保持一致

**验收**: 通用布尔运算支持圆柱/圆锥/B-Spline 面的稳定裁剪

---

### 3. Bevy Viewer 调试增强 (中优先级)
**目标**: 提升可视化调试能力

 - [x] 加载 `brep_rotated_boolean.json`、`brep_hole_boolean.json` 基线并在 Viewer 中展示
 - [x] 实现按面类型着色 (平面/圆柱/圆锥/NURBS)
 - [x] 添加显隐切换 UI（右上角按钮控制各 Fixture）
 - [x] 渲染法向向量可视化 + UI 切换
- [x] 渲染 UV 网格参数线
- [x] 添加相机快速定位到选中面

**验收**: 可在 Viewer 中对比 Rust 与 C# 布尔结果，直观观察差异

---

## 🚀 未来阶段规划

### 阶段 2：B-Rep 拓扑操作与容差策略 (T2: 3周)

#### 里程碑
| 里程碑 | 任务 | 时间 |
|--------|------|------|
| M2-1: HalfEdge 操作完善 | `split_at`, `merge_edges`, `flip_orientation` + 单测 | T2+1周 |
| M2-2: Shell 验证器 | `Shell::validate()` 检测孤立顶点/开口边/法向不一致 | T2+2周 |
| M2-3: 容差统一 | `Tolerance` 支持面型特化、可配置全局策略 | T2+2周 |
| M2-4: 空间索引接入 | OctTree/BVH 统一接口，布尔/厚化使用 | T2+3周 |

#### 关键任务
1. **拓扑编辑 API**
   - [ ] 设计事务式 `TopologyEdit` 接口 (支持回滚)
   - [ ] Edge/HalfEdge 引用计数管理
   - [ ] 实现 `brep::operators` 模块

2. **容差策略重构**
   - [ ] 统一 `near_eq_point/edge/normal` 阈值来源
   - [x] 面型特化 (平面/圆柱/圆锥/B-spline) 容差配置，由 `Tolerance::for_surface_kind` 提供不同阈值
   - [ ] 移除魔法常量，全局配置

3. **Shell 校验钩子**
   - [x] `Shell::validate()` 返回 `ValidationReport`（新增 `ShellValidationReport`、包含 `HalfEdge/Face` 范围检查）
   - [x] 集成到 `cargo test --test topology_validate`（已添加 `Shell::validate` 针对无效半边/顶点引用的单元测试）
   - [x] 调用 `Shell::validate()` 作为布尔运算前置校验，减少受损拓扑导致的剪裁错误

**风险**: 需重构现有布尔测试，预留 2 天迁移窗口

---

### 阶段 3：厚化与偏移能力 (T3: 3周)

#### 里程碑
| 里程碑 | 任务 | 时间 |
|--------|------|------|
| M3-1: 曲面偏移 API | `offset(distance)` 覆盖所有曲面，支持自交检测 | T3+1周 |
| M3-2: 薄壳厚化流程 | `Shell::thicken(distance, mode)` 生成内/外壳并封口 | T3+2周 |
| M3-3: 基线与 viewer | 厚化 JSON/OBJ 基线 + viewer 偏移距离调节 | T3+2周 |
| M3-4: 容差回归 | 厚化后 `Shell::validate` + 覆盖共面/自交/退化 | T3+3周 |

#### 关键任务
1. **曲面偏移算法** (已部分完成)
   - [x] `CylindricalSurface::offset` ✅
   - [x] `ConicalSurface::offset` ✅
   - [x] `BsplineSurface::offset` ✅
   - [ ] 曲率自适应步进
   - [ ] 法向反转检测
   - [ ] 自交检测与修复

2. **厚化封口策略** (已部分完成)
   - [x] `Shell::thicken_planar` ✅
   - [x] `Shell::thicken` 通用 API ✅
   - [ ] 扩展至圆柱/圆锥/NURBS 面
   - [ ] 端盖自动生成
   - [ ] 支持非对称厚化

3. **测试与基线**
   - [x] `thickened_plate.json` ✅
   - [x] `cylindrical_patch_thicken.json` ✅
   - [x] `conical_patch_thicken.json` ✅
   - [ ] 混合壳体厚化基线
   - [ ] 性能基准 (1e4 片段 < 500ms)

**风险**: 偏移可能产生大量拓扑，严格回归测试

---

### 阶段 4：FFI 与 CADability 集成 (T4: 4周)

#### 里程碑
| 里程碑 | 任务 | 时间 |
|--------|------|------|
| M4-1: FFI API 设计 | 布尔/点内/mesh 导入导出、句柄生命周期、错误码 | T4+1周 |
| M4-2: C#/Rust 集成测试 | `FastCadBRepTests` 调用 Rust 布尔验证基线 | T4+2周 |
| M4-3: 性能与监控 | FFI Bench/Profiling、内存峰值监控 | T4+3周 |
| M4-4: CADability 嵌入 | `FastCAD.RustBridge` 接入并/交/差/点内 | T4+4周 |

#### 关键任务
1. **C ABI 设计**
   - [ ] `fastcad_context_handle_t` (不透明指针)
   - [ ] `fastcad_solid_handle_t` / `fastcad_mesh_handle_t`
   - [ ] 统一错误码 + 信息缓冲区
   - [ ] 线程安全策略 (Send/Sync)

2. **C# 包装层**
   - [ ] `RustBridge.cs` P/Invoke 封装
   - [ ] RAII 资源管理 (`IDisposable`)
   - [ ] 错误转 C# 异常

3. **集成测试**
   - [ ] `FastCadBRepTests::RustBoolean_Union_MatchFixture`
   - [ ] CI 跨语言测试 (GitHub Actions)

4. **文档**
   - [ ] 更新 `docs/ffi_usage.md` (端到端示例)
   - [ ] C# console sample 项目

**风险**: ABI 需向后兼容，版本管理策略

---

### 阶段 5：曲线/曲面库与求交健壮化 (T5: 4周)

#### 里程碑
| 里程碑 | 任务 | 时间 |
|--------|------|------|
| M5-1: Bspline 编辑能力 | Knot 编辑、插值/拟合、曲率计算 | T5+1.5周 |
| M5-2: 曲线/曲面求交库 | 线-线、线-面、面-面统一接口 | T5+3周 |
| M5-3: 鲁棒性基准 | 基准测试 + 复杂样条体基线 | T5+4周 |

#### 关键任务
1. **Bspline 高级操作** (部分完成)
   - [x] `insert_knot` ✅
   - [x] `interpolate_points` ✅
   - [x] `split` ✅
   - [ ] `refine_knot_vector`
   - [ ] `degree_elevate`
   - [ ] `fit_points` (最小二乘拟合)
   - [ ] 曲率/挠率计算

2. **求交算法库**
   - [ ] 线-线求交 (容差处理)
   - [ ] 线-曲面求交 (Newton 迭代)
   - [ ] 曲面-曲面求交 (分步追踪)
   - [ ] 统一 `IntersectionResult` 类型

3. **数值方法**
   - [ ] 牛顿/拟牛顿迭代
   - [ ] 弧长参数化
   - [ ] 退化处理 (共线/共点/周期)

4. **文档与示例**
   - [ ] `docs/nurbs_algorithms.md`
   - [ ] 性能指南与最佳实践

**风险**: 算法复杂度高，需多轮数值测试

---

## 📊 进度跟踪

### 已完成 ✅
- [x] 阶段 1: 核心架构 (半边拓扑、轴对齐布尔、基线框架)
- [x] 阶段 2: 参数化几何 (Line/Arc/圆柱/圆锥)
- [x] 阶段 3: 通用布尔 MVP (平面布尔、环分类)
- [x] 阶段 4: 精度与性能 (容差模块、OctTree、点内测试)
- [x] B-spline 曲线基础操作 (插值、分割、偏移)
- [x] 平面/圆柱/圆锥壳体厚化

### 进行中 🔄
- [ ] 周期性 B-spline 支撑 (4个 `todo!()` 待实现)
- [ ] 布尔运算曲面扩展 (圆锥差集、NURBS 裁剪)
- [ ] Bevy Viewer 增强

### 待启动 🔜
- [ ] 阶段 2 新计划: B-Rep 拓扑操作
- [ ] 阶段 3 新计划: 厚化与偏移完善
- [ ] 阶段 4 新计划: FFI 集成
- [ ] 阶段 5 新计划: 求交库健壮化

---

## 🎯 近期行动项 (按优先级)

### 本周 (Week 1)
1. **补全周期性 B-spline** (2天)
   - 实现 4 个 `todo!()` 项
   - 添加单元测试

2. **平面×圆柱交线端到端测试** (1天)
   - 补全 `test_plane_cylinder_intersection_end_to_end`
   - 创建基线文件

3. **圆锥差集基线** (2天)
   - 实现 `thickened_conical_difference`
   - 创建基线文件

### 下周 (Week 2)
1. **Bevy Viewer 增强** (3天)
   - 基线加载 + 面类型着色
   - 法向/UV 网格渲染

2. **B-Spline 裁剪管线设计** (2天)
   - 设计文档
   - 原型实现

### 本月 (Month 1)
- 完成阶段 5 当前任务
- 启动阶段 2 新计划 (拓扑操作)
- 编写季度进度报告

---

## 📝 文档更新计划
- [ ] 更新 `migration_plan.md` 进度记录章节
- [ ] 扩展 `boolean_mvp.md` 增加 B-Spline 裁剪章节
- [ ] 创建 `docs/topology_operations.md` (阶段 2 设计文档)
- [ ] 创建 `docs/thickening_algorithms.md` (阶段 3 算法说明)

---

## ⚠️ 风险与缓解
1. **浮点鲁棒性**: 统一容差模块，记录调试日志
2. **性能瓶颈**: 持续监控 `benches/` 基准，目标 < 200ms (1e4 片段)
3. **跨仓库同步**: 使用 `scripts/sync-fastcad-only.sh` 定期推送
4. **测试覆盖率**: 保持 > 80% 单元测试覆盖率，核心模块 > 90%
5. **ABI 兼容性**: FFI 层语义化版本管理，破坏性变更需主版本号升级

---

## 📈 关键指标 (KPI)

### 代码质量
- 单元测试覆盖率: 目标 80%+，核心模块 90%+
- 集成测试通过率: 100%
- 基线一致性: Rust ↔ C# 误差 < 1e-6

### 性能
- 布尔运算: 1e4 片段 < 200ms
- 空间查询: OctTree 查询 < 1ms (100 对象)
- 内存占用: 峰值 < 500MB (中等复杂模型)

### 迁移进度
- 已迁移功能: ~60% (核心拓扑、平面布尔、基础参数化)
- 剩余工作量: ~40% (NURBS 完整、高级操作、UI 集成)
- 预计完成时间: T+6个月 (按当前节奏)

---

## 🔗 相关文档
- [原始迁移计划](migration_plan.md) - 阶段 1-5 原始规划
- [布尔运算 MVP](boolean_mvp.md) - 布尔算法设计
- [移植对照表](porting.md) - C# ↔ Rust 映射关系
- [FFI 使用指南](ffi_usage.md) - C ABI 接口文档
- [子树同步流程](porting.md#子树仓库同步流程) - Git 工作流

---

## 📅 更新日志
- 2025-11-09: 创建详细开发路线图，基于原始迁移计划扩展
- (后续更新请记录在此)

# fastcad-rs 移植计划

本文档记录 CADability → fastcad-rs 移植工作的阶段性目标、交付成果与近期任务，便于团队协作与持续跟踪。当前主线聚焦 **阶段 1：参数曲面布尔闭环**，同时预先规划阶段 2~5 的目标与交付，以便保持连续性。

> **📖 相关文档**: [详细开发路线图](development_roadmap.md) - 提供更细化的任务分解、优先级排序和近期行动项。

## 1. 背景与目标
- Rust 端 `fastcad-rs` 已具备半边拓扑、基础布尔原型、OBJ/Trimesh 导出等能力，但对圆柱/圆锥/样条等参数曲面仍缺乏稳定的裁剪与拼接。
- 为了尽快让 CADability 在 C#/FFI 层面复用 Rust 布尔结果，需要先打通“曲面裁剪 + FaceProjection + 环分类”的端到端链路。
- 阶段 1 的核心目标：实现平面/圆柱/圆锥/样条面在布尔运算中的可靠并/交/差，生成可复用的测试基线与可视化输出。

## 2. 范围与非范围
### 在范围内
- 布尔运算管线：面-面的交线求解、片段去重、FaceProjection/UV 裁剪、环构建与壳重建。
- 几何支撑：圆柱/圆锥/样条曲面的交线算法、参数域限制、容差策略统一。
- 基线与工具：Rust 单测/fixtures、viewer 配色、FFI/文档同步更新。

### 非范围
- C# UI 或业务逻辑改写。
- 曲线/曲面编辑器、复杂造型命令的移植（留待后续阶段）。
- 全量 B-Rep 编辑 API（除布尔所需的最小集合）。

## 3. 阶段 1 交付里程碑
| 里程碑 | 验收标准 | 目标时间 |
| --- | --- | --- |
| M1：曲面交线健壮化 | 提供平面×圆柱/圆锥、圆柱×圆柱、平面×样条的求交实现；包含退化/平行判定与数值容差处理；`boolean_face.rs` / `general_boolean.rs` 新增对应单测 | T+1 周 |
| M2：FaceProjection/环重建完善 | 支持多环孔洞、周期边界、面类型着色；Boolean pipeline 输出的壳拓扑通过 `brep_boolean.rs` 验证 | T+2 周 |
| M3：典型基线与 viewer 展示 | 新增 `brep_cyl_hole.json`、`brep_cone_slot.json`、`brep_spline_union.json`；viewer 可按面型高亮，覆盖交互切换 | T+2 周 |
| M4：FFI 布尔最小闭环 | C ABI 暴露 `fastcad_boolean_union/intersection/difference`（mesh 输出）；C# smoke test 通过，并收录到 `docs/ffi_usage.md` | T+3 周 |

> 注：T 为阶段 1 启动时间（本文件创建日）。可根据实际进展滚动更新。

## 4. 近期任务分解

### 4.1 几何/算法
- [ ] **Plane × Cylindrical/Conical Intersection**：补充极限角度、顶点穿越、周期性 Z 方向的参数裁剪；结果输出 UV+3D 双表示。
- [ ] **Bspline Surface Intersection**：在 `geometry::bspline` 中加入曲面沿法向的自适应采样求交；统一 knot clamping。
- [ ] **Fragment Dedup & Stitching**：扩展 `boolean::prune_duplicate_plane_fragments` 逻辑到所有面型，依据端点/法向 hash 合并。
- [ ] **FaceProjection Enhancements**：处理多环孔洞排序、环方向校正、周期面（u 方向循环）裁剪。

### 4.2 数据结构与容差
- [ ] **Tolerance 收敛**：在 `tolerance::Tolerance` 中新增面型特化（平面/圆柱/圆锥/样条）阈值，统一 `near_eq_point/edge/normal`。
- [ ] **B-Rep 校验钩子**：实现 `brep::Shell::validate()` 用于检测重复顶点、开口边、法向不一致；测试失败时给出调试信息。

### 4.3 基线/测试/工具
- [ ] **Rust Tests**：扩展 `boolean_face.rs`、`general_boolean.rs`、`brep_transforms.rs`，覆盖上述曲面场景；必要时增加新 fixture。
- [ ] **Viewer 支持**：`crates/viewer` 中增加面类型高亮、基线切换菜单、摄像机快速定位。
- [ ] **FFI 文档**：在 `docs/ffi_usage.md` 补充布尔 API、错误码、资源释放示例；C# 端示例放入 `FastCadBRepTests`。

## 5. 风险与缓解
- **浮点鲁棒性**：保持所有求交/裁剪逻辑使用同一容差模块，必要时引入公差放大因子；遇到退化时记录调试输出。
- **性能瓶颈**：在 `crates/core/benches/boolean_operations.rs` 添加基准，记录阶段 1 的性能目标（如 1e4 片段以内 < 200ms）。
- **跨仓库同步**：继续使用 `scripts/sync-fastcad-only.sh` 将 Rust 子树推送到 `fastcad-only` 分支；需要 PR/强推时参考 `fastcad-rs/docs/porting.md`。

## 6. 进度记录
- 2025-11-09：创建[详细开发路线图](development_roadmap.md)，包含任务分解、优先级、KPI 指标与近期行动项。
- 2024-11-09：阶段 1 计划创建，提交 [`fastcad-only`](https://github.com/happyrust/fastcad-rs/tree/fastcad-only) 分支基线；同步脚本与文档就绪。
- （请在每次里程碑达成或任务完成后更新此章节）。

---

## 阶段 2：B-Rep 拓扑操作与容差策略

### 背景与目标
- 布尔/偏移等操作需要稳定的半边编辑 API 与统一容差，否则在复杂体上容易产生悬挂边、法向翻转或重复顶点。
- 阶段 2 旨在补全 `brep::*` 与 `tolerance::*` 模块，使任何拓扑改写都可在进入阶段 3（厚化/偏移）前通过一致性校验。

### 里程碑
| 里程碑 | 验收标准 | 目标时间 |
| --- | --- | --- |
| M2-1：HalfEdge 操作完善 | `HalfEdge::split_at/merge_edges/flip_orientation` 等 API 完成并附带单测/文档 | T2+1 周 |
| M2-2：Shell 验证器 | 提供 `Shell::validate()`，能报告孤立顶点、开口边、法向不一致等问题，并在测试中覆盖典型案例 | T2+2 周 |
| M2-3：容差统一 | `Tolerance` 模块支持面型特化、可配置全局策略；`tolerance_tests.rs` 覆盖点/边/面近等价场景 | T2+2 周 |
| M2-4：空间索引接入 | `spatial::octree`/BVH 可用于快速邻域查找，布尔/厚化使用统一接口 | T2+3 周 |

> T2 为阶段 2 启动时间，可与阶段 1 局部并行，视资源情况调整。

### 任务清单
- **拓扑 API**：
  - 推出事务式 `TopologyEdit` 接口，允许批量编辑并在失败时回滚。
  - Edge/HalfEdge 的引用计数或生存期检查，避免悬挂句柄。
- **容差策略**：
  - 统一 `near_eq_point/edge/normal` 的阈值来源（绝对/相对/面型特化）。
  - 在布尔/厚化/空间索引中使用相同容差结构，减少魔法常量。
- **校验与工具**：
  - Shell/Face/Edge 层级的 `debug_dump` ，辅助定位不一致。
  - `cargo test --test topology_validate` 覆盖常见失败模式。

### 风险与依赖
- 需要重构现有布尔/测试，确保使用新 API；需安排迁移窗口。
- 容差策略可能与阶段 1 的求交逻辑互相影响，需保持回归测试。

---

## 阶段 3：厚化与偏移能力

### 背景与目标
- CADability C# 端具备壳厚化、曲面偏移等功能。Rust 端需补齐，以支持工程场景（薄壳加强、倒角/间隙）。
- 阶段 3 聚焦平面/圆柱/圆锥/样条面的偏移、薄壳厚化与封口策略，并提供可视化与测试基线。

### 里程碑
| 里程碑 | 验收标准 | 目标时间 |
| --- | --- | --- |
| M3-1：曲面偏移 API | `geometry::*::offset(distance)` 覆盖 Plane/Cylindrical/Conical/Bspline；支持法向与自交检测 | T3+1 周 |
| M3-2：薄壳厚化流程 | `Shell::thicken(distance, mode)` 生成内/外偏壳并补闭侧面；`thickened_plate.rs`、`cylindrical_thicken.rs` 通过 | T3+2 周 |
| M3-3：基线与 viewer | 新增壳厚化 JSON/OBJ 基线；viewer 提供厚化示例与偏移距离调节 | T3+2 周 |
| M3-4：容差回归 | 厚化/偏移后调用阶段 2 的 `Shell::validate`，测试覆盖共面/自交/退化情形 | T3+3 周 |

### 任务清单
- 偏移算法：支持曲率自适应步进、法向反转检测、缝合策略。
- 厚化封口：对开口壳体自动生成端盖；提供模式（保持原方向/翻转）。
- Viewer/Doc：示例脚本、GIF 或截图、操作指南。

### 风险与依赖
- 偏移可能引入大量新拓扑，依赖阶段 2 API；需要严格回归。
- 自交检测成本高，需平衡精度与性能。

---

## 阶段 4：FFI 与 CADability 集成

### 背景与目标
- 让 CADability C# 端逐步调用 Rust 内核，从布尔/点内测试开始，逐渐引入偏移/厚化等能力。
- 强调 C ABI 的稳定性、内存安全与错误报告，同时提供 C# 包装与示例。

### 里程碑
| 里程碑 | 验收标准 | 目标时间 |
| --- | --- | --- |
| M4-1：FFI API 设计 | 在 `fastcad-ffi` 中定义布尔/点内/mesh 导入导出函数、句柄生命周期、错误码 | T4+1 周 |
| M4-2：C#/Rust 集成测试 | `FastCadBRepTests` 可调用 Rust 布尔并验证基线；CI 含跨语言测试 | T4+2 周 |
| M4-3：性能与监控 | 提供 FFI Bench/Profiling，记录平均/峰值内存；FFI 文档更新 | T4+3 周 |
| M4-4：CADability 工作流嵌入 | 在 `FastCAD.RustBridge` 中打通首批命令（并/交/差/点内），允许用户开关 Rust 引擎 | T4+4 周 |

### 任务清单
- C ABI：稳定的 `fastcad_context_handle`、资源释放、线程安全策略。
- 错误处理：统一错误码 + 信息缓冲区，供 C# 端检索。
- 示例：C# console sample + docs/ffi_usage.md 的端到端示例。

### 风险与依赖
- 需要同步更新 `FastCAD.RustBridge`，与 C# 团队密切协作。
- 需保证 ABI 向后兼容，避免频繁破坏性升级。

---

## 阶段 5：曲线/曲面库与求交健壮化

### 背景与目标
- 为支持更复杂造型，需要更完善的样条处理、曲线/曲面求交与曲率分析。
- 阶段 5 构建长线能力，为后续高级建模、CAM、分析打基础。

### 里程碑
| 里程碑 | 验收标准 | 目标时间 |
| --- | --- | --- |
| M5-1：Bspline 编辑能力 | Knot 编辑、插值/拟合 API、导数/曲率计算；`geometry_bspline.rs` 测试完善 | T5+1.5 周 |
| M5-2：曲线/曲面求交库 | 线-线、线-曲面、曲面-曲面求交形成统一接口，含容差/迭代控制 | T5+3 周 |
| M5-3：鲁棒性基准 | 基准测试 + 视觉化基线（复杂样条体），并记录性能/精度指标 | T5+4 周 |

### 任务清单
- 数值方法：引入牛顿/拟牛顿迭代、弧长参数化辅助。
- 退化处理：共线/共点/周期性边界的特殊路径。
- 文档：高级 API 示例、注意事项、性能指南。

### 风险与依赖
- 算法复杂度与数值稳定性高，需要多轮验证。
- 可能依赖第三方库（如 nalgebra/glam 扩展），需评估许可证兼容。

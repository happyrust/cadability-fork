# fastcad-rs 移植计划（阶段 1）

本文档记录 CADability → fastcad-rs 移植工作的阶段性目标、交付成果与近期任务，便于团队协作与持续跟踪。当前聚焦 **阶段 1：参数曲面布尔闭环**。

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
- 2024-11-09：阶段 1 计划创建，提交 [`fastcad-only`](https://github.com/happyrust/fastcad-rs/tree/fastcad-only) 分支基线；同步脚本与文档就绪。
- （请在每次里程碑达成或任务完成后更新此章节）。


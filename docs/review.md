# fastcad-viewer 代码审查（2025-11-15）

## 问题概览
1. **P1** `fastcad-rs/crates/viewer/src/main.rs:2`：仍然引用 `bevy::render::mesh::shape`，但 Bevy 0.17 起形状类型改为由 `bevy::prelude::shape` 导出，导致 `cargo check -p fastcad-viewer` 报错 “no shape in mesh”。需将导入指向新模块或在调用处加上完整命名空间。
2. **P1** `fastcad-rs/crates/viewer/src/main.rs:5-8`：`fastcad_core::boolean` 不再 re-export `build_planar_face_graph` 等平面 helper，如今位于 `boolean::axis_aligned`。当前导入语句编译失败（无符号）。请从新的命名空间导入或在 `boolean` 模块重新导出。
3. **P1** `fastcad-rs/crates/viewer/src/main.rs:78-80`：Bevy 0.17 移除了 `Color::rgba`，因此新增调用导致 “no variant or associated item named rgba”。应改用支持的构造器（例如 `Color::srgba`）。
4. **P1** `fastcad-rs/crates/viewer/src/main.rs:174-205`：`Color` 不能与 `f32` 相乘，`sphere_color * 0.4` 与 `line_color * 0.6` 均无法编译。请通过 `Color::srgba(...)`、`.with_alpha(...)` 或 `LinearRgba` 等 API 构造需要的发光颜色。

## 修复建议
- 先更新 Bevy shape 导入，验证 `shape::UVSphere`、`shape::Cylinder` 仍能解析。
- 调整 planar helper 的导出/导入路径，确保 viewer 与 `fastcad_core` 的 axis-aligned boolean API 匹配。
- 将所有 `Color::rgba` 调用替换为有效构造器，并统一 alpha 处理逻辑。
- 使用 Bevy 官方 API（如 `.with_alpha()` 或 `LinearRgba`）构建发光色值，避免直接乘法。
- 修复后再次运行 `cargo check -p fastcad-viewer`，确认二进制可编译。

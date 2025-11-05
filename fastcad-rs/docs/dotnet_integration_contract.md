# fastcad-rs ↔ CADability (.NET) 互操作契约草案

> 目标：以最小改动把 Rust `fastcad-core` 几何内核接入现有 CADability C# 代码，使高级建模动作可以逐步迁移到 Rust 实现，同时保持 .NET UI 与项目模型不变。

## 1. 总体架构

```
┌──────────────────────────────┐
│ CADability (.NET)            │
│  • GeoObject/Model/Action    │
│  • UI / 交互 / 序列化        │
└─────────────▲────────────────┘
              │ P/Invoke (C ABI)
┌─────────────┴────────────────┐
│ fastcad-rs (Rust workspace)  │
│  • crates/core               │
│  • crates/ffi (新增)         │
│  • crates/viewer (实验)      │
└──────────────────────────────┘
```

1. 新增 `crates/ffi` 以 `cdylib` 形式暴露稳定 C ABI。
2. .NET 端通过 `DllImport` 包装器调用。
3. 数据在跨语言层使用 `#[repr(C)]` 结构 + 序列化缓冲（Bincode/FlatBuffers）两种模式：
   - 小型标量结构（点、向量、矩阵、容差）直接传值。
   - 大型 B-Rep 结构以二进制缓冲传递，减少复制和版本耦合。

## 2. 构建产物

| 目标 | 类型 | 输出 |
| --- | --- | --- |
| `fastcad-ffi` | `cdylib` | Windows: `fastcad_ffi.dll` + `.lib`，Linux: `libfastcad_ffi.so`，macOS: `libfastcad_ffi.dylib` |
| `fastcad-core` | `rlib` | 供 `ffi` crate 依赖，不直接对外 |

CI 任务（见 `.github/workflows/fastcad-rs.yml`）需扩展 matrix（windows-latest + ubuntu-latest），确保 FFI 构建可用。

## 3. 基础类型映射

| Rust (`fastcad_core`) | C ABI (`#[repr(C)]`) | .NET 映射 |
| --- | --- | --- |
| `Point3` (`glam::DVec3`) | `struct FcPoint3 { double x,y,z; }` | `struct FcPoint3 { double X,Y,Z; }` |
| `Vector3` | 同上 | `FcVector3` |
| `Matrix3` | `double data[9]`（列主序） | `double[9]` |
| `Tolerance` | `struct FcTolerance { double distance; double angle; }` | `FcTolerance` |
| `Solid` | 句柄 (u64) | `SafeHandle` 包装 |

所有结构需显式 `#[derive(Copy, Clone)]` 并通过 `static_assertions` 保证大小一致。

## 4. FFI 函数表（首批）

```c
// 内核版本与可用特性查询
const char* fcdr_version_string();
uint64_t    fcdr_capabilities(); // bit mask

// 资源生命周期
FcSolidHandle fcdr_solid_from_brep(const uint8_t* data, size_t len, FcStatus* out_status);
void          fcdr_solid_free(FcSolidHandle handle);

// 轴对齐盒体快捷构造
FcSolidHandle fcdr_make_aabb(FcPoint3 min, FcPoint3 max, FcStatus* out_status);

// 布尔运算
FcSolidHandle fcdr_boolean(
    FcSolidHandle a,
    FcSolidHandle b,
    FcBooleanOp op,
    FcTolerance tol,
    FcStatus* out_status);

// B-Rep 导出（OBJ/内部 JSON）
FcBuffer fcdr_solid_to_obj(FcSolidHandle handle, FcStatus* out_status);
FcBuffer fcdr_solid_to_brep(FcSolidHandle handle, FcStatus* out_status);

// 点内测试 / 射线测试
bool fcdr_solid_contains_point(FcSolidHandle handle, FcPoint3 point, FcTolerance tol);
```

### 状态与错误

```c
typedef enum {
    FC_STATUS_OK = 0,
    FC_STATUS_INVALID_ARGUMENT = 1,
    FC_STATUS_TOPOLOGY_ERROR = 2,
    FC_STATUS_NUMERICAL_ERROR = 3,
    FC_STATUS_PANIC = 0xFFFF
} FcStatusCode;

typedef struct {
    FcStatusCode code;
    const char*  message; // 仅当 code != OK 时有效，归属 FFI 自己，调用方需拷贝后调用 fcdr_string_free。
} FcStatus;
```

Rust 侧使用 `thiserror` 派生，将 `KernelError`、`HalfEdgeSplitError` 映射到上述状态。panic 通过 `std::panic::catch_unwind` 转换为 `FC_STATUS_PANIC`。

### 句柄表实现

`ffi` crate 内部维护 `SlotMap<u64, Solid>`（或 `slab`），返回 64 位句柄供 .NET 持有。`fcdr_solid_free` 负责释放。

## 5. 数据交换格式

1. **B-Rep 序列化**：沿用 `tests/fixtures/*.json` 结构，短期内使用 `serde_json`；待性能瓶颈出现后迁移到 `bincode` 或 `flatbuffers`。
2. **OBJ**：保留现有 `solid_to_obj`，便于调试/快照。
3. **事件缓冲**：针对未来的增量同步（例如修改局部面），约定使用 `FC_EVENT_*` 二进制帧，后续迭代。

## 6. .NET 侧封装

1. 新增 `FastCAD.RustBridge` C# 项目（`netstandard2.0`），内部包含 `DllImport`：
   ```csharp
   internal static class NativeMethods {
       [DllImport(\"fastcad_ffi\", CallingConvention = CallingConvention.Cdecl)]
       internal static extern FcSolidHandle fcdr_make_aabb(FcPoint3 min, FcPoint3 max, ref FcStatus status);
       // ...
   }
   ```
2. 提供 `SafeHandle` 派生 `RustSolidHandle`，自动释放。
3. 对上层暴露 `IRustKernel` 接口，初期只挂接布尔运算与点内测试：
   ```csharp
   public interface IRustKernel {
       RustSolidHandle BooleanOperation(RustSolidHandle a, RustSolidHandle b, BooleanOp op, Tolerance tol);
       bool ContainsPoint(RustSolidHandle solid, in Vector3D point, in Tolerance tol);
   }
   ```
4. 在 `CADability.GeoObject.Solid` 内增加可选字段 `RustHandle`，当存在时优先走 Rust 运算。

## 7. 内存与线程模型

| 需求 | 约定 |
| --- | --- |
| 线程安全 | `fastcad-core` 内的 `Solid`/`Shell` 目前 `Send + Sync`，FFI 层使用 `Arc<RwLock<...>>` 持有；API 标注是否可并发。 |
| 分配器 | 默认系统分配器；若需要与 .NET 统一，可切换到 `mimalloc` + `GlobalAlloc`。 |
| 生命周期 | 所有 `FcBuffer` / `FcStatus.message` 必须由调用方调用 `fcdr_buffer_free` / `fcdr_string_free` 释放，避免跨堆问题。 |

## 8. 测试策略

1. **Rust 端**：新增 `tests/ffi_smoke.rs` 覆盖句柄注册、错误传播。
2. **.NET 端**：在 `CADability.Tests` 中添加 `RustKernelTests`，条件编译（`#if FASTCAD_RS`）以便 CI 可选启用。
3. **集成流水线**：
   - Windows job：编译 `fastcad_ffi.dll`，发布到 `artifacts/`.
   - Linux job：运行 `cargo test`.
   - 未来可在 Release 流水线自动附带 FFI 库。

## 9. 迁移路线图

1. **里程碑 M1**：布尔运算（并/交/差）+ 点内测试，支持轴对齐盒体与平面壳体。
2. **里程碑 M2**：NURBS 曲线/曲面互操作，完成曲线/曲面转递。
3. **里程碑 M3**：完全替换现有 C# 布尔内核，开放偏移、倒角等高级操作。
4. **里程碑 M4**：实时 Viewer/调试工具通过 Rust 渲染管线（可选）。

---

如需更复杂的跨语言同步（如增量编辑、历史回放），建议在 FFI 层之上定义 `ipc-channel` 或 gRPC 服务。本草案聚焦嵌入式场景，优先目标是保持 UI 同步而替换纯计算核心。

# fastcad-ffi 使用说明

本文总结 `fastcad-ffi` 暴露的主要接口、内存管理约定与示例调用方式，便于从 C/C#/Python 等宿主环境中集成。

## 状态码与错误处理

所有导出函数最后一个参数均为可选的 `FcStatus*`。调用流程：

```c
FcStatus status = {0};
FcSolidHandle solid = fcdr_make_aabb(min, max, &status);
if (status.code != FC_STATUS_OK) {
    // 在重新调用前，若 status.message 非空需复制后调用 fcdr_string_free
}
```

状态码含义：

| 代码 | 说明 |
| --- | --- |
| `FC_STATUS_OK` | 调用成功 |
| `FC_STATUS_INVALID_ARGUMENT` | 输入非法（空指针、顶点不足等） |
| `FC_STATUS_NOT_FOUND` | 句柄不存在或已释放 |
| `FC_STATUS_KERNEL_ERROR` | 核心算法检测到拓扑/数值异常 |
| `FC_STATUS_PANIC` | Rust 触发 `panic`（`catch_unwind` 已拦截）|

若 `status.message != NULL`，调用方需在消费后执行 `fcdr_string_free` 释放。

## 句柄生命周期

`FcSolidHandle` 由 `fcdr_make_aabb`、`fcdr_boolean`、`fcdr_solid_from_trimesh_json` 等函数返回，使用完毕必须调用 `fcdr_solid_free(handle)`。

```c
FcSolidHandle result = fcdr_boolean(a, b, FCDR_BOOLEAN_INTERSECTION, tol, &status);
// ... 使用 result ...
fcdr_solid_free(result);
```

## 缓冲区约定

`fcdr_solid_to_obj` 与 `fcdr_solid_to_trimesh_json` 返回 `FcBuffer`：

```c
FcBuffer buffer = fcdr_solid_to_trimesh_json(handle, tol, &status);
// buffer.data 指向 UTF-8 JSON，长度为 buffer.len
process(buffer.data, buffer.len);
fcdr_buffer_free(buffer);  // 必须释放
```

构造字符串缓冲时直接通过 `Vec::into_raw_parts` 传递所有权，因此调用方负责释放。

## 函数概览

| 函数 | 描述 |
| --- | --- |
| `fcdr_make_aabb` | 依据最小/最大点创建轴对齐盒体 |
| `fcdr_solid_free` | 释放 `FcSolidHandle` |
| `fcdr_boolean` | 对两个实体执行并/交/差运算 (`FCDR_BOOLEAN_*`) |
| `fcdr_solid_contains_point` | 点内测试（适用于轴对齐及简化壳体） |
| `fcdr_solid_to_obj` | 导出 OBJ 文本，返回 `FcBuffer` |
| `fcdr_solid_from_obj` | 从 OBJ 文本构造实体（支持三角面与可自动扇形三角化的多边形 `f` 行，同时解析/校验纹理坐标与法线索引；其它语法暂不处理） |
| `fcdr_solid_to_trimesh_json` | 导出三角网格 JSON（positions/normals/indices） |
| `fcdr_solid_from_trimesh_json` | 从上述 JSON 反序列化实体（支持闭合三角面壳体；退化三角形将报错） |
| `fcdr_version_string` | 返回以 `\0` 结尾的版本字符串（无需释放） |
| `fcdr_capabilities` | 返回能力掩码（按位包含 `CAP_*` 常量） |

## 示例（C）

```c
FcStatus status = {0};
FcTolerance tol = { .distance = 1e-9, .angle = 1e-9 };

FcSolidHandle a = fcdr_make_aabb((FcPoint3){0,0,0}, (FcPoint3){1,1,1}, &status);
FcSolidHandle b = fcdr_make_aabb((FcPoint3){0.5,0.5,0.5}, (FcPoint3){1.5,1.5,1.5}, &status);

FcSolidHandle inter = fcdr_boolean(a, b, FCDR_BOOLEAN_INTERSECTION, tol, &status);

FcBuffer obj = fcdr_solid_to_obj(inter, tol, &status);
write_file("intersection.obj", obj.data, obj.len);
fcdr_buffer_free(obj);

fcdr_solid_free(inter);
fcdr_solid_free(a);
fcdr_solid_free(b);
```

## 注意事项

- 所有导出函数在 `status == NULL` 时不会写入状态，但仍会在出现错误时返回默认值（句柄 0 / false / 空缓冲）。建议始终传入状态以便排查问题。
- `fcdr_solid_from_trimesh_json` 目前假设网格为闭合流形，传入开放曲面将触发 `FC_STATUS_KERNEL_ERROR`。
- FFI 内部使用 `Mutex<HashMap<...>>` 管理句柄，接口本身是线程安全的，但若高频场景需要，可在上层做句柄复用以减少锁竞争。

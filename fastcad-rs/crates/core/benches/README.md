# 性能基准测试

本目录包含使用 `criterion` 框架编写的性能基准测试。

## 运行基准测试

### 运行所有基准测试

```bash
cargo bench
```

### 运行特定基准测试

```bash
# 布尔运算基准
cargo bench --bench boolean_operations

# 空间索引基准
cargo bench --bench spatial_index
```

### 查看详细报告

基准测试完成后，会生成 HTML 报告，默认位置：
- `target/criterion/boolean_operations/index.html`
- `target/criterion/spatial_index/index.html`

使用浏览器打开这些文件可以查看详细的性能分析报告。

## 基准测试内容

### boolean_operations.rs

测试布尔运算的性能：
- `boolean_union`: 并集运算
- `boolean_intersection`: 交集运算
- `boolean_difference`: 差集运算
- `boolean_operation_*`: 使用枚举的统一接口
- `multiple_union_chain`: 多个对象的链式并集运算

### spatial_index.rs

测试空间索引（OctTree）的性能：
- `octree_insert_1000`: 插入1000个对象
- `octree_query`: 空间查询性能
- `octree_insert_and_query_500`: 插入和查询的组合操作

## 性能监控

基准测试会记录：
- 平均执行时间
- 标准差
- 最小/最大执行时间
- 内存使用（如果启用）

可以通过多次运行 `cargo bench` 来跟踪性能变化。




# Rust 移植计划流程图

本文档基于 `porting.md` 中的移植迭代计划，绘制了完整的开发流程图，展示各阶段依赖关系与关键任务。

## 整体流程图

```mermaid
flowchart TD
    Start([开始: CADability C# 几何内核移植]) --> Stage1[阶段1: 奠定核心架构]
    
    Stage1 --> Stage1_1[实现半边拓扑结构]
    Stage1 --> Stage1_2[实现轴对齐布尔原型]
    Stage1 --> Stage1_3[建立跨语言基线框架]
    
    Stage1_1 --> Stage1_Done{阶段1完成}
    Stage1_2 --> Stage1_Done
    Stage1_3 --> Stage1_Done
    
    Stage1_Done --> Stage2[阶段2: 参数化几何接入<br/>🔄 进行中]
    
    Stage2 --> Stage2_1[实现曲线/曲面族接口<br/>直线/圆弧/圆柱/圆锥]
    Stage2 --> Stage2_2[实现B-Rep参数绑定<br/>Edge/Face挂接参数化引用]
    Stage2 --> Stage2_3[建立几何/拓扑单测<br/>JSON基线同步]
    
    Stage2_1 --> Stage2_Done{阶段2完成}
    Stage2_2 --> Stage2_Done
    Stage2_3 --> Stage2_Done
    
    Stage2_Done --> Stage3[阶段3: 通用布尔MVP<br/>🟡 待启动]
    
    Stage3 --> Stage3_1[实现面对面交线生成<br/>平面与参数曲面求交]
    Stage3 --> Stage3_2[实现半边拆分与裁剪<br/>UV图构建与环分类]
    Stage3 --> Stage3_3[实现并/交/差全流程<br/>Rust/C#双端验证]
    
    Stage3_1 --> Stage3_Done{阶段3完成}
    Stage3_2 --> Stage3_Done
    Stage3_3 --> Stage3_Done
    
    Stage3_Done --> Stage4[阶段4: 精度与性能<br/>🟡 待启动]
    
    Stage4 --> Stage4_1[统一容差策略<br/>距离/角度/共面判断]
    Stage4 --> Stage4_2[实现空间索引<br/>OctTree/分层网格]
    Stage4 --> Stage4_3[建立性能基准<br/>cargo criterion]
    
    Stage4_1 --> Stage4_Done{阶段4完成}
    Stage4_2 --> Stage4_Done
    Stage4_3 --> Stage4_Done
    
    Stage4_Done --> Stage5[阶段5: 高级建模与可视化<br/>⚪ 规划中]
    
    Stage5 --> Stage5_1[移植NURBS编辑<br/>插值/加结/细分]
    Stage5 --> Stage5_2[实现高级操作<br/>偏移/壳化/投影]
    Stage5 --> Stage5_3[增强Bevy可视化<br/>样条面/调试视图]
    
    Stage5_1 --> Stage5_Done{阶段5完成}
    Stage5_2 --> Stage5_Done
    Stage5_3 --> Stage5_Done
    
    Stage5_Done --> End([完成: 完整Rust几何内核])
    
    style Stage1 fill:#90EE90
    style Stage1_Done fill:#90EE90
    style Stage2 fill:#FFD700
    style Stage3 fill:#FFE4B5
    style Stage4 fill:#FFE4B5
    style Stage5 fill:#D3D3D3
    style End fill:#87CEEB
```

## 详细任务依赖图

```mermaid
flowchart LR
    subgraph "已完成基础"
        A1[半边拓扑<br/>Face/Shell/Solid] --> A2[轴对齐布尔<br/>体素化流程]
        A2 --> A3[跨语言基线<br/>JSON框架]
    end
    
    subgraph "进行中: 参数化几何"
        B1[曲线接口<br/>ParametricCurve3D] --> B2[曲面接口<br/>ParametricSurface]
        B2 --> B3[拓扑绑定<br/>Edge/Face参数引用]
        B3 --> B4[基线同步<br/>Rust/C#单测]
    end
    
    subgraph "待启动: 通用布尔"
        C1[面对面交线<br/>平面/曲面求交] --> C2[半边拆分<br/>UV图构建]
        C2 --> C3[环分类<br/>孔洞识别]
        C3 --> C4[并/交/差流程<br/>完整布尔操作]
    end
    
    subgraph "待启动: 精度性能"
        D1[容差策略<br/>Precision判定] --> D2[空间索引<br/>OctTree/网格]
        D2 --> D3[体内测试<br/>点包含判断]
        D3 --> D4[性能基准<br/>criterion]
    end
    
    subgraph "规划中: 高级功能"
        E1[NURBS编辑<br/>插值/加结] --> E2[高级操作<br/>偏移/壳化]
        E2 --> E3[可视化增强<br/>Bevy调试工具]
    end
    
    A3 --> B1
    B4 --> C1
    C4 --> D1
    D4 --> E1
    
    style A1 fill:#90EE90
    style A2 fill:#90EE90
    style A3 fill:#90EE90
    style B1 fill:#FFD700
    style B2 fill:#FFD700
    style B3 fill:#FFD700
    style B4 fill:#FFD700
    style C1 fill:#FFE4B5
    style C2 fill:#FFE4B5
    style C3 fill:#FFE4B5
    style C4 fill:#FFE4B5
    style D1 fill:#FFE4B5
    style D2 fill:#FFE4B5
    style D3 fill:#FFE4B5
    style D4 fill:#FFE4B5
    style E1 fill:#D3D3D3
    style E2 fill:#D3D3D3
    style E3 fill:#D3D3D3
```

## 数据结构映射关系

```mermaid
flowchart TD
    subgraph "C# 源类型"
        CS1[GeoPoint]
        CS2[GeoVector]
        CS3[BoundingCube]
        CS4[PlaneSurface]
        CS5[Face/Shell/Solid]
    end
    
    subgraph "Rust 目标类型"
        RS1[math::Point3<br/>glam::DVec3]
        RS2[math::Vector3]
        RS3[math::BoundingBox]
        RS4[geometry::plane::PlaneSurface]
        RS5[brep::Face/Shell/Solid]
    end
    
    CS1 --> RS1
    CS2 --> RS2
    CS3 --> RS3
    CS4 --> RS4
    CS5 --> RS5
    
    style CS1 fill:#E6F3FF
    style CS2 fill:#E6F3FF
    style CS3 fill:#E6F3FF
    style CS4 fill:#E6F3FF
    style CS5 fill:#E6F3FF
    style RS1 fill:#FFE6E6
    style RS2 fill:#FFE6E6
    style RS3 fill:#FFE6E6
    style RS4 fill:#FFE6E6
    style RS5 fill:#FFE6E6
```

## 测试与验证流程

```mermaid
flowchart TD
    Start([开始测试]) --> RustTest[Rust端测试<br/>cargo test]
    Start --> CSTest[C#端测试<br/>dotnet test]
    
    RustTest --> UpdateBaseline{更新基线?<br/>FASTCAD_UPDATE_BASELINES=1}
    UpdateBaseline -->|是| GenerateJSON[生成JSON基线<br/>tests/fixtures/]
    UpdateBaseline -->|否| CompareJSON[对比JSON基线]
    
    GenerateJSON --> Sync[同步基线到C#端]
    Sync --> CSTest
    
    CompareJSON --> Match{结果匹配?}
    CSTest --> Match
    
    Match -->|是| Pass[测试通过]
    Match -->|否| Debug[调试差异]
    
    Debug --> FixRust[修复Rust实现]
    Debug --> FixCS[修复C#对照]
    
    FixRust --> RustTest
    FixCS --> CSTest
    
    Pass --> End([完成验证])
    
    style GenerateJSON fill:#90EE90
    style CompareJSON fill:#FFD700
    style Match fill:#87CEEB
    style Pass fill:#90EE90
    style Debug fill:#FFE4B5
```

## 阶段状态说明

- ✅ **已完成** (绿色): 阶段1 - 核心架构已建立
- 🔄 **进行中** (黄色): 阶段2 - 参数化几何接入
- 🟡 **待启动** (橙色): 阶段3-4 - 通用布尔与精度性能
- ⚪ **规划中** (灰色): 阶段5 - 高级建模与可视化

## 关键依赖关系

1. **阶段1 → 阶段2**: 核心数据结构是参数化几何的基础
2. **阶段2 → 阶段3**: 参数化曲线/曲面是面对面求交的前提
3. **阶段3 → 阶段4**: 布尔操作需要精度控制和性能优化
4. **阶段4 → 阶段5**: 稳定的基础才能支持高级功能

## 当前进度

- ✅ 阶段1: 100% 完成
- 🔄 阶段2: 进行中（曲线/曲面族接口实现中）
- 🟡 阶段3-5: 待启动


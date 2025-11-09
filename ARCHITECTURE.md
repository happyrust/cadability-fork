# CADability 架构分析

## 项目概述

CADability 是一个基于 .NET 的 3D CAD 系统类库和应用，采用 C# 开发。项目支持跨平台（.NET Standard 2.0），可以作为一个库使用，也可以作为独立应用程序运行。

## 解决方案结构

解决方案由以下主要项目组成：

### 1. **CADability** (核心库)
- **类型**: .NET Standard 2.0 类库
- **目标**: 平台无关的核心几何引擎和业务逻辑
- **功能**: 
  - 几何对象模型（2D/3D）
  - 几何算法和计算
  - 数据模型和序列化
  - 参数化建模
  - 用户界面结构（非图形实现）

### 2. **CADability.Forms** (Windows Forms UI)
- **类型**: .NET Framework 4.8 类库
- **目标**: Windows Forms 平台的图形界面实现
- **功能**:
  - Windows Forms 控件（CadControl, CadCanvas）
  - OpenGL/GDI 渲染
  - 菜单和工具栏管理
  - 属性浏览器

### 3. **CADability.App** (应用程序)
- **类型**: .NET Framework 4.8 可执行程序
- **目标**: 基于 CADability.Forms 的完整 CAD 应用程序
- **功能**: 应用程序入口和主窗口

### 4. **CADability.Tests** (测试)
- **类型**: 单元测试项目
- **功能**: 核心功能测试

### 5. **CADability.DebuggerVisualizers** (调试工具)
- **类型**: Visual Studio 调试可视化工具
- **功能**: 在调试器中可视化几何对象

### 6. **fastcad-rs** (Rust 实现)
- **类型**: Rust workspace (实验性)
- **目标**: 使用 Rust 重写核心几何引擎以提高性能
- **结构**:
  - `crates/core`: 核心几何引擎（BRep、布尔运算、空间索引）
  - `crates/viewer`: 查看器应用

#### 当前阶段计划
- **阶段1**：交线收集与 `FaceSplitRecord`（已完成）
- **阶段2**：基于 `FaceSplitRecord` 的裁剪模式选择与子面生成 API（已完成）
- **阶段3**：构建新壳体（复制未分割面 + 添加裁剪子面）、扩展到曲面并准备测试场景（进行中）
  - 当前优化：plane-split 平面碎片合并与去重

## 核心架构层次

### 1. 数据模型层 (CADability.GeoObject)

#### 几何对象层次结构
```
IGeoObject (接口)
├── Point (点)
├── Line (直线)
├── Arc (圆弧)
├── Circle (圆)
├── Ellipse (椭圆)
├── BSpline (B样条曲线)
├── Polyline (多段线)
├── Path (路径)
├── Face (面)
├── Shell (壳体)
├── Solid (实体)
├── Block (块)
└── BlockRef (块引用)
```

#### 关键几何类
- **GeoPoint**: 3D 点
- **GeoVector**: 3D 向量
- **ModOp**: 变换矩阵（平移、旋转、缩放）
- **Plane**: 平面
- **Surface**: 曲面基类
  - PlaneSurface (平面)
  - CylindricalSurface (圆柱面)
  - ConicalSurface (圆锥面)
  - SphericalSurface (球面)
  - ToroidalSurface (圆环面)
  - NurbsSurface (NURBS 曲面)

#### BRep 结构
- **Solid**: 实体（边界表示）
- **Shell**: 壳体（面的集合）
- **Face**: 面（由曲面和边界定义）
- **Edge**: 边（由曲线定义）
- **Vertex**: 顶点

### 2. 属性系统 (CADability.Attribute)

- **Layer**: 图层
- **ColorDef**: 颜色定义
- **LinePattern**: 线型
- **LineWidth**: 线宽
- **Style**: 样式基类
- **HatchStyle**: 填充样式

### 3. 模型和项目层

#### Model (模型)
- 包含几何对象列表（GeoObjectList）
- 管理单位（毫米、厘米、米、英寸等）
- 边界框计算
- 图层管理

#### Project (项目)
- 顶层容器，包含多个 Model
- 序列化/反序列化
- 文件 I/O（CADability 格式）
- 布局管理（Layout）
- 视图管理（ModelView, LayoutView）

### 4. 操作/动作系统 (CADability.Actions)

#### Action 基类
- 抽象基类，处理用户交互
- 动作栈（ActionStack）管理
- 鼠标/键盘事件处理
- 反馈系统（ActionFeedBack）

#### 主要动作类型

**构造动作 (ConstructActions)**
- `ConstrLine2Points`: 两点画线
- `ConstrCircleCenterRadius`: 圆心半径画圆
- `ConstrArc3Points`: 三点画弧
- `ConstrBSplinePoints`: B样条曲线构造
- 等等...

**3D 建模动作**
- `Constr3DBox`: 创建立方体
- `Constr3DCylinder`: 创建圆柱体
- `Constr3DFaceExtrude`: 面拉伸
- `Constr3DPathExtrude`: 路径拉伸
- `Constr3DFillet`: 倒圆角
- `Constr3DChamfer`: 倒角
- 等等...

**修改动作**
- `MoveObjects`: 移动对象
- `RotateObjects`: 旋转对象
- `ScaleObjects`: 缩放对象
- `ReflectObjects`: 镜像对象
- `CopyMatrixObjects`: 矩阵复制
- `CopyCircularObjects`: 圆形阵列

**工具动作**
- `SelectObjectsAction`: 选择对象（默认动作）
- `ZoomAction`: 缩放视图
- `ViewPointAction`: 设置视点
- `ToolsTrim`: 修剪
- `ToolsCutOff`: 切割
- `ToolsRoundOff`: 圆角

**参数化动作**
- `ParametricsDistanceAction`: 参数化距离
- `ParametricsAngleAction`: 参数化角度
- `ParametricsRadiusAction`: 参数化半径
- `ParametricsCenterAction`: 参数化中心

### 5. 用户界面层 (CADability.UserInterface)

#### 接口定义
- **IFrame**: 框架接口（视图、动作、命令的核心接口）
- **IView**: 视图接口
- **IControlCenter**: 控制中心接口（属性浏览器）
- **IPropertyEntry**: 属性条目接口
- **IPropertyPage**: 属性页面接口
- **IShowProperty**: 显示属性接口
- **ICommandHandler**: 命令处理接口

#### 属性系统
- **PropertiesExplorer**: 属性浏览器实现
- **ShowPropertyXXX**: 各种对象的属性显示类
  - ShowPropertyLine
  - ShowPropertyCircle
  - ShowPropertyBSpline
  - ShowPropertyDimension
  - 等等...

### 6. 视图和渲染层

#### 视图类型
- **ModelView**: 模型视图（3D）
- **LayoutView**: 布局视图（2D 图纸）
- **GDI2DView**: GDI+ 2D 视图

#### 渲染后端
- **PaintToOpenGL**: OpenGL 渲染
- **PaintToGDI**: GDI+ 渲染
- **PaintToSTL**: STL 导出

### 7. 文件 I/O 层

#### 导入
- **ImportStep**: STEP 文件导入
- **ImportDxf**: DXF 文件导入
- **ImportSTL**: STL 文件导入
- **ImportSVG**: SVG 文件导入
- **ImportCondor4**: Condor4 格式导入

#### 导出
- **ExportStep**: STEP 文件导出
- **ExportDxf**: DXF 文件导出
- **ExportToThreeJs**: Three.js 格式导出
- **ExportToWebGl**: WebGL 格式导出

### 8. 几何算法层

#### 核心算法
- **Intersection**: 几何求交
- **BRepIntersection**: BRep 布尔运算
- **BorderOperation**: 边界操作
- **Triangulation**: 三角剖分
- **HiddenLineProjection**: 隐藏线投影
- **SnapPointFinder**: 捕捉点查找

#### 空间索引
- **OctTree**: 八叉树
- **QuadTree**: 四叉树
- **VoxelTree**: 体素树
- **BorderQuadTree**: 边界四叉树

#### 数学工具
- **MathNet.Numerics**: 数值计算库（外部依赖）
- **Polynom**: 多项式
- **PolynomialRootFinder**: 多项式根查找
- **GaussNewtonMinimizer**: 高斯-牛顿最小化

### 9. Windows Forms 实现层 (CADability.Forms)

#### 主要控件
- **CadControl**: 可嵌入的 CAD 控件（UserControl）
- **CadCanvas**: 画布控件（OpenGL/GDI 渲染）
- **CadForm**: CAD 窗体基类
- **CadFrame**: 框架实现（继承 FrameImpl）
- **PropertiesExplorer**: 属性浏览器控件

#### UI 组件
- **MenuManager**: 菜单管理
- **ToolBars**: 工具栏
- **BitmapTable**: 位图资源管理
- **ButtonImages**: 按钮图像

## 数据流和交互模式

### 1. 用户交互流程

```
用户操作
  ↓
Windows Forms 事件 (Mouse/Keyboard)
  ↓
CadCanvas → CadFrame
  ↓
IFrame.SetAction() → ActionStack
  ↓
Action 处理事件 → 修改几何对象
  ↓
Model 通知视图更新
  ↓
视图重新渲染
```

### 2. 命令处理流程

```
菜单/工具栏点击
  ↓
IFrame.OnCommand(MenuId)
  ↓
ICommandHandler.OnCommand()
  ↓
Action.Set() → ActionStack
  ↓
Action.OnActivate()
```

### 3. 属性编辑流程

```
对象选择
  ↓
ShowPropertyXXX 创建
  ↓
PropertiesExplorer 显示
  ↓
用户修改属性
  ↓
GeoObject 更新
  ↓
视图刷新
```

## 设计模式

### 1. **命令模式**
- Action 类实现命令模式
- ActionStack 管理命令栈
- 支持撤销/重做（UndoRedoSystem）

### 2. **观察者模式**
- IGeoObject 的变化通知
- ChangeDelegate 事件
- 视图更新机制

### 3. **策略模式**
- 不同的渲染后端（OpenGL/GDI）
- 不同的曲面类型
- 不同的构造算法

### 4. **工厂模式**
- 各种构造动作（ConstrXXX）
- 属性显示类（ShowPropertyXXX）

### 5. **外观模式**
- IFrame 作为外观，简化复杂的子系统交互

### 6. **组合模式**
- GeoObject 层次结构
- Block/BlockRef 组合

## 关键技术特性

### 1. 序列化
- 二进制序列化（BinaryFormatter）
- JSON 序列化（IJsonSerialize）
- 自定义序列化（ISerializable）

### 2. 多线程
- 并行计算支持（ParallelHelper）
- 线程安全的边界框计算

### 3. 参数化建模
- Drive 系统：参数化约束
- Schedule 系统：参数化调度
- Parametric 属性：参数化属性

### 4. 本地化
- StringTable：字符串表
- 支持多语言（德语、英语）

### 5. 插件扩展
- 通过继承 Action 扩展功能
- 通过 ICommandHandler 扩展命令
- 通过 IShowProperty 扩展属性显示

## 依赖关系

### 外部依赖
- **MathNet.Numerics**: 数值计算
- **System.Drawing.Common**: 图形处理（.NET Standard）
- **netDxf**: DXF 文件处理（内嵌）

### 内部依赖关系
```
CADability.App
  └─→ CADability.Forms
        └─→ CADability (核心)
              └─→ MathNet.Numerics
```

## 架构优势

1. **分层清晰**: 核心库与 UI 分离，便于跨平台
2. **可扩展**: 通过接口和基类支持扩展
3. **模块化**: 功能模块相对独立
4. **面向对象**: 良好的继承和多态设计

## 架构挑战

1. **平台绑定**: Forms 层依赖 .NET Framework
2. **性能**: 大型模型可能性能瓶颈
3. **复杂性**: 代码量大（600+ 文件），维护成本高
4. **技术栈**: 混合使用 .NET Standard 和 .NET Framework

## Rust 重构方向 (fastcad-rs)

基于 Rust 的实现旨在：
- 提高几何计算性能
- 更好的内存安全
- 并发计算支持
- 模块化设计（core/viewer 分离）

## 总结

CADability 采用经典的分层架构，核心几何引擎与 UI 分离，支持多种扩展方式。主要优势是灵活性高，可以独立使用核心库或完整应用程序。主要挑战是技术栈混合和代码复杂性。

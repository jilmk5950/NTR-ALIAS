# FreeformSquare Phase 2（高阶扩展）需求与待办文档

> **文档状态**：规划待办（暂不开发）  
> **Phase 1 基线 Commit**：`387642a` (`feat(square): add Alias-style FreeformSquare and FreeformSquareEdit commands`)  
> **参考规范**：Autodesk Alias 2026 — Surfaces > Boundary Surfaces > Square

---

## 1. Phase 1 已完成基线（架构衔接参考）

Phase 1 已完整落地 Alias 风格 4 边 Square 闭环，后续 Phase 2 扩展均基于以下模块演进：

- **核心求解（`src/FreeformBlend.Core/Square/`）**：
  - `SquareModels.cs` / `SquareSolver.cs`：四边耦合 SPD + Damped Gauss-Newton 求解器，支持逐边 `Free / G0 / G1 / G2`、角点兼容 `Collinear`、`Rebuild` 均布弦长平滑、`1-3 / 2-4 Blend`、`Linear / Cubic`（Coons-Hermite）混合模式、仅作用于第 3 排及更深 CV 的 `Cubic 1-3 / 2-4 Influence`、`Fairing` 光顺、`Explicit Control` 以及 Auto 逐次单节点插点（`Max New Spans` + `Insert at Midpoint`）。
  - `BSplineBasis.cs`：已支持任意非均匀 clamped 节点向量的曲线拟合（`FitCurvePinnedEnds`）与上下界内向导数系数（`EvaluateStartDerivativeCoefficients` / `EvaluateEndDerivativeCoefficients`）。
  - `ContinuityAnalyzer.cs`：提供 `AnalyzeSingleBoundary` 单边 G0/G1/G2 分析。
- **Rhino 集成与交互（`src/FreeformBlend.Rhino/`）**：
  - 拾取与拓扑：`BoundaryPickerHelper.cs`（支持 `ChainEdges` / `AutoCOS` / `PickSupport`）、`SquareBoundaryResolver.cs`、`SquareSolveService.cs`。
  - 面板与交互：`FreeformSquareDialog.cs`（点击表头一键切换 `Continuity / Collinear / Rebuild`）、`SquareDisplayConduit.cs`、`SquareMouseCallback.cs`、`SquareEditSession.cs`。
  - 历史与持久化：`SquareDefinition.cs`、`SquareHistoryHandler.cs`、`FreeformSquareCommand.cs`、`FreeformSquareEditCommand.cs`、`FreeformBlendPlugin.cs`。
- **测试（`tests/FreeformBlend.Core.Tests/SquareSolverTests.cs`）**：全量 360/360 单元测试通过。

---

## 2. Phase 2 高阶扩展需求清单

### 2.1 [P1] Implied Tangent / Implied Curvature（对称面隐含连续性）
- **Alias 对应功能**：Continuity 下拉框新增 `Implied Tangent (G1)` 与 `Implied Curvature (G2)`，用于位于对称平面（如汽车中线 XZ/YZ 平面）上、无邻接支撑面的边界。
- **核心需求**：
  1. 允许用户指定或自动识别对称平面（默认支持 World XZ / YZ / XY 或自定义平面，优先复用 `FreeformSymmetryAlign` 已有对称面检测与参数模型）。
  2. 对标记为 `Implied Tangent` 的边：强制该边跨向切矢垂直于对称平面（等效无支撑面 G1）。
  3. 对标记为 `Implied Curvature` 的边：在垂直对称面基础上进一步约束曲率对称条件（二阶导法向/对称分量匹配）。
- **涉及模块**：
  - `SquareModels.cs`（扩展 `SquareEdgeContinuity` 或增加对称面配置字段）
  - `SquareSolver.cs`（在 SPD 线性/GN 方程组中装配对称面法向约束）
  - `SquareDefinition.cs` / `FreeformSquareDialog.cs` / `SquareDisplayConduit.cs`
- **验收标准**：镜像生成的对称曲面在中心线上无折痕、Zebra 条纹平滑穿过中线，且 G1/G2 诊断达标。

### 2.2 [P1] 逐边视口切矢缩放手柄（Per-Edge Viewport Tangent Scale Arrows）
- **Alias 对应功能**：在视口中每条 G1/G2 边界中点附近显示可拖拽的蓝色切矢比例箭头（Tangent Scale / Form Factor）。
- **核心需求**：
  1. 为 4 条边界增加独立的 `Edge1..4 TangentScale`（默认 `1.0`，建议范围 `0.1..3.0`）。
  2. 在 `SquareDisplayConduit` 中绘制可交互蓝箭头，在 `SquareMouseCallback` 中支持鼠标按下拖拽实时更新对应边的第 2 排 CV 切矢长度比例，松手记入单步 Undo。
  3. 仅调节切矢长度比例，不破坏 G1 切平面与 G2 曲率连续性。
- **涉及模块**：
  - `SquareModels.cs` / `SquareSolver.cs`（接入 `InwardAnchor` / `Collinear` / `Cubic` ribbon 长度缩放）
  - `SquareDisplayConduit.cs` / `SquareMouseCallback.cs` / `SquareEditSession.cs` / `SquareDefinition.cs`
- **验收标准**：拖拽单边蓝箭头时曲面饱满度实时平滑变化，G1/G2 绿色达标状态保持稳定，支持 Ctrl+Z 撤销。

### 2.3 [P1] 局部范围端点拖拽（Partial / Sub-Range Boundary Trimming）
- **Alias 对应功能**：Square 的 `Partial` 选项，允许沿输入曲线/曲面边拖拽起止参数点，仅截取子区间参与构面。
- **核心需求**：
  1. 为每条边界增加 `StartParam` / `EndParam`（归一化 `[0.0, 1.0]`，默认 `0.0 / 1.0`）及启用开关。
  2. 在视口中渲染边界起止拖拽手柄，支持沿输入边滑动重采样；同时与自动角点相交修剪逻辑清晰区分优先级。
  3. 完整持久化至 `SquareDefinition`，确保 `FreeformSquareEdit` 与父级 History 重放时精确保持子区间。
- **涉及模块**：
  - `SquareBoundaryResolver.cs` / `SquareDefinition.cs`
  - `SquareDisplayConduit.cs` / `SquareMouseCallback.cs` / `FreeformSquareDialog.cs`
- **验收标准**：拖拽端点后曲面实时按子区间重建，提交后可通过 `FreeformSquareEdit` 再次调整起止位置。

### 2.4 [P2] 三边退化曲面（3-Sided / Degenerate Square）
- **Alias 对应功能**：仅拾取 3 条边界自动生成带 1 条退化奇异边的 3 边 Square 补面（或 4 边中 1 条退化为点）。
- **核心需求**：
  1. `BoundaryPickerHelper` 支持拾取 3 条边界后回车确认，自动补齐第 4 条退化零长边。
  2. `SquareSolver.cs` 针对零长退化边做好数值保护（跳过零长边切矢除零、退化角点法向由邻边切矢外积稳定构造、避免退化点附近 CV 堆积反转）。
- **涉及模块**：
  - `BoundaryPickerHelper.cs` / `SquareBoundaryResolver.cs`
  - `SquareSolver.cs` / `SquareSolverTests.cs`
- **验收标准**：3 边闭环拾取可稳定生成有效封闭拓扑 NURBS 曲面，无 NaN/自交，且满足各非退化边的 G0/G1 连续性。

### 2.5 [P2] Custom（VSR 风格）手动 CV 拖拽编辑模式
- **参考复用**：直接复用本仓库 `FreeformSurfaceAlign` 已落地的 Custom CV 手动编辑架构（参考 Commit `8c3f408`）。
- **核心需求**：
  1. 在 `FreeformSquareDialog` 中增加 Custom 模式切换，允许用户在求解结果基础上直接拖拽内部自由 CV（UVN / 法向 / 切平面约束移动）。
  2. 拖拽过程中实时刷新四边连续性偏差梳与 Zebra/EMap 预览，且可一键还原回参数求解结果。
  3. 持久化 CV 偏移增量（`ManualCvOffsets`）以支持 `FreeformSquareEdit` 二次编辑。
- **涉及模块**：
  - `SquareEditSession.cs` / `SquareMouseCallback.cs` / `SquareDisplayConduit.cs` / `SquareDefinition.cs` / `FreeformSquareDialog.cs`
- **验收标准**：手动拖动内部 CV 时偏差梳与高光实时联动，Undo/Redo 与 Query Edit 完整保留手工调整结果。

---

## 3. 持续打磨与工程待办（Backlog）

- [ ] **复杂修剪边 G2 收敛强化**：针对大曲率扭曲修剪边 + 多段链选边界，研究在 Auto 单节点插点中引入曲率梯度加权与更稳健的二阶导初始猜测，进一步降低 G2 残差并减少所需跨度数。
- [ ] **G3 连续性评估（可选）**：按需评估是否在 `SquareEdgeContinuity` 中扩展 `G3`（当前 Phase 1 对齐 Alias Square 标准的 `Free / G0 / G1 / G2`）。
- [ ] **Rhino 3dm 回归测试场景库**：整理典型汽车/消费电子 A 面补面测试文件（纯未修剪面、多段修剪边、2 曲面边 + 2 自由曲线、大斜交角点 Collinear、Rebuild 对比）用于版本发布前回归验证。

---

## 4. 后续开发注意事项

1. **序列化向后兼容**：`SquareDefinition.ToDictionary` / `TryFromDictionary` 新增任何 Phase 2 字段时，必须提供安全的默认值（确保 Phase 1 已创建的 3dm 文件在 `FreeformSquareEdit` 和 `ReplayHistory` 中无损打开）。
2. **Rhino 9 编译锁提示**：执行 `dotnet build -c Release` 生成 `FreeformBlend.rhp` 前，需关闭正在加载该插件的 Rhino 9 进程以避免文件占用。
3. **测试覆盖**：所有核心求解器新增功能均需在 `tests/FreeformBlend.Core.Tests/SquareSolverTests.cs` 中补充对应数学与回归单元测试。

# FreeformExtend（Alias 2026 风格 Extend -> Along Edge）交付总结与架构记录

> **文档状态**：Phase 1 已交付验收  
> **核心基线 Commit**：`4273ec1` (`feat(extend): add Alias-style FreeformExtend (Along Edge, In-Place) command`)、`de3b0d8` (`perf(extend): always defer live Brep sync until drag release even with Zebra/EMap`)  
> **参考规范**：Autodesk Alias 2026 — Object Edit > Extend (`Along Edge`)

---

## 1. 已交付能力与边界约定

- **命令入口**：`FreeformExtend`（仅原地 In-Place 修改，不写入构造历史，不设 `FreeformExtendEdit`，提交通过单个原子 `BeginUndoRecord("FreeformExtend")` 替换对象，依赖 Rhino 原生 `Ctrl+Z` 撤销）。
- **延伸范围**：聚焦 `Along Edge`（明确不含 `Linear`、`Extrapolate`、`Merge` 与自由曲线延展），仅接受单面未修剪 NURBS 曲面的自然等参边（`South / North / West / East`），自动拒收修剪边、退化奇异极点边与多面拼接体（Polysurface）。
- **正向延长与负向缩短**：
  - 两端角点支持**独立自由正负组合**（允许一端正延、另一端负缩），仅保留各自 `-95%` 安全防反转下限；
  - 支持 `Distance`（当前模型线性单位）与 `Percentage`（相对原侧边弧长百分比）切换。
- **调斜与中间手柄（Mid）平移**：
  - 单条非周期边显示亮绿边界与 3 个 Alias 风格双箭头手柄（中部蓝/白 + 两端角点蓝/白，悬停金黄，拖拽显示实时数值标签，`Ctrl` 0.15x 精细拖拽）；
  - 调斜后拖动中间手柄或在面板 `Mid` 模式下调整数值，统一按公共增量 `delta` 平移两端，触及任一端 `-95%` 下限时同步限制公共 `minDelta`，确保倾角严格保持、跨零零跳动。
- **多边链选与连续性检查**：
  - `Chain Select` 自动链选 G1 切向连续的自然曲面边并同步等比延展（多边及周期面仅显示中部等比手柄）；
  - `Inter Continuity Check` 自动识别相邻延伸曲面共享侧边，评估 G0 / G1 / G2 并在视口绘制绿色（达标）/ 黄色（不达标）连续性徽章。

---

## 2. 模块清单

- **Core 纯 NURBS 求解器（`src/FreeformBlend.Core/Extend/`，零 RhinoCommon 依赖）**：
  - `ExtendModels.cs`：参数、手柄、度量模式、求解结果与接缝连续性数据结构。
  - `ExtendAlongEdgeSolver.cs`：`ExtendPreparedSurface` 预计算缓存、`PinnedEndFitOperator` 端锁最小二乘伪逆矩阵、单跨 de Casteljau / 多跨起始跨多项式外推 / 多跨 Boehm 节点裁切 1D 精确算子，以及不等距表面投影重映射求解器。
  - `ExtendInterContinuityEvaluator.cs`：多面共享侧边 G0 / G1 / G2 连续性评估。
- **Rhino 9 集成与交互（`src/FreeformBlend.Rhino/`）**：
  - `Commands/FreeformExtendCommand.cs`
  - `Geometry/ExtendGeometryBridge.cs`、`Geometry/ExtendSolveService.cs`
  - `Interaction/ExtendDisplayConduit.cs`、`Interaction/ExtendMouseCallback.cs`、`Interaction/ExtendEditSession.cs`
  - `UI/FreeformExtendDialog.cs`、`FreeformBlendPlugin.cs`（`ExtendPref.*` 轻量 UI 偏好持久化）
- **单元测试（`tests/FreeformBlend.Core.Tests/ExtendAlongEdgeSolverTests.cs`）**：
  - 31 项专项单测（全量测试 **460 / 460** 通过），覆盖单跨/多跨/有理正延负缩、梯形连续 4 次不等距延展直边保直（`< 1e-9`）、双曲拱面自然曲率外推与枢轴锁定、异号正延负缩、`Distance / Percentage`、`-95%` 钳制及多面 `Inter Continuity Check`。

---

## 3. 关键工程与性能优化沉淀

1. **拖拽 60fps 三层优化**：
   - **Core 预计算**：会话初始化时缓存规范化曲面、侧边曲线与弧长，并在首次不等距拖拽时预计算 U/V 端锁最小二乘投影矩阵，网格采样采用无导数纯位置求值 + 相邻样本热启动投影；
   - **拖拽与 RhinoDoc 彻底解耦**：拖拽期间（无论是否开启 Zebra/EMap）始终隐藏实时预览 Brep，由 Conduit 绘制 16×16 轻量着色网格（继承原物体显示颜色）与折线边（16ms 节流，零 `doc.Objects.Replace` / RenderMesh 重建），松手后一次性同步真实 Brep 并刷新分析网格；
   - **轻量 WPF 数值同步**：拖拽节流帧内仅调用 `SyncDragValuesOnly` 更新数值与滑条，避免高频触发完整 WPF 控件布局重算。
2. **后续可选扩展（Backlog，按需启动）**：
   - 自由曲线（Curve）端点 `Along Edge` 延展/缩短；
   - 视口捕捉（按住快捷键吸附到控制点 / 参考曲线 / 网格）。

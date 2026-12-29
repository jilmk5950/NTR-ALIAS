# FreeformRail（单轨 / 双轨扫掠曲面）需求与演进路线图

> **文档状态**：Phase 2 进行中（Phase 1、`P2-S1` `2+` 多截面、`P2-S2` `Curve Segments` 已交付验收；下一步 `P2-S3` `View` 投影平面扫掠）  
> **参考规范**：Autodesk Alias 2026 — Surfaces > Swept Surfaces > Rail（`GUID-C4F46F9E-6B57-4012-A4D5-2D74719F8322`）

---

## 1. 产品定位与已确认设计决策

`FreeformRail` 面向 A 级曲面建模中的 **Mono-Rail（单轨）与 Bi-Rail（双轨）扫掠/混接曲面** 场景，将 `1`、`2` 或 `2+` 条 Generation Curves（截面/生成曲线）沿 `1` 或 `2` 条 Rail Curves（导轨/路径曲线）扫掠生成高质量纯非有理 B 样条曲面，并与本插件既有的 `FreeformSquare` / `FreeformBlend` / `FreeformDraft` 体系共享统一的交互、预览、诊断与历史持久化体验。

以下为用户已明确确认的核心设计决策（全阶段遵循，未经确认不得变更）：

1. **命令入口与分组**：
   - 命令名：`FreeformRail`（创建）与 `FreeformRailEdit`（Query Edit 查询编辑）；
   - 工具栏短名：`Rail`，归入 `surface-create`（曲面创建）分组。
2. **统一参数化方向约定**：
   - **U 方向 = 沿 Rail（导轨）方向**（`u ∈ [0, 1]`，从 Gen 1 端指向 Gen 2 端 / 导轨起止方向）；
   - **V 方向 = 沿 Generation（截面）方向**（`v ∈ [0, 1]`，从 Rail 1 端指向 Rail 2 端 / 截面起止方向）；
   - 与插件内 `FreeformBlend` / `FreeformDraft` 脊线为 U、断面为 V 的习惯保持完全一致。
3. **纯非有理表达与精简交互工作流**：
   - 全部输出曲面统一为 **纯非有理多项式 B 样条（Non-Rational B-Spline，所有控制点权重恒为 `1.0`）**；
   - 遵循统一 **先弹浮动面板、后选物件（`PreSelectionHost`）** 的预选工作流，选线前即可直接在面板预设 `Gen Curves` / `Rail Curves` 数量与参数；
   - 采用零 Undo 污染的实时预览（`LivePreviewObjectHelper`）与显式提交/编辑，**明确不引入** `Auto Update`、`Create Metadata` 等冗余开关。
4. **核心两阶段数学架构**：
   - **阶段 A — 扫掠运动学初值网构造（`RailSweepBuilder`）**：按 Mono-Rail（RMF 无扭转 `Natural` / `Parallel` / `View` / `Spine`、`Fixed Curve`、`Rotate/Scale Xform`）或 Bi-Rail（`Scale` / `Non-Prop Scale` / `Rotate no-Trim` / `Rotate & Trim`、`Proportional`）与多截面混接（`Gen. Blend Value`）构造严格保形的张量积 B 样条初值控制网 $S_0(u,v)$；
   - **阶段 B — 边界连续性与结构精修（`RailSolver`）**：以 $S_0(u,v)$ 为相对正则锚点，通过耦合 SPD + Damped Gauss-Newton 约束优化施加各激活边界（2～4 条）的 `G0 / G1 / G2` 与 `Collinear` 约束，并支持 `Explicit Control` 与 Auto 逐次单节点插点（`Max. New Spans` + `Insert at Midpoint`）。

---

## 2. 分阶段路线图

### 2.1 Phase 1 [已交付 — Core MVP：`1/2 Gen × 1/2 Rail` + 完整连续性与历史闭环]
- **核心目标**：覆盖日常 85%+ 的 A 面单轨/双轨扫掠需求，打通预选面板 → 分步拾取 → 扫掠与连续性耦合求解 → 实时预览与诊断 → History 重放与 Query Edit 的完整闭环。
- **核心能力**：
  1. **输入组合与预选交互**：
     - 支持 `Generation Curves = 1 / 2` × `Rail Curves = 1 / 2`（`1G1R`、`2G1R`、`1G2R`、`2G2R` 四种核心模式）；
     - 面板先弹出，可在选线前动态切换 Gen/Rail 数量；通过 `BoundaryPickerHelper` 支持 `ChainEdges` / `AutoCOS` / `PickSupport` 与编号色标高亮。
  2. **拓扑解析与容差诊断（`RailBoundaryResolver`）**：
     - 自动计算 Gen 与 Rail 交点/最近点、检测 Bi-Rail 未相交错误、自动统一双轨同向与截面起止走向、对超长越界边段进行精确起止截断；
     - 检测 **10× 严容差角点 Warning Arrow** 并支持右键查看角点边界偏差。
  3. **纯 C# 核心求解器（`src/FreeformBlend.Core/Rail/`）**：
     - **Mono-Rail（1 Rail）**：`Natural`（无扭转 RMF）与 `Parallel` 扫掠模式、`Sweep Pivot = Closest`、`Fixed Curve (Rail / Gen)`、`1 Gen` 的 `Rotate Xform / Scale Xform`、`2 Gen` 的 `Blend Control (Gen. Blend Value ∈ [0, 1])`；
     - **Bi-Rail（2 Rails）**：`Transform Control = Scale / Non-Prop Scale`、`Sweep Mode = Proportional`（开启 Rebuild 时按主轨比例重参数化）、`2 Gen` 的 `Gen. Blend Value`；
     - **通用边界连续性与结构控制**：动态 2～4 行 `Continuity Table`（`Gen 1 / Gen 2 / Rail 1 / Rail 2`，支持 `Free / G0 / G1 / G2`、`Collinear`、`Rebuild` 及点击表头一键批量操作）、`Explicit Control`（U/V 阶数 1–9、跨数 1–32）与 Auto 单节点插点（`Max. New Spans` + `Insert at Midpoint`）、`FairingWeight`。
  4. **视口操纵、持久化与工程规范**：
     - `FreeformRailDialog`（8pt 紧凑布局、按模式动态显隐专属区段、`NumericStepper` 500ms 键盘防抖与 `FlushPendingEdits()`）；
     - `RailDisplayConduit`（边界色标、可点击连续性药丸、偏差梳、橙黄 CV 控制网、角点 Warning Arrow）与 `RailMouseCallback`（药丸点击、右键 Warning Arrow 查偏差、短按右键确认）；
     - `RailEditSession`（`LivePreviewObjectHelper` 保留 Zebra/EMap、64 步 `SessionUndoStack`、关窗 `CancelAndClose()` 兜底清理预览）；
     - `RailDefinition` + `RailHistoryHandler`（`UserDictionary` + `OwnerObjectId` 防复制串链 + 原生 `ReplayHistory`）+ `FreeformRailCommand` / `FreeformRailEditCommand` + SVG/RUI/Workbench 接入。
- **验收标准**：
  - `RailSolverTests` 全面覆盖 4 种模式、Natural/Parallel、Scale/Non-Prop Scale、Rotate/Scale Xform、Gen Blend Value、G0/G1/G2 连续性、Collinear、Rebuild、Explicit 与 Auto 加密，全部纯非有理权重 `1.0`；
  - `FreeformBlend.sln` Release 构建 0 Errors / 0 Warnings 且全量单元测试通过；
  - Rhino 9 中预选工作流、实时 Zebra/EMap、右键确认、多位数输入防抖、Query Edit 与父级 History 自动重放均正常工作。

### 2.2 Phase 2 [当前阶段 — 中阶造型增强：`2+` 多截面 + `Curve Segments` + `View` 扫掠 + 刚体双轨旋转]
- **P2-S1 — `2+` 多截面（Multi-Generation Curves）** [已完成]：
  - 支持顺序拾取 ≥3 条截面并回车/`Go` 确认（支持 `Undo` 与点击反选取消），自动按轨线参数排序并校验乱序/交叉；
  - 支持 `Rebuild Interior Gen. Curves` 与沿轨多截面全局 C² B 样条插值 + 内截面 G0 耦合精修（兼容 1 Rail 与 2 Rails，斜交双轨 PCHIP 参数同步）。
- **P2-S2 — `Curve Segments` 局部范围裁剪（仅 `1 Gen`）** [已完成]：
  - 复用 `CurveDragOsnapHelper` 与 `ConduitPrimitives.DrawAliasBlueDoubleArrow`，在视口提供沿 Rail 1/2（Bi-Rail）或 Rail 1 + Gen 1（Mono-Rail）的蓝色双向滑动起止箭头与面板滑块/防抖输入框同步；
  - 支持 Mono-Rail `Gen 1` 沿满轨 RMF/Parallel 刚体平移与保留原枢轴偏移、起点截断自动降级为 `Free`（尾端截断保留 G1/G2 约束），完整持久化至 `RailDefinition`。
- **P2-S3 — `View` 投影平面扫掠（Mono-Rail & Bi-Rail）**：
  - 复用 `AlignVectorHelper`，支持 `XY / XZ / YZ / Active / User Vector (X,Y,Z)` 投影旋转平面。
- **P2-S4 — Bi-Rail 刚体旋转控制（`Rotate no-Trim` & `Rotate & Trim`，仅 `1 Gen`）**：
  - `Rotate no-Trim` 保持截面刚体长度绕 Rail 1 旋转贴合 Rail 2；
  - `Rotate & Trim` 在每站精确子曲线裁切重建至 Rail 2 边界，产出自然未修剪非有理曲面。

### 2.3 Phase 3 [高阶扩展 — `Spine` 脊线 + 可视化 `Sweep Pivot` + 对称隐含连续性 + 多面/Bézier]
- **P3-S1 — `Spine` 脊线驱动（Mono-Rail）**：拾取第 3 条 Spine 曲线驱动截面逐站标架（短于 Rail 时线性延展），完整接入 History 联动。
- **P3-S2 — 可视化 `Sweep Pivot`（`On Curve` / `Off Curve`，Mono-Rail）**：视口可拖拽 Gen / Rail 双枢轴定位器，联动 `Fixed Curve` 实时调整附着位置。
- **P3-S3 — `Implied Tangent / Implied Curvature`**：与 `FreeformSquare` Phase 2 共建对称面隐含连续性基础设施（复用 `FreeformSymmetryAlign` 平面定义），支持无支撑中线自由曲线的隐含 G1/G2 约束。
- **P3-S4（可选）— `Multiple Surfaces / Bezier Surfaces` 与 `G3`**：面对多段链选导轨时按接缝分治输出多块单跨 Bézier 曲面并自动成组（Option A），以及按需评估 `G3` 连续性。

---

## 3. 工程约束与兼容性要求

1. **向后兼容序列化**：后续 Phase 2/3 在 `RailDefinition` 中扩展字段（如多截面列表、`CurveSegments`、`ViewPlane`、`Spine`、`SweepPivot` 等）时，必须提供安全默认值，确保 Phase 1 创建的 `.3dm` 文件在 `FreeformRailEdit` 与 `ReplayHistory` 中无损打开。
2. **Rhino 交互三大强制防坑清单**：
   - `RailMouseCallback` 必须接入 `RightClickConfirmTracker` 拦截短按右键确认；
   - `FreeformRailDialog` 中所有支持多位数输入的 `NumericStepper` 必须接入 500ms 键盘防抖计时器与 `FlushPendingEdits()`；
   - `_dialog.Closed` 必须调用 `CancelAndClose()` 且 `Cleanup()` 兜底移除临时预览对象。
3. **代码与测试规范**：Core 层保持零 RhinoCommon 依赖并覆盖充分数学单测；代码注释与 Git 提交信息统一使用英文，中文仅用于用户文档与沟通。

# FreeformFillet Phase 2（高阶扩展）需求与待办文档

> **文档状态**：已确认路线图（S1 启动中）  
> **Phase 1 基线 Commit**：`5de43b7` (`feat(fillet): add Alias-style FreeformFillet command and planar Connect flow control`)  
> **参考规范**：Autodesk Alias 2026 — Surfaces > Surface Fillet

---

## 1. Phase 1 已完成基线（架构衔接参考）

Phase 1 已完整落地 Alias 风格两面组自由倒角（`FreeformFillet` / `FreeformFilletEdit`）完整闭环，并已完成评审后关键架构打磨，后续 Phase 2 扩展均基于以下模块演进：

- **核心求解（`src/FreeformBlend.Core/Fillet/`、`src/FreeformBlend.Core/Solver/`）**：
  - `FilletModels.cs` / `FilletSectionSolver.cs`：纯 C# 断面求解与曲率评估引擎，支持 `Radius` / `Arc/Chord` / `Existing Theoretical` 三种构造类型；支持 `G0 Chamfer`（含 Crown 拱高/形状/偏心）、**非有理 5 阶 `G1 Circular`**（已彻底移除有理 2 阶权重表达，统一为纯非有理多项式 B 样条曲面，为 Phase 2 曲率混合与可控精修打下基础）、`G1 Tangent`、`G2 Curvature`、`G3 Curvature`（支持 `Both / Side 1 / Side 2` 连续性分配）；支持 `Form Factor`、`Use Minimum Radius` 自动最小半径保护、`Variable Fillets`（PCHIP 保形插值）、`Modify Range`、`Explicit Control`、`Single / Multiple / Bezier Surfaces` 输出及 `Cross-Section Curvature Comb` 断面曲率梳计算。
  - `EdgeAligner.cs` / `SingleSpanBlendSolver.cs`：与 `FreeformBlend` 共享的 Flow Control 边界对齐内核，跨 `FreeformFillet` 与 `FreeformBlend` 统一实现**严格平面 `Connect`** 端点断面约束（端点剖面严格共面且不破坏精确 G1/G2/G3 连续性）。
- **Rhino 集成与交互（`src/FreeformBlend.Rhino/`）**：
  - 轨道与拓扑：`Geometry/FilletSurfaceSetResolver.cs`（多面 G1 连续链拾取与**精确接缝分割 Exact Seam Splitting**）、`Geometry/FilletRailSolver.cs`（含**边界直达式 `Edge Align`** 轨道延展、三种构造模式及可变半径轨道求解）、`Geometry/FilletSolveService.cs`、`Geometry/RhinoSurfaceBuilder.cs`。
  - 面板与视口交互：`UI/FreeformFilletDialog.cs`、**与 `FreeformBlend` 完全统一的 Flow Control**（起止端 5 模式 `Default / Edge Align / Connect / Extend / Perpendicular` + 内部流向 `Free / Default / Edge Align / Connect / Perpendicular`）、`Interaction/FilletDisplayConduit.cs`（含**可点击 3D Start/End Flow 徽章**、断面曲率梳与连续性偏差梳）、`Interaction/FilletMouseCallback.cs`、`Interaction/FilletEditSession.cs`。
  - 历史与持久化：`Persistence/FilletDefinition.cs`、`Persistence/FilletHistoryHandler.cs`（具备 **3 层 COS / Auto-Trim History 防递归保护机制**，结合未修剪父面快照、原生历史暂挂与延迟空闲同步，确保父面重修剪绝不触发 `ReplayHistory` 死循环）、`Persistence/BlendHistoryManager.cs`、`Commands/FreeformFilletCommand.cs`、`Commands/FreeformFilletEditCommand.cs`、`FreeformBlendPlugin.cs`。
- **测试与验证资产**：
  - `tests/FreeformBlend.Core.Tests/FilletSolverTests.cs`：基线 `5de43b7` 全量 **377/377** Core 单元测试通过。
  - `docs/FreeformFillet-TestScene.3dm`、`docs/FreeformFillet-Phase1-Manual-Test-Plan.docx`、`docs/FreeformFillet-Phase1-Manual-Test-Plan-v2.docx`：Phase 1 标准 3D 回归测试场景与手工验收计划。

---

## 2. Phase 2 确认路线图与高阶扩展需求清单

### 2.1 S1 [P0 — 启动中] 非对称控制 `Bias`（接触线比例）与 `Lead`（非对称肩部/切矢比例）
- **Alias 对应功能**：Surface Fillet 的非对称接触宽度比例（`Bias`）与非对称肩部饱满度/切矢比例（`Lead`），用于在两侧父面曲率差异较大或造型需要偏置视觉重心时，精细调整接触线位置与过渡肩部形态。
- **核心需求**：
  1. **参数模型扩展**：在 `FilletParameters` 中新增 `Bias`（默认 `1.0`，范围 `[0.20, 5.00]`）与 `Lead`（默认 `1.0`，范围 `[0.20, 5.00]`），以及 `SupportsLead` 属性（仅对 `G1Tangent`、`G2Curvature`、`G3Curvature` 生效；`Bias` 对所有构造与断面模式生效）。
  2. **`Bias` 全构造模式轨道求解**：采用对称缩放因子 $s_1 = \sqrt{\text{Bias}}$、$s_2 = 1 / \sqrt{\text{Bias}}$（满足 $s_1 / s_2 = \text{Bias}$ 且 $s_1 \cdot s_2 = 1$，`Bias > 1` 展宽 Side 1 / 收窄 Side 2）：
     - `TangentLength`：按 `len1 = L * s1`、`len2 = L * s2` 沿理论交点切向步进并在切平面上精化接触点。
     - `ChordalLength`：在牛顿残差中以加权法向约束 `(P2 - P1) · (N1 * s1 + N2 * s2) = 0` 保证任意夹角及曲面上精确满足 $d_1 / d_2 = \text{Bias}$ 且弦长严格等于目标值。
     - `Radius / TangentOffset / CenterRadius`：当 `|Bias - 1.0| > 1e-5` 时先由对称滚球解获得理论交点与基准切臂距离，再按 `s1 / s2` 缩放目标距离并在父面上精化投影（覆盖锐角、直角与钝角且不翻转），并与 `CenterRadius` 迭代联动。
     - 当 `Bias == 1.0` 时严格走既有路径，保证**零几何回归**。
  3. **`Lead` 非对称肩部断面求解**：在 `FilletSectionSolver` 断面控制点/切矢权值分布中按 `Lead` 比例调节 Side 1 与 Side 2 的肩部切矢长度与控制多边形饱满度，同时保持精确的 G1/G2/G3 连续性及严格平面 `Connect` 约束；当 `Lead == 1.0` 时与基线结果完全一致。
  4. **UI 与持久化**：在 `FreeformFilletDialog` 中紧邻 `Form Fact.` 下方增加 `Bias` 与 `Lead` 控件行，滑块采用以 `1.00` 为中点（滑块 `0`）的对称对数映射（`[-100..+100] <-> [0.20..5.00]`），注册进 `_allSteppers` 并接入 `SyncFromDefinition` / `ReadFromControls` / `Defaults`；完整接入 `FilletDefinition` 序列化与 `FreeformBlendPlugin` 用户偏好持久化。
- **涉及模块**：
  - `src/FreeformBlend.Core/Fillet/FilletModels.cs` / `FilletSectionSolver.cs`
  - `src/FreeformBlend.Rhino/Geometry/FilletRailSolver.cs`
  - `src/FreeformBlend.Rhino/Persistence/FilletDefinition.cs` / `FreeformBlendPlugin.cs`
  - `src/FreeformBlend.Rhino/UI/FreeformFilletDialog.cs`
  - `tests/FreeformBlend.Core.Tests/FilletSolverTests.cs`
- **验收标准**：
  - `Bias = 1.0`、`Lead = 1.0` 时所有既有测试与断面几何输出相对基线 `5de43b7` 零回归。
  - `Bias != 1.0` 在 `Radius / TangentOffset / CenterRadius / ChordalLength / TangentLength` 全部模式下稳定收敛，两侧接触距离比例单调符合 `Bias` 方向。
  - `Lead != 1.0` 在 `G1Tangent / G2Curvature / G3Curvature`（含平面 `Connect`）下保持 G1/G2/G3 连续性达标且无控制点反转。
  - 滑块中点精确对应 `1.00`，支持多位数键盘输入、`Defaults` 一键重置及 `FreeformFilletEdit` / History 完整持久化回放。

### 2.2 S2 [P0] `G2 Curvature/Arc`（非有理圆弧核心 + G2 渐变肩部混合断面）
- **Alias 对应功能**：Alias Surface Fillet 中兼顾“圆弧等半径视觉核心”与“双侧 G2 曲率平滑过渡肩部”的混合断面能力，直接受益于 Phase 1 将 `G1 Circular` 升级为**非有理 5 阶 B 样条**的统一架构。
- **核心需求**：
  1. **纯非有理混合断面数学构造**：在 `FilletSectionType`（或对应断面模式）中新增 `G2 Curvature/Arc` 选项，全程保持纯非有理多项式 B 样条表达（不引入有理权重），默认采用适配合理阶数（如 5 阶或 7 阶单跨/可控跨度）以兼顾圆弧区平坦曲率与边界 G2 自由度。
  2. **圆弧核心 + G2 肩部过渡**：断面中心区域贴合恒定半径圆弧（曲率梳顶部呈平缓圆弧平台，避免常规纯 G2 断面中峰过尖或过平），两侧肩部通过光滑曲率渐变区精确匹配父面 G2（同时兼容 `CurvatureSides`、`Bias`、`Lead` 与 `Form Factor` / 核心占比调控）。
  3. **全工作流兼容**：无缝支持 `Radius / TangentOffset / CenterRadius / ChordalLength / TangentLength`、`Use Minimum Radius`、`Variable Fillets`、`Flow Control`（含严格平面 `Connect` 与边界直达 `Edge Align`）以及 `Explicit Control` / `Bezier Surfaces`。
- **涉及模块**：
  - `src/FreeformBlend.Core/Fillet/FilletModels.cs` / `FilletSectionSolver.cs`
  - `src/FreeformBlend.Rhino/Geometry/FilletRailSolver.cs` / `FilletSolveService.cs`
  - `src/FreeformBlend.Rhino/Persistence/FilletDefinition.cs` / `FreeformBlendPlugin.cs`
  - `src/FreeformBlend.Rhino/UI/FreeformFilletDialog.cs`
  - `tests/FreeformBlend.Core.Tests/FilletSolverTests.cs`
- **验收标准**：
  - 断面曲率梳呈现清晰的“中心平顶圆弧核 + 双侧平滑 G2 过渡肩部”特征，曲率变化无振荡或反弯。
  - 双侧 G0/G1/G2 连续性误差达标，生成曲面为纯非有理 NURBS（所有控制点权重均为 `1.0`）。
  - 与 `Bias / Lead`、`Variable Fillets`、平面 `Connect` 及 History 重放完全兼容。

### 2.3 S3 [P1] 闭合循环倒角、交互增强与 Polysurface 深度强化
- **核心需求**：
  1. **闭合循环倒角（Closed / Periodic Loop）**：
     - 在 `FilletSurfaceSetResolver` 与 `FilletRailSolver` 中自动识别封闭循环输入面链与闭合轨道，生成 U 向周期闭合（Periodic）连续倒角曲面，彻底消除首尾接缝处的 G1/G2 折痕。
     - 闭合状态下自动收敛开放端参数（屏蔽/禁用不适用的 Start/End Flow 3D 徽章与 `Modify Range` 越界行为），并在 `FilletDefinition` 中记录闭合拓扑状态。
  2. **Variable Fillets 沿脊线拖拽 U 位置**：
     - 在 `FilletDisplayConduit` 与 `FilletMouseCallback` 中为每个可变半径站（`VariableFilletStation`）提供沿倒角脊线拖拽 `ParamU` 位置与半径值的直接视口手柄。
     - 拖拽期间实时按 `ParamU` 排序防重叠、刷新 PCHIP 插值曲面与半径标签，松手写入单步 Undo，并与 `FreeformFilletDialog` 列表双向同步。
  3. **Curvature Comb 最小半径高亮**：
     - 直接利用 `FilletSolveResult.MeasuredMinRadius` 与 `MeasuredMinRadiusU`，在视口曲率梳及脊线对应位置高亮标注全局最小曲率半径极值点、极值矢量与实测半径数值标签。
     - 当启用 `Use Minimum Radius` 且出现自动调整（`MinRadiusAdjusted`）或无法满足目标（`!MinRadiusAchieved`）时，以醒目告警颜色提示极值位置。
  4. **Polysurface 局部面 Auto Trim 与多步 History 强化**：
     - 将 Phase 1 的单面父级 Auto Trim 能力扩展至多重曲面（Polysurface）局部选中面：基于 COS 精确裁剪目标子面并重组有效 Brep 拓扑，保留未参与倒角的其余子面与原始边缘连接性。
     - 强化多步级联 History（例如倒角结果再作为后续倒角/混接输入，或多重曲面连续修剪回放），沿用并加固 3 层 COS / Auto-Trim 防递归保护，确保父面拓扑变动后子对象稳定更新、无索引漂移或递归循环。
- **涉及模块**：
  - `src/FreeformBlend.Core/Fillet/FilletSectionSolver.cs` / `FilletModels.cs`
  - `src/FreeformBlend.Rhino/Geometry/FilletSurfaceSetResolver.cs` / `FilletRailSolver.cs` / `FilletSolveService.cs`
  - `src/FreeformBlend.Rhino/Interaction/FilletDisplayConduit.cs` / `FilletMouseCallback.cs` / `FilletEditSession.cs`
  - `src/FreeformBlend.Rhino/Persistence/FilletHistoryHandler.cs` / `FilletDefinition.cs`
  - `src/FreeformBlend.Rhino/UI/FreeformFilletDialog.cs`
  - `tests/FreeformBlend.Core.Tests/FilletSolverTests.cs`
- **验收标准**：
  - 封闭环状实体/曲面组（如环形凸台或闭口边框）生成无缝周期闭合倒角，Zebra 条纹平滑绕环无断折。
  - 可变半径控制站可在视口沿脊线流畅拖动 U 位置与大小，支持 Ctrl+Z 单步撤销与 `FreeformFilletEdit` 再次调整。
  - 视口曲率梳准确高亮全局最小半径位置及数值，与 `MeasuredMinRadius` / `MeasuredMinRadiusU` 一致。
  - Polysurface 局部面 Auto Trim 后生成有效闭合/开放 Brep（无坏面与裂边），父级修改后多步 History 稳定重放且不触发递归循环。

### 2.4 S4（原 S5）[P2 可选] Custom（VSR 风格）手动 CV 精修
- **参考复用**：直接复用本仓库 `FreeformBlend` 与 `FreeformSurfaceAlign` 已验证落地的 `CustomCvOffsets`（`CvOffsetEntry`）手动 CV 偏移架构与实时全局重匹配机制（Live Global G1/G2 Re-Match）。
- **核心需求**：
  1. 在 `FreeformFilletDialog` 中新增 Custom 手动精修开关，允许用户在参数求解结果基础上直接拖拽内部自由控制点（支持 UVN / 法向 / 切平面约束微调）。
  2. 拖拽过程中执行 **Live Global G1/G2 Re-Match**，在保留用户手动调型意图的前提下实时重匹配两侧父面 G1/G2 连续性，并同步刷新曲率梳、连续性偏差梳及 Zebra/EMap 实时预览；提供一键清空重置回纯参数结果。
  3. 完整持久化 `CustomCvOffsets` 至 `FilletDefinition`，在阶数/跨度变化时自动执行偏移重映射（Remap），保障 `FreeformFilletEdit`、Undo/Redo 与 History 重放保留手工精修增量。
- **涉及模块**：
  - `src/FreeformBlend.Core/Fillet/FilletModels.cs` / `FilletSectionSolver.cs`
  - `src/FreeformBlend.Rhino/Interaction/FilletEditSession.cs` / `FilletMouseCallback.cs` / `FilletDisplayConduit.cs`
  - `src/FreeformBlend.Rhino/Persistence/FilletDefinition.cs`
  - `src/FreeformBlend.Rhino/UI/FreeformFilletDialog.cs`
- **验收标准**：
  - 手动拖拽内部 CV 时高光与曲率梳实时联动，Live Global G1/G2 Re-Match 维持两侧边界连续性不退化。
  - Undo/Redo、`FreeformFilletEdit` 二次编辑与保存重载后完整保留手工偏移结果，一键重置可精确恢复参数解。

---

## 3. 明确排除 / 暂不纳入范围（Out of Scope）

- **原 S4 — Input Set 3（三面组输入集 / 三面角点联动倒角）**：经用户明确确认，**不纳入 Phase 2 规划（Explicitly Excluded / Not Planned）**。本命令聚焦两面组（Side 1 Pink + Side 2 Yellow）A 级自由倒角的精度、断面形态、非对称控制、闭合循环与交互深度打磨；后续迭代请勿重复提议在 `FreeformFillet` 中引入 Input Set 3。

---

## 4. 后续开发注意事项与发布前检查清单

### 4.1 工程与兼容性约束
1. **序列化向后兼容**：`FilletDefinition.ToDictionary` / `TryFromDictionary` 新增任何 Phase 2 字段（如 `Bias`、`Lead`、后续 `G2CurvatureArc` / 闭合拓扑标记 / `CustomCvOffsets` 等）时，必须提供安全的默认值（例如 `Bias = 1.0`、`Lead = 1.0`）与合法边界裁剪，确保基于 Phase 1 基线 `5de43b7` 创建的 `.3dm` 文件在 `FreeformFilletEdit` 和 `ReplayHistory` 中 100% 无损打开且几何零漂移。
2. **用户偏好兼容性**：`FreeformBlendPlugin` 中扩展 `ApplyFilletUserPreferences` / `SaveFilletUserPreferences` 时，须兼容老版本配置文件缺少新键的场景并回退至默认值。
3. **Rhino 9 编译锁提示**：执行 `dotnet build FreeformBlend.sln -c Release` 生成 `FreeformBlend.rhp` 前，需关闭正在加载该插件的 Rhino 9 进程以避免输出文件被占用。
4. **单元测试与注释规范**：所有 Core 求解器新增逻辑必须在 `tests/FreeformBlend.Core.Tests/FilletSolverTests.cs` 中补充数学与回归测试；源码注释与 Git 提交信息保持规范英文。

### 4.2 Release 构建与回归验证清单
- [ ] **核心单测通过**：执行 `dotnet test FreeformBlend.sln -c Release --no-build`，全部测试通过（以 Phase 1 基线 **377/377** 为下限持续递增），包含默认值零回归用例与各 Phase 2 阶段新增数学验收用例。
- [ ] **Release 零警告构建**：执行 `dotnet build FreeformBlend.sln -c Release` 达到 **0 Warnings / 0 Errors**，成功产出最新 `FreeformBlend.rhp`。
- [ ] **Phase 1 既有功能无回归**：在 Rhino 9 中使用 `docs/FreeformFillet-TestScene.3dm` 抽检确认：
  - `G0 Chamfer`（含 Crown）、非有理 5 阶 `G1 Circular`、`G1 Tangent`、`G2/G3 Curvature` 正常生成；
  - 统一 Flow Control（5 种端点模式 + 内部流向 + 3D Start/End 徽章点击）、边界直达 `Edge Align` 与严格平面 `Connect` 无回归；
  - 多面 G1 链接缝精确分割、COS / Auto-Trim 与 3 层防递归 Construction History 重放稳定无死循环。
- [ ] **历史 `.3dm` 兼容回放**：打开 Phase 1 保存的测试文件并执行 `FreeformFilletEdit` 及父面微调，验证新旧参数无缝反序列化与实时更新。

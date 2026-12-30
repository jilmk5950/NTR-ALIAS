# FreeformAcceleratedSurface（加速曲面）需求与演进路线图

> **文档状态**：Phase 1（Core MVP + Rhino 全链路集成）已交付，待综合验证  
> **参考规范**：Autodesk Alias 2026.1 — Surfaces > Accelerated Surface  
> **工具栏入口**：`AccSrf`（左键：`FreeformAcceleratedSurface` / 右键：`FreeformAcceleratedSurfaceEdit`）

---

## 1. 产品定位与已确认设计决策

`FreeformAcceleratedSurface` 面向 A 级曲面建模中的**特征线/边界渐进抬升（Accelerated Surface / Crowned Feature Lift）**场景：从支撑曲面（Parent `BrepFace`）上的输入边界或曲线出发，沿曲面测地偏移 `Length` 生成偏移边界曲线，并以指定的连续性（`G1 / G2 / G3`）与曲率加速因子（`Form Factor`）将曲面从偏移边界平滑抬升至输入曲线法向偏移 `Normal Distance` 处，输出纯非有理多项式 B 样条曲面。

以下为核心设计决策（全阶段遵循）：

1. **命令入口与多面输出模型**：
   - 命令名：`FreeformAcceleratedSurface`（创建）与 `FreeformAcceleratedSurfaceEdit`（查询编辑），工具栏简称为 `AccSrf`。
   - 多段输出复用 Option A（独立曲面 + 自动 Rhino Group），在各成员对象的 `UserDictionary` 中写入共享 `GroupFeatureId`、`MemberObjectIds` 与 `RhinoGroupIndex`，支持点击任意成员触发统一的 Query Edit 与联动 History 重放。
2. **修剪类型（`Trim Type`）**：
   - `Off`（**默认**）：不修改支撑曲面，仅输出加速曲面。
   - `Curves on Surface`：在支撑曲面偏移边界处生成并记录 COS 参考曲线。
   - `Automatic`：沿偏移边界曲线分割并自动裁剪支撑曲面，裁剪前记录 `PreTrimParentSnapshot`，支持切换回 `Off` / `Curves on Surface` 或重新求解时无损恢复原始未裁剪父曲面。
3. **默认参数与约束**：
   - `Length = 10.0`（偏移距离；仅当曲线两侧均在父面内部时支持负值翻边，边界边自动锁定朝面内偏移）。
   - `Normal Distance = 5.0`（输入边处沿法向抬升距离，支持负值）。
   - `Continuity = G2`（`G2 Curvature`，可选 `G1 / G2 / G3`）。
   - `Form Factor = 1.0`（合法范围 `[0.1 .. 2.0]`）。
   - `Explicit Control = false`（自动按容差搜索最简 U 向阶跨；开启后遵循 `UDegree [1..9]`、`USpans [1..32]`、`VDegree [MinimumVDegree..9]`、`VSpans [1..16]`）。
4. **`Form Factor` 语义（`[0.1 .. 2.0]`）**：
   - `Form Factor = 1.0`：V 向节点站点精确均匀分布。
   - `Form Factor > 1.0`：将内部控制站点向输入边（`v = 1`）平滑推移，表现为**前段更平缓、末端加速更紧凑**。
   - `Form Factor < 1.0`：将内部控制站点向偏移边界（`v = 0`）平滑拉近，表现为**更早起势、加速更柔和**。
   - 所有取值下均保持站点严格单调与数值安全间距，确保 `G2 / G3` 连续性稳定。
5. **纯非有理表达与精简工作流**：
   - 全部输出曲面统一为**纯非有理多项式 B 样条（`Weights == null`，所有权重为 `1.0`）**。
   - 历史记录采用 **Scheme A `Create History`**（带防递归保护）。

---

## 2. 分阶段路线图

### 2.1 Phase 1 [当前阶段 — Core MVP]
- **核心目标**：打通 `FreeformAcceleratedSurface` / `FreeformAcceleratedSurfaceEdit` 从支撑面拾取、测地偏移、连续性求解、Trim Type 管理到实时预览与 History 重放的完整闭环。
- **核心能力**：
  1. **纯 C# 核心求解引擎（`src/FreeformBlend.Core/AcceleratedSurface/`）**：
     - `AcceleratedSurfaceModels.cs` 与 `AcceleratedSurfaceSolver.cs`：零 RhinoCommon 依赖，严格输出非有理 B 样条。
     - `ComputeNormalizedVStations` 实现 `[0.1 .. 2.0]` 范围内的 `Form Factor` 站点分布。
     - `G1 / G2 / G3` 边界连续性约束与 `SingleSpanBlendSolver` / `ContinuityAnalyzer` 严格对齐；当 `ExplicitControl` 提升 `VDegree` 或 `VSpans` 时采用 1D 最小弯曲能量（二阶差分 SPD）求解自由内部行。
     - 支持 `SingleSurface`、`MultipleSurfaces` 拆分以及 `BezierSurfaces` 单跨分解。
  2. **Rhino 几何与偏移服务（`src/FreeformBlend.Rhino/Geometry/`）**：
     - `SurfaceOffsetCurveSolver.cs`：自适应短步测地推进与曲面回拉，输出 1-to-1 匹配的偏移边界与输入边采样；支持邻接外边界滑动（`Default / EdgeAlign`）、单/双侧可翻转向探测、切向反转及 2D UV 自交检测与越界警告。
     - `AcceleratedSurfaceSolveService.cs`：整合求解与 `ApplyParentTrims`（支持 `Off / CurvesOnSurface / Automatic` 及 `PreTrimParentSnapshot` 无损恢复）。
  3. **持久化、History 与交互（`src/FreeformBlend.Rhino/Persistence/`、`UI/`、`Interaction/`、`Commands/`）**：
     - `AcceleratedSurfaceDefinition.cs` 与 `AcceleratedSurfaceHistoryHandler.cs`：实现 `FreeformAcceleratedSurface.Definition.v1` 持久化与去重后的组级 History 更新。
     - 提供参数面板、视口操纵器（`Length`、`Normal Distance`、`Form Factor`、连续性药丸、起止 Flow 锚点）、实时预览与 `FreeformAcceleratedSurfaceEdit` 二次编辑。
- **验收标准**：
  - 核心求解器单测全量通过（平面 / 圆柱 / 双曲、负 `Normal Distance`、翻边、`Form Factor` 扫描、`Explicit Control` 与非有理不变量）。
  - 解决方案 Release 构建达到 0 Warnings / 0 Errors。
  - RUI 工具栏正确注册 `AccSrf`（17 按钮 / 28 宏 / 17 内嵌图标）并与 Workbench 清单一致。

### 2.2 Phase 2 [中阶增强]
- **核心能力**：
  1. **`Modify Range`**：单开链起止弧长范围裁剪与视口双向滑动箭头（接入 `CurveDragOsnapHelper`）。
  2. **跨面 `Add Surfaces`**：支持偏移边界跨越相邻支撑曲面继续测地推进与多面联合修剪。
  3. **`Project X / Y / Z / Vector`、`Interior Flow` 与偏差梳**：支持指定投影方向构造特征偏移、内部等参流向调控及实时曲率/连续性偏差梳显示。

### 2.3 Phase 3 [高阶扩展]
- **核心能力**：
  1. **可变多站 `Length` / `Normal Distance`**：支持沿输入链添加/删除控制站，独立调整各站偏移距离与法向抬升高度并保形插值。
  2. **G0 尖角链支持**：在 G0 转角处自动拆分并处理相邻加速曲面的角点过渡或求交裁剪。

---

## 3. 明确排除 / 暂不纳入范围（Out of Scope）

- **`Auto Update` / `Next` / `Create Metadata`**：不引入 Alias 遗留工作流按钮/开关，统一采用实时预览 + 显式提交/编辑的精简交互模型。
- **有理 NURBS 权重**：全阶段严格禁用非 `1.0` 控制点权重，保证与下游 `FreeformBlend` / `FreeformFillet` / `FreeformAlign` 管线完全兼容。

---

## 4. 验证检查清单

- [x] `FreeformBlend.Core.Tests`（含 `AcceleratedSurfaceSolverTests` 12/12）：**646 / 646** 全量通过（0 失败 / 0 跳过）
- [x] `FreeformBlend.sln` Release 构建：**0 个警告 / 0 个错误**（已生成 `FreeformBlend.rhp`）
- [x] SVG 图标已生成：`src/FreeformBlend.Rhino/Resources/Icons/FreeformAcceleratedSurface.svg`
- [x] 工具栏 RUI 已重新生成：`src/FreeformBlend.Rhino/Resources/FreeformBlend.rui`（17 buttons / 28 macros / 17 embedded icons）
- [x] Workbench 清单已登记：`tools/workbench-manifest.json`（`FreeformAcceleratedSurface` / `AccSrf`）
- [ ] Rhino 9 实机交互验收（拾取、偏移预览、`Form Factor` 手柄、`Trim Type` 切换/恢复、`FreeformAcceleratedSurfaceEdit` 与 History 重放）

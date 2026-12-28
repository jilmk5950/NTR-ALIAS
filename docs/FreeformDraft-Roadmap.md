# FreeformDraft（多面拔模曲面）需求与演进路线图

> **文档状态**：当前规划开发已全部收口（`Phase 1`、`Phase 2 S1/S2/S3`、`P3-S1`、`P3-S2` 已全部落地；`P3-S3` 拔模角诊断覆盖层经用户确认**暂不需要开发**）  
> **参考规范**：Autodesk Alias 2026 — Surfaces > Draft Surfaces > Multi-Surface Draft（`GUID-EAA705FC-F5B8-444C-A54D-EEDB027D64E5`）  
> **Phase 1 基线 Commits**：`26db8d2`（Phase 1 全链路 + 第一轮 10 项修复）、`2d1eb54`（先弹控制面板再拾取物体）、`ae83cdf`（P1 收口：T16/T18 + 多段/组合线默认 `Multiple Surfaces`）  
> **Phase 2 Commits**：`5c08d65`（`P2-S1 Crown`）、`1e3acdd`（`P2-S2 Trim Convert` 兼容 Crown 与 Bezier）、`9ab2bc1`（`P2-S3` 可变多站拔模）  
> **Phase 3 Commits**：`1ca0cfa`（`P3-S1` 批量非连通链与逐链翻转）、及本轮 `P3-S2 Modify Range`（记录 `P3-S3` 暂缓）

---

## 1. 产品定位与已确认设计决策

`FreeformDraft` 面向 A 级曲面建模中的**多面拔模（Multi-Surface Draft）与法兰延展（Flange）**场景，沿指定拔模方向（Pull Vector）与拔模角（Draft Angle）从曲面边缘或曲线链生成高质量、纯非有理 B 样条拔模曲面，并与本插件既有 `FreeformBlend` / `FreeformFillet` 体系共享统一的交互、预览与历史持久化体验。

以下为用户已明确确认的核心设计决策（全阶段遵循，未经确认不得变更）：

1. **命令入口与多面输出模型（Option A）**：
   - 命令名：`FreeformDraft`（创建）与 `FreeformDraftEdit`（查询编辑），工具栏入口为 `Draft`。
   - 多面输出采用**独立曲面 + 自动 Rhino Group（Option A）**：每条输入边/子段生成独立的单面 Brep，输出时自动归入同一个 Rhino Group，并在各成员对象的 `UserDictionary` 中写入共享的 `GroupFeatureId` 与 `MemberObjectIds` 列表，以支持点击任意成员触发统一的 Query Edit 与联动 History 重放。
2. **拔模模式切换开关（`Draft` Mode Toggle）**：
   - 面板提供 `True Mold Draft`（**默认**，真实模具脱模角：拔模方向在每点沿法向/切向投影严格满足相对脱模矢量的真拔模角）与 `Vector Tilt`（矢量倾角模式：直接按指定角度绕边切矢偏转拔模矢量）两种模式一键切换。
3. **Phase 1 纳入 G0 尖角链与基础 `Intersect Flanges`**：
   - 输入链支持含 G0 尖角的连续边链；在开启 `Intersect Flanges` 时，Phase 1 即提供相邻拔模面在 G0 角点处的线性延展、面面求交与自动裁剪（`DraftCornerIntersector`），求交失败或退化时安全回退保留未延展原面。
4. **纯非有理表达与精简工作流**：
   - 全部输出曲面统一为**纯非有理多项式 B 样条（Non-Rational B-Spline，所有控制点权重为 `1.0`）**。
   - **明确不引入** `Auto Update`、`Next`、`Create Metadata` 等冗余开关/按钮。
   - 历史记录采用 **Scheme A `Create History`**（轻量、确定性的单向父子关联与 Query Edit 持久化，不引入额外元数据节点）。

---

## 2. 分阶段路线图

### 2.1 Phase 1 [当前阶段 — Core MVP + G0 角点与 `Intersect Flanges`]
- **核心目标**：打通 `FreeformDraft` / `FreeformDraftEdit` 从拾取、求解、实时多面预览到提交成组与 History 重放的完整闭环。
- **核心能力**：
  1. **纯 C# 核心求解引擎（`src/FreeformBlend.Core/Draft/`）**：
     - 拔模方向与角度求解：支持 `True Mold Draft`（默认）与 `Vector Tilt` 双模式；支持轴向预设（`X / Y / Z` / 视图 / 拾取矢量）与反向翻转（Flip）。
     - 断面与曲面构造：按目标 `Length` 与 `Draft Angle` 生成纯非有理 B 样条拔模曲面，支持 U/V 阶数与跨数控制（Explicit Control）。
     - 链拓扑识别：自动识别输入边链中的 G1 光滑连续段与 G0 尖角节点，输出角点配对信息供 `Intersect Flanges` 使用。
  2. **Rhino 几何与角点求交（`src/FreeformBlend.Rhino/Geometry/` & `Shared/`）**：
     - `DraftCornerIntersector`：针对相邻拔模面在 G0 角点处沿 U 向线性延展（有界延展长度）、执行 `SurfaceSurface` 求交、选取最接近角点的交线并调用 `BrepFace.Split` 保留主体侧，退化/无交时安全回退并统计回退计数。
     - `MultiLivePreviewHelper`：支持多面 Brep 的零 Undo 栈污染实时预览，原地替换既有预览对象并增删差额，全程保留与继承 `VisualAnalysisMode`（Zebra / EMap / 曲率分析等）。
  3. **持久化、History 与交互（`src/FreeformBlend.Rhino/Persistence/`、`UI/`、`Interaction/`、`Commands/`）**：
     - 共享 `GroupFeatureId` + `MemberObjectIds` 的多面序列化与 Scheme A `Create History` 重放。
     - 面板参数同步、3D 拔模矢量与长度/角度视口手柄交互、单步 Undo 提交与 `FreeformDraftEdit` 二次编辑。
- **验收标准**：
  - 核心求解器单测全量通过，生成曲面全部为纯非有理 B 样条（权重恒为 `1.0`）。
  - `True Mold Draft` 与 `Vector Tilt` 在平面边、空间曲线边及曲率变化曲面边上角度误差达标。
  - G0 尖角链开启 `Intersect Flanges` 后生成干净闭合角点；退化角点安全回退不崩溃。
  - 实时预览零 Undo 污染，Zebra/EMap 分析模式跨参数拖动与提交后无缝保留。
  - `FreeformDraftEdit` 选中组内任意成员均可完整恢复全部参数与整组对象。

### 2.2 Phase 2 [中阶增强 — Crown + Trim Convert + 多站可变拔模]
- **核心目标**：补齐 Alias Multi-Surface Draft 的造型微调与变角度拔模能力。
- **核心能力**：
  1. **[已完成] P2-S1 — Crown（拱度控制）**：支持 `Off / Proportional / Absolute` 拱高、`Flip Crown`、`Shape`（饱满度，自动升为 3 阶单跨 V-Bezier）与 `Position`（峰值偏心 `[-1..+1]`），全程纯非有理表达，兼容 `Double Sided + Single Surface`（中线精确通过基底）并提供视口 Crown 拖拽箭头操纵器与完整持久化。
  2. **[已完成] P2-S2 — Trim Convert（裁剪转自然四边面，兼容 Crown）**：在 `Intersect Flanges` 角点求交裁剪后，支持基于 `DraftTrimConvertSolver` 的可分离 2D 边界锁定拟合法重建干净未修剪 4 边非有理 B 样条曲面（相邻角点共享交线达水密 G0，开启 `Crown` 时同步可用，失败安全回退至已裁剪 Brep）。
  3. **[已完成] P2-S3 — Shift+Click 可变多站手柄（Variable Multi-Station Manipulators）**：
     - 支持在视口中 **`Shift + Left-Click`** 沿输入链脊线添加控制站、`Shift + Left-Click` 或右键点击基点删除控制站（最少保留 2 站）。
     - 基点沿脊线拖拽集成 `CurveDragOsnapHelper`（读取 Rhino 全局 Osnap 设置，支持 `Alt` 临时屏蔽）；每站独立拖拽 `Length` 与旋转圆弧 `Angle`，Core 层采用 Fritsch-Carlson **PCHIP 保形单调插值**（`DraftVariableEvaluator`），并与面板站列表双向同步及完整持久化。

### 2.3 Phase 3 [高阶扩展 — 批量非连通链 + Modify Range + 拔模角诊断]
- **核心目标**：提升复杂工程件的批量处理效率与模具可制造性实时反馈。
- **核心能力**：
  1. **[已完成] P3-S1 — 批量非连通链（Batch Disjoint Chains）**：
     - 保持单点立即进入预览，命令行新增 `MultiChain`（`No / Yes`）选项支持拾取/框选多条非连通边链。
     - `DraftChainResolver` 按端点距离并查集提前拆分连通分量（`ResolvedDraftComponent`），仅在分量内检测闭合环与 G0 角点；所有输出面统一归入同一 Rhino Group（Option A）。
     - 每条独立链渲染可点击的 `○──▶` 翻转箭头：`Draft` 模式下翻转该链的**拔模角倾向侧（`FlipAngle`）**，`Normal` 模式下翻转该链法向（`FlipDirection`），并持久化 `FlippedChainIndices`。
     - 选中 **2 条及以上非连通链** 时，自动禁用 `Variable Draft`（以及后续 `Modify Range`）以保持视口手柄简洁。
  2. **[已完成] P3-S2 — Modify Range（起止范围裁剪）**：
     - 仅限单条开链使用（闭合环及多链模式自动禁用）。
     - `DraftChainResolver` 在 G0 角点拆分前按弧长 `[RangeStart..RangeEnd]` 裁剪原子段，自动剔除范围外角点并保留精确非有理基底锁定。
     - 视口复用 `FreeformFillet` 样式绘制 Alias 蓝色双向滑动 `Start / End` 箭头与淡色完整参考脊线，接入 `CurveDragOsnapHelper`（读取 Rhino 全局 Osnap 设置，按住 `Alt` 临时屏蔽，最小间距 `0.02`），支持 60fps 面板滑块/数值框双向同步与完整持久化。
  3. **[暂缓 / 暂不开发] P3-S3 — 拔模角诊断覆盖层（Draft-Angle Diagnostic Overlay）**：经用户确认当前阶段暂不需要开发，保留设计条目以备后续按需启用。

---

## 3. 明确排除 / 暂不纳入范围（Out of Scope）

- **`Auto Update` / `Next` / `Create Metadata`**：经用户确认，不引入上述 Alias 遗留工作流控件，统一采用实时预览 + 显式提交/编辑的精简交互模型。
- **有理 NURBS 表达**：全阶段禁止引入非 `1.0` 控制点权重，确保与下游 `FreeformBlend` / `FreeformFillet` / `FreeformSurfaceAlign` 管线 100% 兼容。

---

## 4. 工程约束与发布检查清单

### 4.1 工程与兼容性约束
1. **向后兼容序列化**：后续 Phase 2/3 在 `DraftDefinition` 字典中新增字段（如 `Crown`、可变站列表、`ModifyRange`）时，必须提供安全默认值，确保 Phase 1 创建的 `.3dm` 文件在 `FreeformDraftEdit` 与 History 重放中无损打开。
2. **多对象预览与 Undo 隔离**：所有实时预览增删改必须通过 `MultiLivePreviewHelper` 在 `doc.UndoRecordingEnabled = false` 下执行，绝不调用 `Purge`，确保 Ctrl+Z 行为干净一致。
3. **代码与测试规范**：Core 求解逻辑保持零 RhinoCommon 依赖并配套完善单元测试；源码注释与 Git 提交信息统一使用清晰英文，用户文档与对话沟通使用简体中文。

### 4.2 Phase 1 验收检查清单
- [x] Core 拔模求解器单元测试全量通过（含 3D 弯曲斜坡全高度脱模角、`Double Sided` 共线单面、`Multiple Surfaces` 原子段保型、T16/T18 回归）。
- [x] `FreeformBlend.sln` Release 构建达到 0 Warnings / 0 Errors。
- [x] Rhino 9 两轮实测反馈（T03/T05/T07/T11/T12/T14/T16/T18/T19/T20 及多段/组合线默认 `Multiple Surfaces`）已全部修复并补充回归单测。

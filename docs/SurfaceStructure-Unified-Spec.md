# Surface Structure 统一算法与 UI 规格书

> **版本**：v1.0（已通过 `/grill-with-docs` Q1–Q12 全量确认）  
> **关联文档**：[GLOSSARY.md](../GLOSSARY.md) · [ADR-0001](./adr/0001-two-family-surface-structure-architecture.md) · [ADR-0002](./adr/0002-native-adaptive-c2-bezier-solving-over-post-decomposition.md) · [ADR-0003](./adr/0003-multiple-surfaces-emit-grouped-unjoined-breps.md)

---

## 1. 范围与领域分层

本规格书统一 **6 个带 `Surface Structure` 分组的曲面创建命令**的领域语义、核心求解算法、Rhino 文档输出形态与 UI 交互契约，并严格划分为两个拓扑家族（见 [ADR-0001](./adr/0001-two-family-surface-structure-architecture.md)）：

| 领域家族 | 包含命令 | 拓扑特征 | 共用核心引擎 |
|---|---|---|---|
| **Ribbon Surface Family**（条带/链式家族） | `FreeformBlend`、`FreeformFillet`、`FreeformAcceleratedSurface`、`FreeformDraft` | 沿连续轨道/链方向（U）延展、横截面方向（V）构造连续性或拔模 | `RibbonStructureEngine` + `RibbonSeamCoupler` |
| **Patch Surface Family**（四边/扫掠面片家族） | `FreeformSquare`、`FreeformRail` | 四边边界或导轨+截面定义的单张 U×V 曲面 | `PatchAutoRefinementEngine` |

> **明确不在本次统一范围**：编辑/重建类命令（`FreeformAlign`、`FreeformSymmetryAlign`、`FreeformCurveAlign`、`FreeformCurveFillet`、`FreeformTrimConvert`）保留各自独立的 `Explicit Control` 概念，不引入 `Output Type` / `Bezier Surfaces`。

---

## 2. 全局硬不变量（Invariants）

所有 6 个命令在 UI 层与 `FreeformBlend.Core` 求解器层**双端强制执行**以下 5 条不变量：

1. **`Single Surface` 严格单面不变量**：当 `Output Type == Single Surface` 时，每条连续输入链严格输出 **1 张 NURBS 曲面**。求解器层强制 `effectiveBezier = false`，并禁用任何自动拆片机制（包括 `Fillet` Stage-2 热点拆片）。
2. **`Multiple Surfaces` 独立成组输出不变量**：当 `Output Type == Multiple Surfaces` 时，所有条带命令一律输出**多个独立的单面 `Brep` 并归入同一 Rhino Group**（移除 `Blend` 和 `Fillet` 中的 `Brep.JoinBreps` 合并），支持单面直接开 CV、局部微调与历史重放。
3. **`Explicit Control` 默认关闭与精确语义不变量**：6 个命令的 `Explicit Control` 默认值统一为 **`false`（Auto Structure）**。开启后，用户输入的 `(Degree, Spans)` 一律表示**精确目标阶数与跨数**（不再存在 `Draft` 将 `Max Spans` 当作早停上限的例外；若目标阶数低于连续性数学最低阶，仅自动抬升至 `MinimumDegree` 并显示黄色提示）。
4. **`Bezier Surfaces` 双向严格单跨不变量**：`Bezier Surfaces` 仅在 `Output Type == Multiple Surfaces` 时有效（UI 仅此时可见可用，Core 求解器同样校验 `OutputType == MultipleSurfaces && BezierSurfaces`）。启用后，输出的每一片必须通过 U×V 双向无损分解（`DecomposeSurfaceUVToBezier`），确保 **U 跨数 = 1 且 V 跨数 = 1**（严格单跨 Bézier）。
5. **片间 C² 光顺底线不变量**：`Bezier Surfaces` 模式下（无论 Auto 还是 Explicit），同一连续父段内相邻 Bézier 面片沿 U 向严格保持 **C² 连续性**（`mult = max(1, p - 2)`，其中 `p >= 3`；`p = 2` 时 C¹，`p = 1` 时 C⁰），绝不为了追 G0 公差而偷偷降级为 C¹/G¹ 折痕。

---

## 3. Ribbon Surface Family 统一算法规格（`RibbonStructureEngine`）

新增核心模块 `src/FreeformBlend.Core/Solver/RibbonStructureEngine.cs`，统一取代分散在 `SingleSpanBlendSolver`、`MultiSurfaceBlendSolver`、`FilletSectionSolver`、`AcceleratedSurfaceSolver`、`DraftSurfaceSolver` 中的重复结构搜索与拆片逻辑。

### 3.1 六种模式组合矩阵（`OutputType × BezierSurfaces × ExplicitControl`）

| 模式编号 | `Output Type` | `Bezier Surfaces` | `Explicit Control` | 核心执行策略 | 输出形态 |
|---|---|---|---|---|---|
| **R1** | `Single Surface` | *(强制忽略)* | `OFF` (Auto) | **统一均匀 U 跨度探测 + 4 步二分**（保留 Blend/Draft 精确非有理输入快路径；闭合环走统一周期 C² 求解） | 1 张单曲面 `Brep` |
| **R2** | `Single Surface` | *(强制忽略)* | `ON` (Explicit) | 在精确 `(U Deg, U Spans, V Deg, V Spans)` 均匀节点上直接求解 + Joint Hoschek + IRLS Row-0 调优 | 1 张单曲面 `Brep` |
| **R3** | `Multiple Surfaces` | `OFF` | `OFF` (Auto) | 仅按 **Parent Segment Boundary** / G0 尖角分段（Blend/Fillet 经 `Short Tol` 合并过近双轨接缝），每段运行 **R1** + 统一缝耦合；*仅 Fillet 在单段多跨不达标时允许 Stage-2 热点最小拆片* | 每段 1 张独立 `Brep`（成组） |
| **R4** | `Multiple Surfaces` | `OFF` | `ON` (Explicit) | 按 Parent Segment Boundary / G0 尖角分段（双轨经 `Short Tol`），每段运行 **R2** + 统一缝耦合 | 每段 1 张独立 `Brep`（成组） |
| **R5** | `Multiple Surfaces` | `ON` | `OFF` (Auto) | **原生自适应 C² Bézier 最小片数求解**（见 §3.2），**绝不**机械切分单重节点 B-spline | 最少片数 $N \times V_{\text{sp}}$ 张独立 1×1 Bézier `Brep`（成组） |
| **R6** | `Multiple Surfaces` | `ON` | `ON` (Explicit) | **固定片数 C² Bézier 接缝自适应 + IRLS 公差拟合调优**（见 §3.3） | 精确 $N \times V_{\text{sp}}$ 张独立 1×1 Bézier `Brep`（成组） |

---

### 3.2 模式 R5：`Auto + Multiple Surfaces + Bezier Surfaces`（解决图 1 的 18 片爆炸问题）

**问题根因**：旧逻辑先用单重节点（C⁴ 过刚，每增 1 跨仅多 1 个自由度）搜到 18 跨，再调用 `DecomposeSurfaceUToBezier` 机械切成 18 片。

**统一新算法：`SolveAutoAdaptiveC2Bezier`**

1. **基准阶数策略**（遵循 Q8）：
   - 保持 `uDeg = 5`（标准 Class-A 5 阶 C² Bézier，每增 1 片提供 3 个自由度，避免单跨 6–9 阶龙格震荡）；
   - 若输入边界为已知精确非有理曲线且单跨即可满足，沿用其精确阶数（`<= 5` 保持原阶，`> 5` 沿用精确输入阶）。
   - V 向按命令自然最低阶（单跨 V），保持公称参数（`FF = 1, Crown = Off`）判定结构稳定性，防止拖拽滑块时片数抖动。
2. **起点（$N = 1$）**：
   - 使用单跨 Bézier 节点 `[0..0, 1..1]`，结合 Joint Hoschek + IRLS Row-0 求解。
   - 若全部连续性指标通过（`score <= 1.0`），直接返回 1 片。
3. **误差驱动自适应增片循环（$N = 2, 3, \dots, N_{\max}$，默认 $N_{\max} = 32$）**：
   - 在当前解的各采样点 $u_i$ 上计算归一化连续性残差：
     $$r(u_i) = \max\left(\frac{e_{G0}(u_i)}{\text{tol}_{G0}},\; \frac{e_{G1}(u_i)}{0.1^\circ},\; \frac{e_{G2}(u_i)}{0.05},\; \frac{e_{G3}(u_i)}{0.02}\right)$$
   - 找到最大残差所在的现有区间 $[b_m, b_{m+1}]$，在该区间内按**残差加权质心**（或峰值位置）计算新接缝位置 $b_{\text{new}}$，并施以最小片宽保护：
     $$b_{\text{new}} = \text{clamp}\bigl(u_{\text{err}},\; b_m + w_{\min},\; b_{m+1} - w_{\min}\bigr),\quad w_{\min} = \max\left(0.04,\; \frac{0.25}{N}\right)$$
   - 调用 `BSplineBasis.CreateClampedC2BezierKnots(uDeg, breaks, maxCtrl)` 生成内部节点重数为 `mult = clamp(uDeg - 2, 1, maxAllowedMult)` 的非均匀 C² 节点向量（`uDeg = 5` 时内部重数 = 3）。
   - 调用统一单结构求解器（含 Joint Hoschek + IRLS Row-0）求解，若 `score <= 1.0` 则立即收敛停止。
   - **临界重平衡（防多拆 1 片）**：若当前 $N$ 未达标但接近公差（`1.0 < score <= 2.5`），先执行 1–2 轮 §3.3 的接缝重平衡；若重平衡后达标，则无需增加到 $N+1$ 片。
4. **最终还原与双向分解**：
   - 若前面使用公称参数定结构，则用用户实际 `FormFactor` / `Crown` 在已确定的最优 `breaks` 上重求最终解。
   - 调用 `BSplineBasis.DecomposeSurfaceUVToBezier` 无损拆分为严格 $N \times V_{\text{sp}}$ 张单跨 Bézier 曲面（片间精确 C² 连续）。
5. **闭合 C² 环**：
   - 保持首尾接缝在 $u = 0$，自适应增插内部 C² 接缝，使用周期 C² 约束拟合，最终按所有接缝点分解为 $N$ 张首尾 C² 衔接的 Bézier 曲面。

---

### 3.3 模式 R6：`Explicit Control + Multiple Surfaces + Bezier Surfaces`（解决图 2 的公差拟合调优）

**问题根因**：旧逻辑把 $N - 1$ 个 C² 接缝写死在等分点 `{1/N, 2/N, ...}`，且 `FitCurvePinnedEnds` 仅做等权 L2 最小二乘，导致高曲率局部最大 G0 误差（$L_\infty$）超标（如图 2 中 5 阶 3 片报 `G0 = 0.0027`）。

**统一新算法：`SolveExplicitOptimizedC2Bezier(uDeg, N = uSpans, vDeg, vSpans)`**

1. **严格守 C² 连续性**：节点向量始终由 `CreateClampedC2BezierKnots(uDeg, breaks, maxCtrl)` 构建，绝不降低内部节点重数或破坏 C²。
2. **Stage A — 初始接缝播种**：
   - 评估等分接缝 `breaks_uniform = {k / N}`；若沿 U 边界曲率/弦长变化剧烈（最大/最小局部曲率积分比 > 3×），同时构造一组**曲率积分等分初始接缝** `breaks_curv`，两者取最优评分作为起点。
3. **Stage B — Joint Hoschek + IRLS 极小极大（$L_\infty$）Row-0 拟合**：
   - 新增 `BSplineBasis.FitCurvePinnedEndsWeighted`（及 `WithTangentPlanesWeighted`）。
   - 对非精确接触边界行（Row 0 / Row last）执行 **3–4 轮 IRLS（迭代重加权最小二乘）**：
     - 初始等权 $w_i^{(0)} = 1$；
     - 每轮根据残差更新权重：
       $$w_i^{(t+1)} = \text{clamp}\left(w_i^{(t)} \cdot \left(\frac{\max(e_i,\; 0.05\,e_{\max})}{e_{\max}}\right)^{0.75},\; 1.0,\; 50.0\right)$$
     - 权重上限锁定 `50.0` 防止法方程病态，且仅在**最差 G0 / 优先级综合分严格下降**时接受更新（单调接受保护）。
   - 与 Joint Hoschek 联合参数重映射配合（对双轨同时重映射共享 $u_i$），在不增加任何控制点的情况下显著压缩最大 G0 偏差峰值。
4. **Stage C — 固定片数 $N > 1$ 的自适应接缝重平衡**：
   - 若初始接缝的 `score > 1.0`（未过公差），执行最多 **3 轮阻尼接缝重平衡**：
     - 统计每片 $m \in [0, N-1]$ 上的最大连续性残差 $E_m$；
     - 计算各片调整后的误差权重 $q_m = \Delta b_m \cdot (E_m + \epsilon)^\gamma$（$\gamma = 0.5$，阻尼系数 $\beta = 0.6$），按累计分布重新映射内部接缝 $b_1, \dots, b_{N-1}$，把高误差片收窄、低误差片放宽，使各片峰值误差趋于均衡；
     - 强制最小片宽保护 $\Delta b_m \ge \max(0.06,\; 0.35 / N)$，防止出现退化细碎面片；
     - 对新 `breaks` 重跑 Stage B，仅当优先级评分（`G0 -> G1 -> G2 -> G3`）严格变优时采纳；达标即早停。
5. **Stage D — U×V 双向无损 Bézier 分解**：
   - 调用 `BSplineBasis.DecomposeSurfaceUVToBezier` 输出精确 `N * vSpans` 张 1×1 Bézier 曲面。
   - 若最优结果仍未达到公差，诚实显示 `Fail` 状态与精确误差数值，由用户增加阶数或片数。

---

### 3.4 核心数学原语扩展（[BSplineBasis.cs](file:///d:/rhino%20plugin%20bulid/src/FreeformBlend.Core/Math/BSplineBasis.cs)）

| 新增/扩展方法 | 职责 |
|---|---|
| `CreateClampedC2BezierKnots(int degree, double[] interiorBreaks, int maxControlPoints)` | 支持任意非均匀有序 `interiorBreaks`，自动计算 `mult = clamp(degree - 2, 1, maxAllowedMult)` |
| `FitCurvePinnedEndsWeighted(...)` & `FitCurvePinnedEndsWithTangentPlanesWeighted(...)` | 加权端固定 B-spline 最小二乘，支撑 IRLS 极小极大 Row-0 拟合 |
| `DecomposeSurfaceVToBezier(BSplineSurfaceData surface)` | 沿 V 向通过精确节点插入至重数 `vDegree` 无损拆分单跨 V-Bézier |
| `DecomposeSurfaceUVToBezier(BSplineSurfaceData surface)` | 先拆 U（若 `uSpans > 1`）再拆 V（若 `vSpans > 1`），`vSpans == 1` 时零额外开销 |

### 3.5 各条带命令对接与特殊差异收口

| 命令 | 迁移要点 | 特殊几何约束保留 |
|---|---|---|
| **FreeformBlend** | 废弃冗余字段 `BlendParameters.SurfaceStructure`；默认 `ExplicitControl = false`；`Multiple Surfaces` 移除 `Brep.JoinBreps` 改为独立成组 Brep；修复 `Single Surface` 下 `BezierSurfaces` 残留触发 C2 knot 的隐患 | 保留 `Exact CV-to-CV` 快路径、`Interior Flow`（`Free` 整张切分 vs 非 `Free` 分段+耦合）与双轨 `Short Tol` |
| **FreeformFillet** | 删除 `G1Circular` 与 `G2CurvatureArc` 中两份重复的均匀 U 探测循环，统一接入 `RibbonStructureEngine`；`TryRefineWithMinimalPatches` 严格限定仅在 **R3**（`Multiple + Bezier OFF + Auto`）生效；移除 `Brep.JoinBreps` 改为独立成组 Brep | `G1Circular` 数学上固定 V 1 跨（UI 锁定 `V Spans = 1` 不可编辑，不再静默忽略）；`G2CurvatureArc` 在 Auto / 自然跨数下保留三节点 V 布局，高阶 V 无损升阶 |
| **FreeformAcceleratedSurface** | 求解器入口强制门控 `effectiveBezier = OutputType == MultipleSurfaces && BezierSurfaces`（根治 Single 模式下 Bézier 泄漏 Bug）；开放段与闭合环统一接入 `RibbonStructureEngine`（解决图 1 与图 2） | 保持多父段间仅做 G0 缝点平均（避免直线/圆角过渡段切向拉偏）与独立成组 Brep 输出 |
| **FreeformDraft** | `Explicit Control` 改为精确目标 `U Spans`（取消早停上限语义）；R5/R6 接入 `RibbonStructureEngine` 自适应/调优 C² Bézier 求解 | 保留 V 向单跨（直纹 1 阶 / 拱高 2–3 阶）；Auto（R1/R3）保留非有理精确输入曲线复用快路径；`Trim Convert` 角点修剪后同样遵守 `OutputType` / `BezierSurfaces` |

---

## 4. Patch Surface Family 统一算法规格（`PatchAutoRefinementEngine`）

新增核心模块 `src/FreeformBlend.Core/Solver/PatchAutoRefinementEngine.cs`，提取目前在 [SquareSolver.cs](file:///d:/rhino%20plugin%20bulid/src/FreeformBlend.Core/Square/SquareSolver.cs) 与 [RailSolver.cs](file:///d:/rhino%20plugin%20bulid/src/FreeformBlend.Core/Rail/RailSolver.cs) 中重复实现的 U/V 双向逐次单节点细化循环：

- **共用接口**：`IPatchFixedKnotSolver`（输入 `(uDegree, uKnots, vDegree, vKnots)`，返回解、逐边/内部截面误差分布与最差误差参数）。
- **共用流程**：
  1. **Explicit Control = ON**：在均匀节点 `(UDegree, USpans, VDegree, VSpans)` 上调用一次 `SolveFixedKnots`（若低于最低连续性阶数则自动抬阶并告警）。
  2. **Explicit Control = OFF（Auto Structure）**：
     - 统一 `InferAxisStructure` 从非 Free、非 Rebuild 边界推断初始 `(baseDeg, baseSpans)`；
     - 迭代单节点插入：按 `MaxNewSpans (0..20)` 与总 CV 上限（`MaxAutoTotalCvs`）、控制网包络保护（`IsControlNetBounded`）与停滞检测（连续 2 轮改进 `< 1.5%`）控制终止；
     - `InsertAtMidpoint == true`：在最差误差所在节点区间中点插入单重节点；
     - `InsertAtMidpoint == false`：在最差误差参数 `tWorst` 处（带区间边距保护 `max(1e-3, 0.08 * spanLen)`）插入单重节点；
     - 保持纯单张曲面输出（无 `Output Type` / `Bezier Surfaces`）。

---

## 5. 统一 UI 布局与交互契约（全部 6 个命令）

### 5.1 Ribbon Surface Family 标准控件树（以截图布局为蓝本）

所有 4 个条带命令的 `Surface Structure` 必须放在**同一个完整分组内（禁止跨 Tab 拆分）**，控件层级、文案与显隐规则完全一致：

```text
Surface Structure ──────────────────────────────────────
Output Type    [ Single Surface / Multiple Surfaces  ▾ ]
    [ ] Bezier Surfaces                  (仅 Output Type == Multiple Surfaces 时可见可用)
Short Tol      [ 0.0100  ▴▾ ]            (仅 Blend / Fillet 且 Multiple Surfaces 时可见可用)
[ ] Explicit Control                     (默认 OFF)
    U Deg  [ 5 ▴▾ ]    U Spans  [ 1 ▴▾ ] (仅 Explicit Control == ON 时展开)
    V Deg  [ 3 ▴▾ ]    V Spans  [ 1 ▴▾ ] (Draft 隐藏 V 行；Fillet G1Circular 锁定 V Spans=1)
```

> **底部统一结构读数（6 个命令均展示）**：  
> `<N> surf · U deg <p> (<su> sp) · V deg <q> (<sv> sp)`  
> 例如：`4 surf · U deg 5 (1 sp) · V deg 3 (1 sp)`（单面时为 `1 surf · ...`）。

### 5.2 Patch Surface Family 标准控件树（`Square`、`Rail`）

```text
Surface Structure ──────────────────────────────────────
[ ] Explicit Control                     (默认 OFF)
    U Deg  [ 5 ▴▾ ]    U Spans  [ 1 ▴▾ ] (Explicit ON 可编辑；Auto 下只读灰显实时值)
    V Deg  [ 5 ▴▾ ]    V Spans  [ 1 ▴▾ ] (同上)
Continuity Options ─────────────────────────────────────  (仅 Auto / Explicit OFF 时可见)
    Max Spans          [───●───] [ 10 ▴▾ ]
    [✓] Insert at Midpoint
```

### 5.3 六个命令的 UI 改造对照表

| 命令 | 分组所在位置 | 本次 UI 变更摘要 |
|---|---|---|
| **FreeformBlend**<br>[FreeformBlendDialog.cs](file:///d:/rhino%20plugin%20bulid/src/FreeformBlend.Rhino/UI/FreeformBlendDialog.cs) | 合并至同一 `Surface Structure` 分组（建议放在 Tab 2 `Structure & Flow`，或在 Tab 1/2 统一收口，彻底结束跨 Tab 分裂） | ① 将 Tab 1 的 `Explicit` 及 U/V 步进器并入 `Surface Structure`；② 下拉框 `Type` → **`Output Type`**；③ 默认 `Explicit Control = false`；④ `Bezier Surfaces` 与 `Short Tol` 仅在 `Multiple Surfaces` 时可见可用；⑤ 补齐统一底部结构读数 |
| **FreeformFillet**<br>[FreeformFilletDialog.cs](file:///d:/rhino%20plugin%20bulid/src/FreeformBlend.Rhino/UI/FreeformFilletDialog.cs) | Tab 1（或按统一标准保持单块集中） | ① 控件顺序调整为 `Output Type` → 缩进 `Bezier Surfaces` → `Short Tol` → `Explicit Control` → `U/V`；② `Bezier Surfaces` 与 `Short Tol` 改为仅 `Multiple Surfaces` 时可见可用；③ `G1Circular` 模式下 `V Spans` 锁定为 `1` 并禁用 |
| **FreeformAcceleratedSurface**<br>[FreeformAcceleratedSurfaceDialog.cs](file:///d:/rhino%20plugin%20bulid/src/FreeformBlend.Rhino/UI/FreeformAcceleratedSurfaceDialog.cs) | Tab 2 (`Options`) | UI 结构已为标杆模板；仅修正 `ReadDefinitionFromUi()` 在 `Single Surface` 下同步传 `BezierSurfaces = false`（配合求解器双端门控） |
| **FreeformDraft**<br>[FreeformDraftDialog.cs](file:///d:/rhino%20plugin%20bulid/src/FreeformBlend.Rhino/UI/FreeformDraftDialog.cs) | Tab 2 (`Options`) | ① 下拉框 `Surface Type` → **`Output Type`**；② Explicit 下的 `Max Spans` → **`U Spans`**（精确目标语义）；③ 保持无 V 行，补齐统一底部结构读数 |
| **FreeformSquare**<br>[FreeformSquareDialog.cs](file:///d:/rhino%20plugin%20bulid/src/FreeformBlend.Rhino/UI/FreeformSquareDialog.cs) | 单页 | 保持现有布局，与 `Rail` 共享 `Continuity Options` 子标题与文案（统一 `Max Spans` 拼写） |
| **FreeformRail**<br>[FreeformRailDialog.cs](file:///d:/rhino%20plugin%20bulid/src/FreeformBlend.Rhino/UI/FreeformRailDialog.cs) | 单页 | 补齐 `Continuity Options` 子标题，`Max. Spans` → **`Max Spans`** 与 `Square` 一字不差 |

---

## 6. Rhino 文档输出、历史记录与兼容性

1. **成组独立 Brep 提交（`Blend` / `Fillet` 对齐 `AcceleratedSurface` / `Draft`）**：
   - `Single Surface`：提交 1 个未成组 `Brep`（若因 G0 尖角分为多条不连续链则每条链 1 个）。
   - `Multiple Surfaces`：逐片调用 `RhinoSurfaceBuilder.ToBrep(patch)` 提交多个独立单面 `Brep`，并添加到同一个 Rhino Group。
   - `BlendHistoryHandler` 与 `FilletHistoryHandler` 复用 `AcceleratedSurfaceHistoryHandler` / `DraftHistoryHandler` 的多对象历史记录与 Query Edit 组替换逻辑（编辑重算时替换整组对象，不再执行 `Brep.JoinBreps`）。
2. **旧 `.3dm` 文件反序列化兼容**：
   - 读取历史 `BlendDefinition` 时，若旧序列化字段仅含 `SurfaceStructure` 而无 `ExplicitControl`，保留兼容映射（已保存的特征按保存时的 `ExplicitControl` 回放，新创建特征统一默认 `false`）。
   - 读取历史 `DraftDefinition` 时，将旧字段 `MaxSpans` 映射到新字段 `USpans`（保留 JSON 属性别名兼容反序列化）。

---

## 7. 分阶段实施路线与验收标准

| 阶段 | 交付内容 | 核心验收指标（测试必过） |
|---|---|---|
| **Phase 1：底层数学原语** | `BSplineBasis` 非均匀 `CreateClampedC2BezierKnots`、加权 `FitCurvePinnedEndsWeighted`、`DecomposeSurfaceVToBezier` / `DecomposeSurfaceUVToBezier` | 单元测试验证：① 任意非均匀 breaks 分解后片间 $C^0/C^1/C^2$ 偏差 $< 10^{-11}$；② `VSpans > 1` 双向分解后每片严格 1×1 Bézier 且与原曲面几何误差 $< 10^{-12}$；③ IRLS 在高曲率曲线上 $L_\infty$ 最大误差显著低于等权 L2 |
| **Phase 2：`RibbonStructureEngine`** | 实现模式 R1–R6（含 R5 自适应最少 Bézier 片数、R6 固定片数接缝重平衡 + IRLS）与 `RibbonSeamCoupler` | 专项回归测试：① **图 1 场景复现**：`Auto + Multiple + Bezier` 片数从 **18 片降至 ≤ 5 片**，且 `G0 <= 0.001`、片间严格 C²；② **图 2 场景复现**：`Explicit U Deg 5, U Spans 3 + Bezier` G0 从 `0.0027` 优化至 **`<= 0.001`**（或可证明逼近理论下界且严格 C²） |
| **Phase 3：`PatchAutoRefinementEngine`** | 提取 `Square` & `Rail` 共用 U/V 单节点插入引擎 | `SquareSolverTests` & `RailSolverTests` 全量零回归通过 |
| **Phase 4：4 条带命令接入与历史迁移** | 迁移 `Blend`、`Fillet`、`AcceleratedSurface`、`Draft` 的 Core 求解器、Rhino Service 与 History Handler | ① `Single Surface` 在全部 4 命令下任何设置均严格产出 1 片；② `Multiple Surfaces` 在 4 命令下均产出独立成组单面 Brep 且 Query Edit / `ReplayHistory` 正常；③ `Fillet` Stage-2 仅在 R3 触发 |
| **Phase 5：6 命令 UI 统一与实机验证** | 按 §5 统一 6 个 Dialog 的布局、文案、默认值与实时读数，并在 Rhino 实机跑通切换矩阵 | `Single ↔ Multiple ↔ Bezier ↔ Explicit` 任意顺序反复切换零状态残留、零界面抖动 |

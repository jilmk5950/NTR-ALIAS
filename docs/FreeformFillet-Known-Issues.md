# Freeform Surface Fillet — 遗留问题与排查记录（Known Issues & Investigation Notes）

> 更新日期：2026-12-23  
> 当前稳定基线：`main` · `d0796eb`（488 / 488 单元测试通过）

---

## 一、已完成并验收的近期修复（已合入 `main`）

1. **`336b05e` — 微间隙弯曲曲面（`05_SmallGap_Surfaces`）截断修复**
   - 根因：旧 `IsPointLongitudinallyWithinSet` 使用 `|Dot(pExt - pFace, spineTangent)| <= 0.015 mm`，在 `1~3.2 mm` 弯曲微间隙上法向略微偏斜导致 `longitudinalLag` 超限，截断丢失 ~91% 有效跨度。
   - 修复：改为真实 `BrepFace` 外环采样点跨越横截面 `(pt, spineTangent)` 判定；补充 `Arc / Chord` & `Existing Theoretical` 宽间隙偏移兜底与 `Tangent Length` 阻尼回溯。
2. **`942df5e` — 单面斜交/修剪曲面（`single surface` / `CP8555#3`）求解失败与 Flow Control 修复**
   - 根因：高阶大尺寸修剪曲面外推在端头卷曲/顶域边界墙，导致 `Radius` 的 `Default/Perp` 及 `Arc/Chrd`、`ExTh/Ch` 的 `Extend/Edge/Connect` 在 `u=0.00` 不收敛；且 `Extend` 被遥远斜角顶点拖飞。
   - 修复：开曲线改为从真实重叠区正中向两端双向热启动 marching，外端延伸探索区撞域边界墙时优雅截断；冷启动优先真实面分支防卷曲假分支；`Extend` 改为依据真实接触轨交错量计算。
3. **`d0796eb` — 控制点（CV）与控制网（Hull）遮挡修复**
   - 修复：在 `FilletDisplayConduit` 中采用 X-Ray 双层渲染（`PostDrawObjects` 深度测试实色前景 + `DrawOverlay` 关深度测试半透明穿透层）。

---

## 二、未成功修改 / 已回退的待排查问题（多面倒角专题）

> 测试几何位于文档 `muti surfaces` 图层，包含两组多面：
> - **粉色组 `CP13206`**（2 Faces vs 1 Face，全长约 `1111 mm`，Deg `(4,7)` + `(6,5)`，G1 接缝 `0.037°`）
> - **灰色组 `CP8555#3`**（2 Faces vs 1 Face，极端交错：Side 1 两张面 `X=[4770, 5500]`，Side 2 单面 `X=[4464, 5255]`，右端悬挑约 `245 mm`；参考 Alias 2026 `Arc (Chord) + Chordal Length=29 + Start/End Extend + Multiple Surfaces + Bezier` 输出 3 块全绿 Bezier）

### 问题 1：多面倒角默认 `Output Type` 应自动判定为 `Multiple Surfaces`
- **现状**：当前 `FreeformFilletCommand.cs` 未根据 `side1Faces.Count > 1 || side2Faces.Count > 1` 自动切换 `OutputType = BlendOutputType.MultipleSurfaces`。
- **说明**：此项改动本身非常简单（仅 `FreeformFilletCommand.cs` 3 行），本次因与底层多面算法改动一同回退而暂未单独合入；后续可单独提交并验证。

### 问题 2：多面倒角碎面过多与边界精度（对标 Alias 2026 的极简 Bezier 分面）
- **现状**（当前 `942df5e` 基线实测）：
  - `Pink CP13206`（2 vs 1）：`Multiple Surfaces + Bezier + Interior=Free` 会产出 **17~20 块碎面**；
  - `Gray CP8555#3`（2 vs 1）：`Radius/R | Extend` 产出 **20 块碎面**；
  - `03_MultiFace_G1_Chain`：`Arc/Chrd | Extend` 产出 **6 块碎面**（理想应为 2 块）。
- **已查明根因**：
  - `MultiSurfaceBlendSolver.SolveMultiple` 在 `InteriorFlow == Free` 时走 Path A（把跨不同曲率父面的整条轨道强行塞进一条全局均匀 B 样条跑 `SolveAutoRefined`，接缝处二阶导跳变触发反复二分加密，再拆 Bezier 即炸成 17~20 块）。
- **已尝试方案与踩坑记录（后续避免重复踩坑）**：
  1. **禁止混用索引空间与弧长空间**：`FindRailFaceBoundaryFraction` 使用站点索引空间 `i / (n - 1)`，若在 `SampleRailSideSmooth` 或 `BuildPerPatchBoundaryInputs` 中改用 `Curve.NormalizedLengthParameter(frac)` 会产生 3%–8% 参数错位，导致全部 5 项 Flow Control 越界悬空。
  2. **禁止在不等距站点上用无张力均匀 Catmull-Rom**：在 `Pink CP13206` 接缝附近直接做均匀 Catmull-Rom 产生严重 overshoot，使 `G0` 从 `0.012 mm` 恶化至 `0.256 mm`。
  3. **按父面接缝分治（Path B）+ `LerpAndProjectSample` 方向有效，但仍需细化**：在 `03_MultiFace_G1_Chain` 上可将所有 20 组收敛为完美的 `P=2` 且 `G0 < 0.0009`，在 `Pink CP13206` 上可将碎面从 20 降到 8~9、`G1` 从 `0.39°` 降至 `0.002°~0.035°`；但要进一步压到 Alias 级别的 2~3 块且满足全绿 G0/G1/G2，需要检查接缝处 `SeamBreakFractions` 的精确对齐、单段 U 阶次/跨数策略，以及 `CoupleAdjacentPatches` 对父面 G2 切向/曲率保持的耦合精度。

### 问题 3：灰色组 `CP8555#3` 极端交错多面在 `Arc / Chord`、`Existing Theoretical` 下的截断与右端 `Extend` 覆盖不足
- **现状**（当前 `942df5e` 基线实测）：
  - `Arc/Chrd | Extend` 与 `ExTh/Ch | Extend` 仅生成 **`144 mm`**（`X=[4749, 4890]`，丢失约 `600 mm`）；
  - `Radius/R | Extend` 仅拉到 `X=5381`，距离右侧第二张面末端 `X=5500` 尚差 ~`120 mm`。
- **已查明根因**：
  1. **局部短交线陷阱**：`FilletRailSolver.BuildInitialGuideSpine` 在 `isMultiFace` 分支中优先使用 `useExtended: false` 求交；灰色组未延伸时仅在左端有 `47.1 mm` 直接相交，直接返回该短交线导致 `Arc/Chrd` 丢失后半段。
  2. **大悬挑高阶曲面延伸瓶颈**：Side 2 的单面 `f1c44cc1` 为 5 阶单跨大曲面（`diag = 867.4 mm`），在 `X=5255` 处结束，而 Side 1 右侧小面 `53bbedfd` 继续向右伸出 `245 mm` 到 `X=5500`：
     - 若对 `f1c44cc1` 全部 4 条边做 >350 mm 延伸，侧面（`North` 边）会卷曲自交，产生回折假交线；
     - 若在第一阶段 `smooth: true` 延伸之后再追加第二阶段 `smooth: false` 线性延伸，Rhino 的 `Surface.Extend` 会在拼接处插入重节点折痕，导致 `Radius/R` 下的 `Surface.Offset` 在折痕处自交打结（生成 `1525 mm` 畸变轨线）。
- **后续排查与攻关建议**：
  1. 将多面改造拆分为**独立的最小单点**：
     - Step A：仅单独提交 `FreeformFilletCommand.cs` 多面默认 `Multiple Surfaces`；
     - Step B：仅修复 `BuildInitialGuideSpine` 中 `isMultiFace` 的短交线陷阱（对比 `unext` 与 `ext` 跨度），单独在灰色组与粉色组上验收长度恢复；
     - Step C：专门研究 `f1c44cc1` 沿单一悬挑方向（`West` 边）延伸到 `X=5500` 且**不引入重节点折痕、不令 `Offset` 自交**的方法（例如：对 `f1c44cc1` 仅在单边执行单次连续平滑延伸或使用 `NurbsSurface` 控制点外推/延长，并在 `TryIntersectOffsetFaceSets` 中对偏移交线做自交与方向连续性过滤）；
     - Step D：在 Rhino 视口中配合粉色组与灰色组的实际视觉/CV 检查，单独打磨 Path B 分治分面数量与 `CoupleAdjacentPatches` 接缝品质。

# NTR Alias

[English](./README.md) | **简体中文**

面向 **Rhino 9**（`.NET 8.0`）的 Alias 风格 **A 级曲面与曲线建模插件**。

![Rhino 9](https://img.shields.io/badge/Rhino-9-111827?style=flat-square)
![.NET 8.0](https://img.shields.io/badge/.NET-8.0-512BD4?style=flat-square)
![C#](https://img.shields.io/badge/Language-C%23-239120?style=flat-square)
![Commands](https://img.shields.io/badge/Commands-17%20Toolsets%20%C2%B7%2028%20Commands-0EA5E9?style=flat-square)
![Tests](https://img.shields.io/badge/Tests-xUnit-10B981?style=flat-square)
[![License: MIT](https://img.shields.io/badge/License-MIT-F59E0B?style=flat-square)](./LICENSE)
[![Buy Me a Coffee](https://img.shields.io/badge/Buy%20Me%20a%20Coffee-%E6%94%AF%E4%BB%98%E5%AE%9D-FFDD00?style=flat-square&logo=buy-me-a-coffee&logoColor=000000)](#sponsor)

---

## 项目简介

**NTR Alias** 将 Alias 风格的 A 级曲面建模、对齐、拔模与曲线编辑工作流引入 **Rhino 9**，聚焦显式数学控制、干净可控的 CV 布局、非阻塞 3D 视口直接操纵与完整参数持久化。

### 核心特性

- **A 级显式控制**：显式锁定 U/V 阶数（`1–9`）与跨数，默认输出纯非有理多项式 B 样条 / 单跨 Bézier 曲面；实时提供 G0/G1/G2/G3 连续性与偏差分析、曲率梳与 X-Ray CV 控制网显示。
- **Alias 风格交互体验**：先弹浮动面板再拾取物件的预选工作流（`PreSelectionHost`）、非阻塞 3D 视口操纵手柄（`DisplayConduit` + `MouseCallback`）、可点击 HUD 连续性 / Flow 徽章、接入 OSnap 的沿线范围拖拽以及实时 Zebra/EMap 预览。
- **历史记录与二次编辑（Query Edit）**：参数完整序列化至 `ObjectAttributes.UserDictionary`（随 `.3dm` 文件持久化），支持 Rhino 原生 `ReplayHistory` 自动重放，并提供 11 个专用 `*Edit` 命令随时重新打开手柄与面板编辑。
- **解耦分层架构**：纯数学求解库 `FreeformBlend.Core`（零 `RhinoCommon` 依赖，配 `xUnit` 单元测试）与 Rhino 9 插件层 `FreeformBlend.Rhino`（命令、UI 面板、视口导管、持久化与 `.rui` 工具栏）清晰分离。

---

## 命令总览

插件共包含 **17 组工具集（28 个 Rhino 命令）**，按功能分为三大类：

### 曲面创建（6）

| 命令 | 编辑命令 | Alias 参考 | 状态 | 功能摘要 |
| :--- | :--- | :--- | :--- | :--- |
| `FreeformBlend` | `FreeformBlendEdit` | *Surfaces > Freeform Blend* | 已稳定（Phase 2） | 显式单跨 Bézier 双边自由混接，支持统一 Flow Control（`Default` / `Edge Align` / `Connect` / `Extend` / `Perpendicular`）、3D Form Factor / Modify Range 手柄、可点击 HUD 药丸与 Query Edit。 |
| `FreeformFillet` | `FreeformFilletEdit` | *Surfaces > Surface Fillet* | 精修打磨（Phase 2 S1–S3） | 纯非有理 G0–G3 曲面圆角（`Radius` / `Arc Chord` / `Existing Theoretical`），支持非对称 Bias/Lead、3-span G2 Curvature/Arc + Specify Both、闭合循环 C2、可变半径手柄与多重曲面局部 Auto Trim。（[路线图](./docs/FreeformFillet-Phase2-Roadmap.md) · [已知问题](./docs/FreeformFillet-Known-Issues.md)） |
| `FreeformSquare` | `FreeformSquareEdit` | *Surfaces > Boundary Surfaces > Square* | Phase 1 已交付 | 四边边界曲面，采用四边耦合 SPD + Damped Gauss-Newton 求解器，支持逐边 Free/G0/G1/G2、Collinear、Rebuild、Linear/Cubic 混合、Fairing 与 Auto 单节点插点。（[路线图](./docs/FreeformSquare-Phase2-Roadmap.md)） |
| `FreeformRail` | `FreeformRailEdit` | *Surfaces > Swept Surfaces > Rail* | Phase 2 进行中（P2-S1/S2 已交付） | 单轨 / 双轨扫掠曲面（`1G1R` / `2G1R` / `1G2R` / `2G2R` + `2+` 多截面），支持带 OSnap 的 Curve Segments 局部范围拖拽、动态 2–4 行连续性表与显式 / Auto 阶跨控制。（[路线图](./docs/FreeformRail-Roadmap.md)） |
| `FreeformDraft` | `FreeformDraftEdit` | *Surfaces > Draft Surfaces > Multi-Surface Draft* | 已稳定（Phase 3） | True Mold Draft / Vector Tilt 双模式多面拔模，支持 G0 Intersect Flanges、Crown 拱度、Trim Convert、`Shift+Click` 可变多站拔模、批量非连通链、Modify Range 与 Rhino Group 输出。（[路线图](./docs/FreeformDraft-Roadmap.md)） |
| `FreeformAcceleratedSurface` | `FreeformAcceleratedSurfaceEdit` | *Surfaces > Accelerated Surface* | Phase 1 已交付 | 基于测地曲面偏移的纯非有理 G1–G3 加速曲面抬升，支持 `Form Factor [0.1–2.0]`、Explicit Control、`Off` / `Curves on Surface` / `Automatic` 修剪与无损恢复、成组输出、`ReplayHistory` 与 Query Edit。（[路线图](./docs/FreeformAcceleratedSurface-Roadmap.md)） |

### 曲面编辑与对齐（7）

| 命令 | 编辑命令 | Alias 参考 | 状态 | 功能摘要 |
| :--- | :--- | :--- | :--- | :--- |
| `FreeformAlign` | `FreeformAlignEdit` | *Object Edit > Align (Surface & Curve)* | 已稳定（Phase 2） | 统一曲面与曲线 G0–G3 对齐，支持 `Project` / `Vector` / `Use-COS` 模式、Edge/Project 分离拾取、Explicit Control 下 `Optimize CVs`、多曲面 COS 自动检测、VSR 风格 Custom CV 手工编辑、可点击 `Flip Tan` 视口箭头与实时 In-Place 历史重对齐。 |
| `FreeformSymmetryAlign` | `FreeformSymmetryAlignEdit` | *Object Edit > Align > Symmetry Plane Align* | 已稳定（Phase 1） | 曲面边界与曲线端点相对对称平面的 G0/G1/G2 对齐，支持完整 Query Edit。 |
| `FreeformSymmetricModeling` | `FreeformSymmetricModelingEdit` | *Object Edit > Symmetric Modeling* | Phase 1 已交付（含已知问题） | 曲线与单面曲面双向实时 CV 镜像，支持 World/CPlane/2 点/3 点/拾取平面多种对称面与 Plane Follows Object。（[已知问题](./docs/FreeformSymmetricModeling-Known-Issues.md)） |
| `FreeformExtend` | — | *Object Edit > Extend (Along Edge)* | 已稳定（Phase 1） | 原地 In-Place 沿边延伸/缩短（`Distance` / `Percentage`）、Mid 平移保倾角、G1 链选、Inter Continuity Check 与 60fps 拖拽优化。（[交付总结](./docs/FreeformExtend-Summary.md)） |
| `FreeformPlanarizeHull` | — | *Surface Edit > Planarize Hull* | 已稳定（Phase 1） | 原地控制点行平面化（`View based` / `Best fit`），支持视口 Hull 线直接拾取、`Shift` 跨面多选，并通过 `ChangeSurface + RebuildEdges` 尽量保留裁剪边。 |
| `FreeformTrimConvert` | — | *Surface Edit > Trim > Trim Convert* | Phase 1 已交付 | 独立 4 边修剪面转自然未修剪非有理 B 样条曲面命令，内置 2D Coons + Laplace 平滑、Class-A Auto Fit、`Switch U/V` 与真实 3D 曲面/四边偏差 HUD。 |
| `FreeformSmooth` | — | *Object Edit > Smooth* | Phase 1 已交付 | 保曲率 1D/2D Greville 控制点光顺器，支持切向 CV 间距协调、Coons-Gordon `Edge Influence`、可编辑 G0/G1/G2 边界保护、确定性步进重放与实时导管预览。 |

### 曲线工具（4）

| 命令 | 编辑命令 | Alias 参考 | 状态 | 功能摘要 |
| :--- | :--- | :--- | :--- | :--- |
| `FreeformCurveBlend` | `FreeformCurveBlendEdit` | *Curves > Blend Curve* | 已稳定（Phase 1） | 实时 G0–G3 曲线混接，默认 Curve Flow 对齐，内置 OSnap 沿线滑点锚点与 Query Edit。 |
| `FreeformCurveFillet` | `FreeformCurveFilletEdit` | *Curves > Fillet Curves* | 已稳定（Phase 2 已同步） | 与 Surface Fillet Phase 2 完整同步的曲线圆角，支持 Bias/Lead、G0–G3 与 G2 Curvature/Arc、MinR 实测读数与 Query Edit。 |
| `FreeformCurvePlanarize` | — | *Curve Edit > Curve Planarize* | 已稳定（Phase 1） | `Best` / `View` / `CPlane` 曲线平面化，严格保留阶数、节点向量、跨数与有理权重。 |
| `FreeformCurveStretch` | — | *Curve Edit > Stretch* | 已稳定（Phase 1） | 对齐 Alias 标准的开放曲线拉伸/光顺命令，采用阶次自适应变分能量、增量活曲线基准（64 步会话撤销）、Rhino 风格 Gumball 与 3D 切矢旋转操纵器。 |

---

## 构建与测试

### 环境要求

- **Rhino 9**（兼容 `RhinoCommon 9.0.26300.9401`）
- **.NET 8.0 SDK**

### 构建与运行单元测试

```powershell
dotnet build FreeformBlend.sln -c Release
dotnet test FreeformBlend.sln -c Release
```

编译输出产物：

- `src/FreeformBlend.Rhino/bin/Release/net8.0/FreeformBlend.rhp`
- `src/FreeformBlend.Rhino/bin/Release/net8.0/FreeformBlend.Core.dll`
- `src/FreeformBlend.Rhino/bin/Release/net8.0/FreeformBlend.rui`

---

## 在 Rhino 9 中加载

1. 打开 **Rhino 9**。
2. 将 `src/FreeformBlend.Rhino/bin/Release/net8.0/FreeformBlend.rhp` 直接拖入 Rhino 9 视口（或通过 `PlugInManager` 加载）。
3. 保持 `FreeformBlend.Core.dll` 和 `FreeformBlend.rui` 与 `FreeformBlend.rhp` 位于同一目录下。
4. 若工具栏未自动显示，请在 Rhino 中运行 `Toolbar` 命令并手动加载 `FreeformBlend.rui`。

---

## 项目结构

```text
.
├── Directory.Build.props
├── FreeformBlend.sln
├── src/
│   ├── FreeformBlend.Core/        # 纯数学求解器、数据模型与连续性分析（net8.0，无 RhinoCommon 依赖）
│   └── FreeformBlend.Rhino/       # Rhino 9 插件层：命令、UI 面板、视口交互、几何服务、持久化与资源
├── tests/
│   └── FreeformBlend.Core.Tests/  # Core 求解器 xUnit 单元测试
├── tools/                         # RUI 工具栏生成、Git Hooks 安装与离线 HTML 工作台脚本
└── docs/                          # 演进路线图、交付总结、已知问题与手工测试计划
```

---

## 开发工具与文档

### 离线命令开发工作台

仓库内置自动更新的离线 HTML 工作台（`docs/workbench.html`，已在 `.gitignore` 中忽略），用于汇总命令进度、代码统计、测试数量与路线图链接：

```powershell
# 配置仓库 .githooks 并立即生成 docs/workbench.html
pwsh -File tools/Install-GitHooks.ps1

# 或手动重新生成 docs/workbench.html
pwsh -File tools/Update-Workbench.ps1
```

### 技术文档

- [FreeformFillet — Phase 2 路线图](./docs/FreeformFillet-Phase2-Roadmap.md)
- [FreeformFillet — 已知问题与排查记录](./docs/FreeformFillet-Known-Issues.md)
- [FreeformSquare — Phase 2 路线图](./docs/FreeformSquare-Phase2-Roadmap.md)
- [FreeformRail — 需求与演进路线图](./docs/FreeformRail-Roadmap.md)
- [FreeformDraft — 需求与演进路线图](./docs/FreeformDraft-Roadmap.md)
- [FreeformAcceleratedSurface — 需求与演进路线图](./docs/FreeformAcceleratedSurface-Roadmap.md)
- [FreeformExtend — 交付总结与架构记录](./docs/FreeformExtend-Summary.md)
- [FreeformSymmetricModeling — 已知问题与排查记录](./docs/FreeformSymmetricModeling-Known-Issues.md)

---

## 参与贡献

欢迎提交 Issue 与 Pull Request！开始前请先阅读贡献指南：

- [CONTRIBUTING.zh-CN.md](./CONTRIBUTING.zh-CN.md)（简体中文）
- [CONTRIBUTING.md](./CONTRIBUTING.md)（English）

## Bug 反馈与需求建议

如果在使用过程中遇到 Bug，或有新的功能需求与改进建议，欢迎通过以下方式反馈：

- **GitHub Issues**：[提交 Issue](https://github.com/jilmk5950/NTR-ALIAS/issues)
- **电子邮箱**：[zxxchow@gmail.com](mailto:zxxchow@gmail.com)

反馈 Bug 时建议附上 **Rhino 9** 版本号、涉及的命令名称、关键参数，以及截图或最小可复现 `.3dm` 文件以便快速定位。

<a id="sponsor"></a>
## 赞助支持 / Buy Me a Coffee

如果 **NTR Alias** 对你的 Rhino 9 曲面建模工作流有所帮助，欢迎通过 **支付宝** 请作者喝杯咖啡，支持项目持续迭代：

<p align="left">
  <img src="./docs/assets/alipay-sponsor.jpg" alt="支付宝赞助二维码" width="220" />
</p>

## 开源协议

本项目基于 [MIT License](./LICENSE) 开源 — Copyright (c) 2026 `jilmk5950`。

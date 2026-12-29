# 参与贡献 NTR Alias

[English](./CONTRIBUTING.md) | **简体中文**

感谢你对 **NTR Alias** 的关注与支持！本文档说明如何提交 Issue、配置开发环境、遵循仓库规范以及发起 Pull Request。

---

## 贡献方式

- **反馈问题（Bug）**：请在 GitHub Issue 中尽量提供：
  - **Rhino 9** 版本号与操作系统信息。
  - 涉及的命令名称（如 `FreeformFillet`、`FreeformRail`）与关键参数设置。
  - 预期结果与实际表现；如条件允许，请附带截图或最小可复现的 `.3dm` 测试文件。
- **功能建议**：通过 Issue 描述期望的曲面/曲线建模工作流（如有对应的 Alias 参考功能请一并注明）。
- **代码、测试与文档**：欢迎通过 Pull Request 改进数学求解器、Rhino 9 交互体验、`xUnit` 单元测试覆盖率或技术文档。

---

## 开发环境与验证

### 环境要求

- **Rhino 9**（兼容 `RhinoCommon 9.0.26300.9401`）
- **.NET 8.0 SDK**
- **PowerShell 7（`pwsh`）**（可选，用于运行工具脚本）

### 构建与单元测试

```powershell
dotnet build FreeformBlend.sln -c Release
dotnet test FreeformBlend.sln -c Release
```

### 可选本地开发工具

安装仓库 Git Hooks，可在提交时自动更新本地离线 HTML 工作台（`docs/workbench.html`，已在 `.gitignore` 中忽略）：

```powershell
pwsh -File tools/Install-GitHooks.ps1
```

---

## 架构与编码规范

- **保持 Core 层纯净**：`src/FreeformBlend.Core` 必须保持为纯 `.NET 8.0` 类库，**禁止引入 `RhinoCommon` 依赖**，以确保全部求解器与连续性分析器均可在 `tests/FreeformBlend.Core.Tests` 中无头运行 `xUnit` 测试。
- **Rhino 插件层**：命令入口、UI 浮动面板、`DisplayConduit` / `MouseCallback` 交互、几何适配以及 `UserDictionary` / `ReplayHistory` 持久化统一放在 `src/FreeformBlend.Rhino`。
- **C# 规范**：
  - 遵循 `Directory.Build.props` 配置（`Nullable=enable`、`ImplicitUsings=enable`、`LangVersion=latest`）。
  - 保持修改范围最小化（Minimal Diff），避免夹带无关重构或大面积格式化。
  - 代码注释（Comments）请统一使用清晰、地道的**英文**，重点解释非显而易见的几何/算法不变量。
- **命令与工具栏元数据**：若新增或重命名 Rhino 命令，请同步更新 `tools/workbench-manifest.json`，并视情况通过 `tools/GenerateToolbarRui.ps1` 重新生成 `src/FreeformBlend.Rhino/Resources/FreeformBlend.rui`。

---

## 分支、提交信息与 Pull Request

1. Fork 本仓库并基于 `main` 创建功能分支（例如 `feat/rail-view-plane`、`fix/fillet-loop-trim`）。
2. 提交信息采用简洁的**英文 Conventional Commits** 格式：
   - `feat(scope): ...` — 新功能或新命令
   - `fix(scope): ...` — 问题修复
   - `refactor(scope): ...` — 不改变行为的代码重构
   - `docs: ...` — 文档更新
   - `chore: ...` — 构建、工具或日常维护
3. 发起 PR 前，请确认 `dotnet build FreeformBlend.sln -c Release` 与 `dotnet test FreeformBlend.sln -c Release` 均已通过。
4. 若涉及视口交互或 UI 改动，请在 PR 描述中附上简明的 **Rhino 9** 手工验证记录（有截图更佳）。

---

## 开源协议

向本仓库提交的任何贡献均默认遵循 [MIT License](./LICENSE)。

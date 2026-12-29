# Contributing to NTR Alias

**English** | [简体中文](./CONTRIBUTING.zh-CN.md)

Thank you for your interest in contributing to **NTR Alias**! This guide explains how to report issues, set up your development environment, follow repository conventions, and submit pull requests.

---

## How to Contribute

- **Report Bugs**: Open a GitHub Issue including:
  - Your **Rhino 9** version/build and OS.
  - The command name (e.g., `FreeformFillet`, `FreeformRail`) and key parameters used.
  - Expected vs. actual behavior, plus screenshots or a minimal `.3dm` reproduction file when possible.
- **Suggest Features**: Open an Issue describing the surfacing/curve workflow you need (including an Alias reference if applicable).
- **Submit Code, Tests, or Docs**: Improvements to solvers, Rhino 9 interactions, xUnit test coverage, and documentation are all welcome via Pull Requests.

---

## Development Environment & Verification

### Prerequisites

- **Rhino 9** (compatible with `RhinoCommon 9.0.26300.9401`)
- **.NET 8.0 SDK**
- **PowerShell 7 (`pwsh`)** (optional, for tooling scripts)

### Build & Test

```powershell
dotnet build FreeformBlend.sln -c Release
dotnet test FreeformBlend.sln -c Release
```

### Optional Local Tooling

Install repository Git hooks to keep the local offline HTML workbench (`docs/workbench.html`, ignored by Git) up to date:

```powershell
pwsh -File tools/Install-GitHooks.ps1
```

---

## Architecture & Coding Guidelines

- **Keep Core Pure**: `src/FreeformBlend.Core` must remain pure `.NET 8.0` with **zero `RhinoCommon` dependencies** so all math solvers and continuity analyzers can be tested headlessly in `tests/FreeformBlend.Core.Tests` (`xUnit`).
- **Rhino Integration Layer**: Place Rhino commands, UI dialogs, `DisplayConduit` / `MouseCallback` interactions, geometry adapters, and `UserDictionary` / `ReplayHistory` persistence inside `src/FreeformBlend.Rhino`.
- **C# Conventions**:
  - Follow `Directory.Build.props` settings (`Nullable=enable`, `ImplicitUsings=enable`, `LangVersion=latest`).
  - Keep changes focused and minimal (avoid unrelated refactors or mass reformatting).
  - Write clear **English code comments** for non-obvious geometry/algorithm invariants.
- **Commands & Toolbar Metadata**: If you add or rename a Rhino command, update `tools/workbench-manifest.json` and regenerate `src/FreeformBlend.Rhino/Resources/FreeformBlend.rui` via `tools/GenerateToolbarRui.ps1` as appropriate.

---

## Branching, Commit Messages & Pull Requests

1. Fork the repository and create a branch from `main` (e.g., `feat/rail-view-plane`, `fix/fillet-loop-trim`).
2. Use concise **English Conventional Commits**:
   - `feat(scope): ...` — new features or commands
   - `fix(scope): ...` — bug fixes
   - `refactor(scope): ...` — code restructuring without behavior change
   - `docs: ...` — documentation updates
   - `chore: ...` — build, tooling, or maintenance tasks
3. Verify both `dotnet build FreeformBlend.sln -c Release` and `dotnet test FreeformBlend.sln -c Release` pass before opening a PR.
4. For interactive, viewport, or UI changes, include brief manual **Rhino 9** verification notes (and screenshots if helpful) in the PR description.

---

## License

By contributing to this repository, you agree that your contributions will be licensed under the [MIT License](./LICENSE).

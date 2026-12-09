# FreeformBlend for Rhino 9

Alias-style **Freeform Blend** surfacing plugin for **Rhino 9** (`net8.0`), focused on Class-A workflows:

- **Explicit Single-Span Control**: Explicitly lock U/V degrees (1–9) and span counts (default `1x1` single-span Bézier) with live G0/G1/G2 boundary deviation metrics.
- **Edge Align**: Independent Start / End alignment modes (`Default`, `Edge`, `ConnectEnds`, `ProjectX`, `ProjectY`, `ProjectZ`, `ProjectVector`) while strictly preserving tangent-plane continuity.
- **3D Viewport Manipulators**: Non-blocking `DisplayConduit` + `MouseCallback` for dragging Form Factor 1/2 arrows (hold `Shift` for symmetric scaling) and Modify Range boundary grips directly in the viewport, alongside optional live CV Control Hull and green/red continuity badges.
- **History & Query Edit**: Full parameter serialization to `ObjectAttributes.UserDictionary` (persisted in `.3dm` files) + native Rhino `ReplayHistory` automatic updates when parent surfaces change + `FreeformBlendEdit` command to re-open handles and controls at any time.

## Build & Test

```powershell
dotnet build FreeformBlend.sln -c Release
dotnet test FreeformBlend.sln -c Release
```

Compiled plugin output:
- `src\FreeformBlend.Rhino\bin\Release\net8.0\FreeformBlend.rhp`
- `src\FreeformBlend.Rhino\bin\Release\net8.0\FreeformBlend.Core.dll`

## Loading in Rhino 9

1. Open **Rhino 9**.
2. Drag and drop `src\FreeformBlend.Rhino\bin\Release\net8.0\FreeformBlend.rhp` directly into the Rhino 9 viewport (or load via `PlugInManager`).
3. Keep `FreeformBlend.Core.dll` in the same folder as `FreeformBlend.rhp`.

## Commands

- `FreeformBlend`: Select two surface edges (or curves) to launch the interactive floating panel and 3D viewport handles.
- `FreeformBlendEdit`: Select any previously created Freeform Blend surface to re-enter interactive editing (Query Edit) with all saved parameters and handles restored.

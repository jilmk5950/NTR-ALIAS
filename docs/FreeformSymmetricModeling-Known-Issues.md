# Freeform Symmetric Modeling — 遗留问题与排查记录（Known Issues & Investigation Notes）

> 更新日期：2026-12-26  
> 当前稳定基线：`main` · `392aef8`（核心对称建模功能与 525 项单元测试均正常）

---

## 一、已知待解决问题：移动对称建模物件的控制点后，Rhino 原生 Gumball 消失

### 1. 现象描述
- 对曲线或单面曲面执行 `FreeformSymmetricModeling` 建立对称构造历史后，开启控制点（`PointsOn` / `F10`）并选中控制点使用 Rhino 原生 Gumball 拖拽移动。
- 松开鼠标后，另一侧镜像控制点与曲面已正常实时同步更新（`84842a0` 已修复视口重绘延迟），**但 Rhino 原生 Gumball 控件会消失**，需要重新点选控制点才会再次出现。

### 2. 已查明根因
- 对称历史更新位于 `BlendHistoryManager` 的 `RhinoApp.Idle` Phase 0（`SymmetricModelingHistoryHandler.TryUpdateForSelfEdit`），更新几何体需调用 `doc.Objects.Replace`（或 `doc.Objects.GripUpdate`）+ `doc.Objects.ModifyAttributes`。
- 该替换发生在原生 Gumball 拖拽命令结束之后的 `Idle` 回调中，会触发 Rhino 内部 `OnReplaceObject` 事件，使 Rhino 的 `CRhinoAutoGumball` 控制器主动隐藏/失效。
- 反编译检查 `RhinoCommon.dll` IL 确认：`ObjectTable.Select(ObjRef, ...)` 底层仅直接转发至 `CRhinoObject_Select(...)`，仅恢复控制点底层选中标志（控制点呈黄色高亮），并不能可靠唤醒 Rhino 内部 AutoGumball 控制器重新附着显示。

### 3. 已尝试方案与回退原因（后续避免重复踩坑）
1. **尝试 A：`GripObject.Select(...)` / `doc.Objects.Select(new ObjRef(g), ...)` 恢复选中态**
   - 结果：控制点已恢复黄色选中高亮，但原生 AutoGumball 依然不显示。
2. **尝试 B：改用 `GripObject.CurrentLocation` + `doc.Objects.GripUpdate(obj, true)` 更新，配合 `EndUndoRecord` 后下一拍 `Idle` 执行三层唤醒（选中态 `false->true` 跃迁、`ModelAidSettings.AutoGumballEnabled` 切换、`_Gumball _Off _Gumball _On`）**
   - 结果：在 Rhino 9 实测中仍无法稳定保持原生 Gumball 可见。
3. **尝试 C：使用 `GumballDisplayConduit(ActiveSpace.ModelSpace)` + `MouseCallback` 自研常驻自定义对称 Gumball**
   - 结果：虽然不会消失且可实时预览，但自定义 `MouseCallback` 接管的操作轴在交互手感、快捷键/数值输入、对齐模式（CPlane/Object/World）、点选与拖拽衔接等方面与 Rhino 原生 Gumball 存在明显体验落差，已按用户要求整体回退至 `HEAD`（`392aef8`）。

### 4. 后续可调研方向
1. **研究 Rhino 原生 `CustomObjectGrips` / `RhinoObjectGrips` 或 `Transform` 期间同步**：验证能否在 Rhino 原生 `GripUpdate` / 拖拽事务内部（而非事后 `Idle` 二次 `Replace`）完成对称点更新，从而不触发原生 AutoGumball 的二次 `OnReplaceObject` 失效。
2. **排查 `ModifyAttributes` 对 AutoGumball 的影响**：验证若对称元数据改存为不触发 `ModifyObjectAttributes` 替换事件的轻量内存映射（或延迟到保存文档时写回 `UserDictionary`），仅用单次 `GripUpdate` 是否可保活原生 Gumball。
3. **Alias 风格专用 CV 雕塑命令（可选补充）**：仿照 Alias `Transform CV`，提供一个带实时镜像与 UVN/XYZ 拖拽的独立雕塑工具，与 Rhino 原生点编辑互补。

<#
.SYNOPSIS
    Generates FreeformBlend.rui (Rhino 8/9 SVG-native toolbar file) from the standalone SVG icons.
.DESCRIPTION
    Builds a deterministic RhinoUI v5.0 XML toolbar container with:
    - 1 Toolbar Group + 1 Toolbar ("NTR Alias")
    - 17 buttons organized by workflow (Surface Creation -> Surface Edit & Align -> Curve Tools)
    - 28 bilingual (English + Simplified Chinese) macros (11 buttons map Query Edit to Right-Click)
    - 17 embedded Light/Dark SVG icon entries
#>
[CmdletBinding()]
param(
    [string]$IconsDir = (Join-Path $PSScriptRoot "..\src\FreeformBlend.Rhino\Resources\Icons"),
    [string]$OutputPath = (Join-Path $PSScriptRoot "..\src\FreeformBlend.Rhino\Resources\FreeformBlend.rui")
)

$ErrorActionPreference = "Stop"

# Deterministic GUID helper using MD5 over a fixed namespace string so repeated runs keep stable IDs.
function New-DeterministicGuid {
    param([string]$Seed)
    $md5 = [System.Security.Cryptography.MD5]::Create()
    try {
        $bytes = [System.Text.Encoding]::UTF8.GetBytes("FreeformBlend.Rui::$Seed")
        $hash = $md5.ComputeHash($bytes)
        return ([Guid]::new($hash)).ToString("D")
    } finally {
        $md5.Dispose()
    }
}

function Escape-Xml {
    param([string]$Text)
    return [System.Security.SecurityElement]::Escape($Text)
}

$buttons = @(
    # Group 1: Surface Creation
    @{
        Icon          = "FreeformBlend"
        ShortText     = "Blend"
        LeftCommand   = "FreeformBlend"
        LeftTooltip   = "Freeform Blend (自由曲面混接)"
        RightCommand  = "FreeformBlendEdit"
        RightTooltip  = "Edit Freeform Blend (编辑自由曲面混接)"
    },
    @{
        Icon          = "FreeformFillet"
        ShortText     = "Fillet"
        LeftCommand   = "FreeformFillet"
        LeftTooltip   = "Surface Fillet (曲面圆角)"
        RightCommand  = "FreeformFilletEdit"
        RightTooltip  = "Edit Surface Fillet (编辑曲面圆角)"
    },
    @{
        Icon          = "FreeformSquare"
        ShortText     = "Square"
        LeftCommand   = "FreeformSquare"
        LeftTooltip   = "Freeform Square (四边面)"
        RightCommand  = "FreeformSquareEdit"
        RightTooltip  = "Edit Freeform Square (编辑四边面)"
    },
    @{
        Icon          = "FreeformRail"
        ShortText     = "Rail"
        LeftCommand   = "FreeformRail"
        LeftTooltip   = "Freeform Rail (单轨/双轨扫掠曲面)"
        RightCommand  = "FreeformRailEdit"
        RightTooltip  = "Edit Freeform Rail (编辑单轨/双轨扫掠曲面)"
    },
    @{
        Icon          = "FreeformDraft"
        ShortText     = "Draft"
        LeftCommand   = "FreeformDraft"
        LeftTooltip   = "Multi-Surface Draft (多曲面拔模/翻边)"
        RightCommand  = "FreeformDraftEdit"
        RightTooltip  = "Edit Multi-Surface Draft (编辑多曲面拔模/翻边)"
    },
    @{
        Icon          = "FreeformAcceleratedSurface"
        ShortText     = "AccSrf"
        LeftCommand   = "FreeformAcceleratedSurface"
        LeftTooltip   = "Accelerated Surface (加速曲面)"
        RightCommand  = "FreeformAcceleratedSurfaceEdit"
        RightTooltip  = "Edit Accelerated Surface (编辑加速曲面)"
    },
    @{ IsSeparator = $true; Id = "Sep.SurfaceCreateToEdit" },
    # Group 2: Surface / Object Edit & Align
    @{
        Icon          = "FreeformAlign"
        ShortText     = "Align"
        LeftCommand   = "FreeformAlign"
        LeftTooltip   = "Freeform Align (曲面/曲线对齐)"
        RightCommand  = "FreeformAlignEdit"
        RightTooltip  = "Edit Freeform Align (编辑曲面/曲线对齐)"
    },
    @{
        Icon          = "FreeformSymmetryAlign"
        ShortText     = "SymAlign"
        LeftCommand   = "FreeformSymmetryAlign"
        LeftTooltip   = "Symmetry Plane Align (对称平面对齐)"
        RightCommand  = "FreeformSymmetryAlignEdit"
        RightTooltip  = "Edit Symmetry Plane Align (编辑对称平面对齐)"
    },
    @{
        Icon          = "FreeformSymmetricModeling"
        ShortText     = "SymModel"
        LeftCommand   = "FreeformSymmetricModeling"
        LeftTooltip   = "Symmetric Modeling (对称建模)"
        RightCommand  = "FreeformSymmetricModelingEdit"
        RightTooltip  = "Edit Symmetric Modeling (编辑对称建模)"
    },
    @{
        Icon          = "FreeformExtend"
        ShortText     = "Extend"
        LeftCommand   = "FreeformExtend"
        LeftTooltip   = "Surface Extend (沿边延伸)"
        RightCommand  = $null
        RightTooltip  = $null
    },
    @{
        Icon          = "FreeformPlanarizeHull"
        ShortText     = "PlanHull"
        LeftCommand   = "FreeformPlanarizeHull"
        LeftTooltip   = "Planarize Hull (控制点行平面化)"
        RightCommand  = $null
        RightTooltip  = $null
    },
    @{
        Icon          = "FreeformSmooth"
        ShortText     = "Smooth"
        LeftCommand   = "FreeformSmooth"
        LeftTooltip   = "Freeform Smooth (曲面/曲线光顺)"
        RightCommand  = $null
        RightTooltip  = $null
    },
    @{
        Icon          = "FreeformTrimConvert"
        ShortText     = "TrimConv"
        LeftCommand   = "FreeformTrimConvert"
        LeftTooltip   = "Trim Convert (修剪面转换)"
        RightCommand  = $null
        RightTooltip  = $null
    },
    @{ IsSeparator = $true; Id = "Sep.SurfaceEditToCurve" },
    # Group 3: Curve Tools
    @{
        Icon          = "FreeformCurveBlend"
        ShortText     = "CrvBlend"
        LeftCommand   = "FreeformCurveBlend"
        LeftTooltip   = "Curve Blend (曲线混接)"
        RightCommand  = "FreeformCurveBlendEdit"
        RightTooltip  = "Edit Curve Blend (编辑曲线混接)"
    },
    @{
        Icon          = "FreeformCurveFillet"
        ShortText     = "CrvFillet"
        LeftCommand   = "FreeformCurveFillet"
        LeftTooltip   = "Curve Fillet (曲线圆角)"
        RightCommand  = "FreeformCurveFilletEdit"
        RightTooltip  = "Edit Curve Fillet (编辑曲线圆角)"
    },
    @{
        Icon          = "FreeformCurvePlanarize"
        ShortText     = "CrvPlanar"
        LeftCommand   = "FreeformCurvePlanarize"
        LeftTooltip   = "Curve Planarize (曲线平面化)"
        RightCommand  = $null
        RightTooltip  = $null
    },
    @{
        Icon          = "FreeformCurveStretch"
        ShortText     = "CrvStretch"
        LeftCommand   = "FreeformCurveStretch"
        LeftTooltip   = "Curve Stretch (曲线拉伸)"
        RightCommand  = $null
        RightTooltip  = $null
    }
)

$ruiGuid        = New-DeterministicGuid "RuiFile"
$groupGuid      = New-DeterministicGuid "ToolbarGroup.FreeformBlend"
$dockBarGuid    = New-DeterministicGuid "DockBar.FreeformBlend"
$dockBarGuid64  = New-DeterministicGuid "DockBar64.FreeformBlend"
$groupItemGuid  = New-DeterministicGuid "ToolbarGroupItem.FreeformBlend"
$toolbarGuid    = New-DeterministicGuid "Toolbar.FreeformBlend"

$toolbarItemsXml = New-Object System.Text.StringBuilder
$macrosXml       = New-Object System.Text.StringBuilder
$iconsXml        = New-Object System.Text.StringBuilder

foreach ($btn in $buttons) {
    if ($btn.IsSeparator) {
        $sepGuid = New-DeterministicGuid $btn.Id
        [void]$toolbarItemsXml.AppendLine("      <tool_bar_separator guid=`"$sepGuid`" />")
        continue
    }

    $iconName = $btn.Icon
    $svgPath = Join-Path $IconsDir "$iconName.svg"
    if (-not (Test-Path $svgPath)) {
        throw "Missing SVG icon file: $svgPath"
    }

    $lightSvg = (Get-Content -Path $svgPath -Raw -Encoding UTF8).Trim()
    # Slightly brighten muted dashed guide strokes for crisp contrast on dark Rhino toolbars.
    $darkSvg = $lightSvg.Replace('stroke="#64748B"', 'stroke="#94A3B8"')

    $iconGuid       = New-DeterministicGuid "Icon.$iconName"
    $itemGuid       = New-DeterministicGuid "ToolbarItem.$iconName"
    $leftMacroGuid  = New-DeterministicGuid "Macro.$($btn.LeftCommand)"
    $rightMacroGuid = if ($btn.RightCommand) { New-DeterministicGuid "Macro.$($btn.RightCommand)" } else { $null }

    # Toolbar item
    [void]$toolbarItemsXml.AppendLine("      <tool_bar_item guid=`"$itemGuid`">")
    [void]$toolbarItemsXml.AppendLine("        <left_macro_id>$leftMacroGuid</left_macro_id>")
    if ($rightMacroGuid) {
        [void]$toolbarItemsXml.AppendLine("        <right_macro_id>$rightMacroGuid</right_macro_id>")
    }
    [void]$toolbarItemsXml.AppendLine("      </tool_bar_item>")

    # Left-click macro
    $leftTipEsc = Escape-Xml $btn.LeftTooltip
    $shortEsc   = Escape-Xml $btn.ShortText
    [void]$macrosXml.AppendLine("    <macro_item guid=`"$leftMacroGuid`" bitmap_id=`"$iconGuid`">")
    [void]$macrosXml.AppendLine("      <text>")
    [void]$macrosXml.AppendLine("        <locale_1033>$leftTipEsc</locale_1033>")
    [void]$macrosXml.AppendLine("        <locale_2052>$leftTipEsc</locale_2052>")
    [void]$macrosXml.AppendLine("      </text>")
    [void]$macrosXml.AppendLine("      <tooltip>")
    [void]$macrosXml.AppendLine("        <locale_1033>$leftTipEsc</locale_1033>")
    [void]$macrosXml.AppendLine("        <locale_2052>$leftTipEsc</locale_2052>")
    [void]$macrosXml.AppendLine("      </tooltip>")
    [void]$macrosXml.AppendLine("      <button_text>")
    [void]$macrosXml.AppendLine("        <locale_1033>$shortEsc</locale_1033>")
    [void]$macrosXml.AppendLine("        <locale_2052>$shortEsc</locale_2052>")
    [void]$macrosXml.AppendLine("      </button_text>")
    [void]$macrosXml.AppendLine("      <script>! _$($btn.LeftCommand)</script>")
    [void]$macrosXml.AppendLine("    </macro_item>")

    # Right-click Edit macro (when available)
    if ($rightMacroGuid) {
        $rightTipEsc = Escape-Xml $btn.RightTooltip
        $editShort   = Escape-Xml "$($btn.ShortText)Edit"
        [void]$macrosXml.AppendLine("    <macro_item guid=`"$rightMacroGuid`" bitmap_id=`"$iconGuid`">")
        [void]$macrosXml.AppendLine("      <text>")
        [void]$macrosXml.AppendLine("        <locale_1033>$rightTipEsc</locale_1033>")
        [void]$macrosXml.AppendLine("        <locale_2052>$rightTipEsc</locale_2052>")
        [void]$macrosXml.AppendLine("      </text>")
        [void]$macrosXml.AppendLine("      <tooltip>")
        [void]$macrosXml.AppendLine("        <locale_1033>$rightTipEsc</locale_1033>")
        [void]$macrosXml.AppendLine("        <locale_2052>$rightTipEsc</locale_2052>")
        [void]$macrosXml.AppendLine("      </tooltip>")
        [void]$macrosXml.AppendLine("      <button_text>")
        [void]$macrosXml.AppendLine("        <locale_1033>$editShort</locale_1033>")
        [void]$macrosXml.AppendLine("        <locale_2052>$editShort</locale_2052>")
        [void]$macrosXml.AppendLine("      </button_text>")
        [void]$macrosXml.AppendLine("      <script>! _$($btn.RightCommand)</script>")
        [void]$macrosXml.AppendLine("    </macro_item>")
    }

    # Light & Dark SVG icon entry
    $indentedLight = ($lightSvg -split "`r?`n" | ForEach-Object { "        $_" }) -join "`r`n"
    $indentedDark  = ($darkSvg  -split "`r?`n" | ForEach-Object { "        $_" }) -join "`r`n"
    [void]$iconsXml.AppendLine("    <icon guid=`"$iconGuid`" name=`"$iconName.svg`">")
    [void]$iconsXml.AppendLine("      <light>")
    [void]$iconsXml.AppendLine($indentedLight)
    [void]$iconsXml.AppendLine("      </light>")
    [void]$iconsXml.AppendLine("      <dark>")
    [void]$iconsXml.AppendLine($indentedDark)
    [void]$iconsXml.AppendLine("      </dark>")
    [void]$iconsXml.AppendLine("    </icon>")
}

$ruiContent = @"
<?xml version="1.0" encoding="utf-8"?>
<RhinoUI major_ver="5" minor_ver="0" guid="$ruiGuid">
  <extend_rhino_menus />
  <menus />
  <tool_bar_groups>
    <tool_bar_group guid="$groupGuid" dock_bar_guid="$dockBarGuid" dock_bar_guid64="$dockBarGuid64" active_tool_bar_group="$groupItemGuid" single_file="False" hide_single_tab="False" point_floating="200,200">
      <text>
        <locale_1033>NTR Alias</locale_1033>
        <locale_2052>NTR Alias</locale_2052>
      </text>
      <tool_bar_group_item guid="$groupItemGuid" major_version="1" minor_version="1">
        <text>
          <locale_1033>NTR Alias</locale_1033>
          <locale_2052>NTR Alias</locale_2052>
        </text>
        <tool_bar_id>$toolbarGuid</tool_bar_id>
      </tool_bar_group_item>
    </tool_bar_group>
  </tool_bar_groups>
  <tool_bars>
    <tool_bar guid="$toolbarGuid" item_display_style="bitmap_only">
      <text>
        <locale_1033>NTR Alias</locale_1033>
        <locale_2052>NTR Alias</locale_2052>
      </text>
$($toolbarItemsXml.ToString().TrimEnd())
    </tool_bar>
  </tool_bars>
  <macros>
$($macrosXml.ToString().TrimEnd())
  </macros>
  <icons>
$($iconsXml.ToString().TrimEnd())
  </icons>
  <bitmaps>
    <small_bitmap item_width="0" item_height="0" />
    <normal_bitmap item_width="0" item_height="0" />
    <large_bitmap item_width="0" item_height="0" />
  </bitmaps>
  <scripts />
</RhinoUI>
"@

$outDir = Split-Path -Parent $OutputPath
if (-not (Test-Path $outDir)) {
    New-Item -ItemType Directory -Path $outDir -Force | Out-Null
}

$utf8NoBom = New-Object System.Text.UTF8Encoding($false)
[System.IO.File]::WriteAllText($OutputPath, $ruiContent, $utf8NoBom)

$btnCount = ($buttons | Where-Object { -not $_.IsSeparator }).Count
Write-Host "Generated $OutputPath successfully ($btnCount buttons)."

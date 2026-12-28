<#
.SYNOPSIS
    Configures repository Git hooks (.githooks) and generates docs/workbench.html immediately.
#>
[CmdletBinding()]
param()

$ErrorActionPreference = "Stop"
$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path

Push-Location $repoRoot
try {
    git config core.hooksPath .githooks
    Write-Host "[workbench] Configured core.hooksPath = .githooks"

    $updateScript = Join-Path $PSScriptRoot "Update-Workbench.ps1"
    & $updateScript
} finally {
    Pop-Location
}

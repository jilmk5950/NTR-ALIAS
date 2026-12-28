<#
.SYNOPSIS
    Generates the standalone offline HTML Command Development Workbench (docs/workbench.html).
.DESCRIPTION
    Combines curated metadata from tools/workbench-manifest.json with live repository scans:
    - Auto-discovers Rhino commands from src/FreeformBlend.Rhino/Commands/*Command.cs
    - Counts C# source files, lines of code, and xUnit runnable test cases
    - Detects Edit commands, History handlers, PreSelection panel support, and inline SVG icons
    - Parses Git history via UTF-8 ProcessStartInfo for commit stats, timeline, and daily velocity
    Compatible with both PowerShell 7 (pwsh) and Windows PowerShell 5.1 (powershell.exe).
#>
[CmdletBinding()]
param(
    [string]$OutputPath = "",
    [switch]$Quiet
)

$ErrorActionPreference = "Stop"
$utf8NoBom = New-Object System.Text.UTF8Encoding($false)

$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
if ([string]::IsNullOrWhiteSpace($OutputPath)) {
    $OutputPath = Join-Path $repoRoot "docs\workbench.html"
}

$manifestPath = Join-Path $PSScriptRoot "workbench-manifest.json"
$templatePath = Join-Path $PSScriptRoot "workbench.template.html"
$commandsDir  = Join-Path $repoRoot "src\FreeformBlend.Rhino\Commands"
$iconsDir     = Join-Path $repoRoot "src\FreeformBlend.Rhino\Resources\Icons"

if (-not (Test-Path $manifestPath)) { throw "Missing manifest: $manifestPath" }
if (-not (Test-Path $templatePath)) { throw "Missing template: $templatePath" }

# Runs git with explicit UTF-8 stdout decoding so non-ASCII commit subjects never mojibake.
function Invoke-GitUtf8 {
    param([string[]]$Arguments)
    $psi = New-Object System.Diagnostics.ProcessStartInfo
    $psi.FileName = "git"
    $psi.WorkingDirectory = $repoRoot
    $psi.UseShellExecute = $false
    $psi.RedirectStandardOutput = $true
    $psi.RedirectStandardError = $true
    $psi.CreateNoWindow = $true
    $psi.StandardOutputEncoding = $utf8NoBom
    $psi.StandardErrorEncoding = $utf8NoBom

    $allArgs = @("-c", "core.quotepath=false", "-c", "i18n.logOutputEncoding=utf-8") + $Arguments
    $escaped = $allArgs | ForEach-Object {
        if ($_ -match '[\s"]') { '"' + ($_.Replace('"', '\"')) + '"' } else { $_ }
    }
    $psi.Arguments = ($escaped -join " ")

    $proc = New-Object System.Diagnostics.Process
    $proc.StartInfo = $psi
    [void]$proc.Start()
    $stdout = $proc.StandardOutput.ReadToEnd()
    $stderr = $proc.StandardError.ReadToEnd()
    $proc.WaitForExit()
    if ($proc.ExitCode -ne 0) {
        throw "git command failed ($($proc.ExitCode)): $($psi.Arguments)`n$stderr"
    }
    return $stdout
}

function Normalize-RelPath {
    param([string]$FullPath)
    $rel = $FullPath.Substring($repoRoot.Length).TrimStart('\', '/')
    return $rel.Replace('\', '/')
}

# Counts runnable xUnit test cases: [Fact] = 1, [Theory] = count of [InlineData] (min 1).
function Get-TestCaseCount {
    param([string[]]$Lines)
    $count = 0
    $inTheory = $false
    $theoryDataCount = 0

    foreach ($line in $Lines) {
        $trim = $line.Trim()
        if ($trim.StartsWith("//")) { continue }

        if ($trim -match '^\[Fact(\(|\]|\s|$)') {
            $count++
            continue
        }
        if ($trim -match '^\[Theory(\(|\]|\s|$)') {
            if ($inTheory) {
                $count += if ($theoryDataCount -gt 0) { $theoryDataCount } else { 1 }
            }
            $inTheory = $true
            $theoryDataCount = 0
            continue
        }
        if ($inTheory) {
            if ($trim -match '^\[InlineData\(') {
                $theoryDataCount++
            } elseif ($trim -match '^(public|private|internal|protected)\s+') {
                $count += if ($theoryDataCount -gt 0) { $theoryDataCount } else { 1 }
                $inTheory = $false
                $theoryDataCount = 0
            }
        }
    }
    if ($inTheory) {
        $count += if ($theoryDataCount -gt 0) { $theoryDataCount } else { 1 }
    }
    return $count
}

# 1. Load manifest
$manifestJson = [System.IO.File]::ReadAllText($manifestPath, $utf8NoBom)
$manifest = $manifestJson | ConvertFrom-Json

# 2. Discover Rhino commands from source
$discoveredMain = New-Object System.Collections.Generic.List[string]
$discoveredEdit = New-Object System.Collections.Generic.HashSet[string]([System.StringComparer]::OrdinalIgnoreCase)

if (Test-Path $commandsDir) {
    Get-ChildItem -Path $commandsDir -Filter "*Command.cs" | Sort-Object Name | ForEach-Object {
        $text = [System.IO.File]::ReadAllText($_.FullName, $utf8NoBom)
        if ($text -match 'EnglishName\s*=>\s*"([^"]+)"') {
            $name = $Matches[1]
            if ($name.EndsWith("Edit", [System.StringComparison]::OrdinalIgnoreCase)) {
                [void]$discoveredEdit.Add($name)
            } else {
                $discoveredMain.Add($name)
            }
        }
    }
}

# Build mutable command list from manifest
$cmdList = New-Object System.Collections.Generic.List[object]
$knownIds = New-Object System.Collections.Generic.HashSet[string]([System.StringComparer]::OrdinalIgnoreCase)
foreach ($c in $manifest.commands) {
    [void]$knownIds.Add($c.id)
    $cmdList.Add($c)
}

# Auto-append any newly discovered command not yet registered in manifest
foreach ($name in $discoveredMain) {
    if (-not $knownIds.Contains($name)) {
        $editName = "${name}Edit"
        $hasEdit = $discoveredEdit.Contains($editName)
        $shortName = $name -replace '^Freeform', ''
        $cmdList.Add([pscustomobject]@{
            id           = $name
            shortText    = $shortName
            zhName       = $shortName
            group        = "surface-edit"
            editCommand  = if ($hasEdit) { $editName } else { $null }
            icon         = $name
            aliasRef     = "Auto-discovered command"
            status       = "discovered"
            phase        = "新发现待登记"
            progress     = 50
            summary      = "从 Commands 目录自动发现的新命令；可在 tools/workbench-manifest.json 中补充详情。"
            completed    = @()
            backlog      = @("在 tools/workbench-manifest.json 中补充中文说明、状态与文件匹配规则")
            knownIssues  = @()
            docs         = @()
            filePatterns = @($shortName)
        })
    }
}

# 3. Scan all C# files in src/ and tests/
$allFiles = New-Object System.Collections.Generic.List[object]
foreach ($rootSub in @("src", "tests")) {
    $dir = Join-Path $repoRoot $rootSub
    if (-not (Test-Path $dir)) { continue }
    Get-ChildItem -Path $dir -Recurse -Filter "*.cs" | Where-Object {
        $_.FullName -notmatch '\\(bin|obj)\\'
    } | ForEach-Object {
        $rel = Normalize-RelPath $_.FullName
        $lines = [System.IO.File]::ReadAllLines($_.FullName, $utf8NoBom)
        $testCount = 0
        if ($rel.StartsWith("tests/") -and $rel.EndsWith("Tests.cs")) {
            $testCount = Get-TestCaseCount -Lines $lines
        }
        $hasPreSel = $false
        if ($rel -match 'Dialog\.cs$') {
            $raw = [string]::Join("`n", $lines)
            if ($raw -match 'SetPreSelectionMode') { $hasPreSel = $true }
        }
        $allFiles.Add([pscustomobject]@{
            path          = $rel
            lines         = $lines.Length
            testCases     = $testCount
            hasPreSel     = $hasPreSel
        })
    }
}

# Precompile command regex patterns
$patternMap = @{}
foreach ($c in $cmdList) {
    $regexes = @()
    foreach ($p in @($c.filePatterns)) {
        if (-not [string]::IsNullOrWhiteSpace($p)) {
            $regexes += [regex]::new($p, [System.Text.RegularExpressions.RegexOptions]::IgnoreCase)
        }
    }
    $patternMap[$c.id] = $regexes
}

# 4. Parse Git metadata & history
$branch       = (Invoke-GitUtf8 @("rev-parse", "--abbrev-ref", "HEAD")).Trim()
$headHash     = (Invoke-GitUtf8 @("rev-parse", "HEAD")).Trim()
$shortHead    = (Invoke-GitUtf8 @("rev-parse", "--short", "HEAD")).Trim()
$dirtyOutput  = Invoke-GitUtf8 @("status", "--porcelain")
$dirtyCount   = @($dirtyOutput -split "`r?`n" | Where-Object { -not [string]::IsNullOrWhiteSpace($_) }).Count

$manifestEpochStr = (Invoke-GitUtf8 @("log", "-1", "--format=%ct", "--", "tools/workbench-manifest.json")).Trim()
[long]$manifestCommitEpoch = 0
if ($manifestEpochStr -match '^\d+$') { $manifestCommitEpoch = [long]$manifestEpochStr }

$logRaw = Invoke-GitUtf8 @("log", "--name-only", "--format====COMMIT===%n%H|%h|%ad|%at|%an|%s", "--date=short")
$commits = New-Object System.Collections.Generic.List[object]
$cmdRecentCommits = @{}
$cmdNewCommits = @{}
$cmdCommitCounts = @{}
$dateCounts = @{}

foreach ($c in $cmdList) {
    $cmdRecentCommits[$c.id] = New-Object System.Collections.Generic.List[object]
    $cmdNewCommits[$c.id] = New-Object System.Collections.Generic.List[object]
    $cmdCommitCounts[$c.id] = 0
}

$blocks = $logRaw -split "===COMMIT==="
foreach ($block in $blocks) {
    $lines = @($block -split "`r?`n" | Where-Object { -not [string]::IsNullOrWhiteSpace($_) })
    if ($lines.Count -eq 0) { continue }
    $header = $lines[0]
    $parts = $header -split "\|", 6
    if ($parts.Count -lt 6) { continue }

    $cHash    = $parts[0]
    $cShort   = $parts[1]
    $cDate    = $parts[2]
    [long]$cEpoch = 0
    if ($parts[3] -match '^\d+$') { $cEpoch = [long]$parts[3] }
    $cAuthor  = $parts[4]
    $cSubject = $parts[5]
    $changedFiles = if ($lines.Count -gt 1) { $lines[1..($lines.Count - 1)] } else { @() }

    # Match changed files to commands
    $touchedCmds = New-Object System.Collections.Generic.List[string]
    foreach ($c in $cmdList) {
        $matched = $false
        $regexes = $patternMap[$c.id]
        foreach ($f in $changedFiles) {
            $normF = $f.Replace('\', '/')
            foreach ($rx in $regexes) {
                if ($rx.IsMatch($normF)) {
                    $matched = $true
                    break
                }
            }
            if ($matched) { break }
        }
        if ($matched) {
            $touchedCmds.Add($c.id)
            $cmdCommitCounts[$c.id] = $cmdCommitCounts[$c.id] + 1
            $entryObj = [pscustomobject]@{
                shortHash = $cShort
                date      = $cDate
                subject   = $cSubject
            }
            if ($cmdRecentCommits[$c.id].Count -lt 15) {
                $cmdRecentCommits[$c.id].Add($entryObj)
            }
            if ($manifestCommitEpoch -gt 0 -and $cEpoch -gt $manifestCommitEpoch) {
                $cmdNewCommits[$c.id].Add($entryObj)
            }
        }
    }

    if ($dateCounts.ContainsKey($cDate)) { $dateCounts[$cDate]++ } else { $dateCounts[$cDate] = 1 }

    $commits.Add([pscustomobject]@{
        hash       = $cHash
        shortHash  = $cShort
        date       = $cDate
        author     = $cAuthor
        subject    = $cSubject
        filesCount = $changedFiles.Count
        commands   = $touchedCmds.ToArray()
    })
}

$activityByDate = @($dateCounts.Keys | Sort-Object | ForEach-Object {
    [pscustomobject]@{ date = $_; count = $dateCounts[$_] }
})

$headCommit = if ($commits.Count -gt 0) { $commits[0] } else { $null }

# Helper to auto-discover command docs and extract live "> **文档状态**：..." line
$docsDir = Join-Path $repoRoot "docs"
function Get-LiveDocInfo {
    param(
        [string]$CmdId,
        [object[]]$ManifestDocs
    )
    $mergedDocs = New-Object System.Collections.Generic.List[object]
    $seenPaths = New-Object System.Collections.Generic.HashSet[string]([System.StringComparer]::OrdinalIgnoreCase)

    foreach ($d in @($ManifestDocs)) {
        if ($d -and -not [string]::IsNullOrWhiteSpace($d.path) -and $seenPaths.Add($d.path)) {
            $mergedDocs.Add($d)
        }
    }

    if (Test-Path $docsDir) {
        Get-ChildItem -Path $docsDir -Filter "$CmdId*.md" -ErrorAction SilentlyContinue | Sort-Object Name | ForEach-Object {
            $relDoc = Normalize-RelPath $_.FullName
            if ($seenPaths.Add($relDoc)) {
                $label = [System.IO.Path]::GetFileNameWithoutExtension($_.Name) -replace "^$CmdId-", ""
                $mergedDocs.Add([pscustomobject]@{ label = $label; path = $relDoc })
            }
        }
    }

    # Prefer Roadmap, then Summary markdown doc
    $primaryDoc = $mergedDocs | Where-Object { $_.path -match 'Roadmap.*\.md$' } | Select-Object -First 1
    if (-not $primaryDoc) {
        $primaryDoc = $mergedDocs | Where-Object { $_.path -match 'Summary.*\.md$' } | Select-Object -First 1
    }

    $liveStatus = ""
    [long]$docEpoch = 0
    if ($primaryDoc) {
        $fullDocPath = Join-Path $repoRoot ($primaryDoc.path.Replace('/', '\'))
        if (Test-Path $fullDocPath) {
            $docText = [System.IO.File]::ReadAllText($fullDocPath, $utf8NoBom)
            if ($docText -match '(?m)^>\s*\*\*文档状态\*\*\s*[：:]\s*(.+?)\s*$') {
                $clean = $Matches[1] -replace '\*\*', '' -replace '`', ''
                $liveStatus = $clean.Trim()
            }
            $docEpochStr = (Invoke-GitUtf8 @("log", "-1", "--format=%ct", "--", $primaryDoc.path)).Trim()
            if ($docEpochStr -match '^\d+$') { $docEpoch = [long]$docEpochStr }
        }
    }

    return [pscustomobject]@{
        docs        = $mergedDocs.ToArray()
        liveStatus  = $liveStatus
        docEpoch    = $docEpoch
    }
}

# 5. Assemble enriched command objects
$enrichedCommands = New-Object System.Collections.Generic.List[object]
$statusCounts = @{}
foreach ($st in $manifest.statuses) { $statusCounts[$st.id] = 0 }

$progressSum = 0
$editCmdCount = 0
$histCmdCount = 0
$preSelCmdCount = 0
$iconCmdCount = 0
$totalKnownIssues = 0
$totalBacklogItems = 0

foreach ($c in $cmdList) {
    $regexes = $patternMap[$c.id]
    $matchedFiles = New-Object System.Collections.Generic.List[object]
    $cmdLines = 0
    $cmdTests = 0
    $hasHistory = $false
    $hasPreSel = $false

    foreach ($f in $allFiles) {
        $isMatch = $false
        foreach ($rx in $regexes) {
            if ($rx.IsMatch($f.path)) {
                $isMatch = $true
                break
            }
        }
        if ($isMatch) {
            $matchedFiles.Add([pscustomobject]@{
                path      = $f.path
                lines     = $f.lines
                testCases = $f.testCases
            })
            $cmdLines += $f.lines
            $cmdTests += $f.testCases
            if ($f.path -match 'HistoryHandler\.cs$') { $hasHistory = $true }
            if ($f.path -match '(BlendDefinition|CurveBlendDefinition)\.cs$') { $hasHistory = $true }
            if ($f.hasPreSel) { $hasPreSel = $true }
        }
    }

    $hasEdit = $false
    if ($c.editCommand -and $discoveredEdit.Contains($c.editCommand)) {
        $hasEdit = $true
    } elseif ($discoveredEdit.Contains("$($c.id)Edit")) {
        $hasEdit = $true
    }

    $iconSvg = ""
    $hasIcon = $false
    if (-not [string]::IsNullOrWhiteSpace($c.icon)) {
        $svgPath = Join-Path $iconsDir "$($c.icon).svg"
        if (Test-Path $svgPath) {
            $iconSvg = ([System.IO.File]::ReadAllText($svgPath, $utf8NoBom)).Trim()
            $hasIcon = $true
        }
    }

    if ($hasEdit) { $editCmdCount++ }
    if ($hasHistory) { $histCmdCount++ }
    if ($hasPreSel) { $preSelCmdCount++ }
    if ($hasIcon) { $iconCmdCount++ }

    $issuesArr = @($c.knownIssues)
    $backlogArr = @($c.backlog)
    $totalKnownIssues += $issuesArr.Count
    $totalBacklogItems += $backlogArr.Count

    $recent = $cmdRecentCommits[$c.id]
    $newSinceManifest = $cmdNewCommits[$c.id]
    $lastCm = if ($recent.Count -gt 0) { $recent[0] } else { $null }

    $docInfo = Get-LiveDocInfo -CmdId $c.id -ManifestDocs @($c.docs)
    $effStatus = $c.status
    $effPhase = $c.phase
    $effProgress = [int]$c.progress
    $autoSynced = $false

    if ($manifestCommitEpoch -gt 0 -and $docInfo.docEpoch -gt $manifestCommitEpoch -and ($effStatus -eq "in_progress" -or $effStatus -eq "phase1_done")) {
        if ($docInfo.liveStatus -match '(已全部收口|已收尾|已交付验收|已完成)' -and $issuesArr.Count -eq 0) {
            $effStatus = "stable"
            $effProgress = [math]::Max($effProgress, 95)
            $shortPrefix = ($docInfo.liveStatus -split '[（(]')[0].Trim()
            if ($shortPrefix.Length -gt 26) { $shortPrefix = $shortPrefix.Substring(0, 26) }
            $effPhase = if ($shortPrefix) { $shortPrefix } else { $effPhase }
            $autoSynced = $true
        } elseif ($newSinceManifest.Count -gt 0) {
            foreach ($nc in $newSinceManifest) {
                if ($nc.subject -match 'Phase\s+(\d+)(?:\s+S(\d+))?') {
                    $pNum = $Matches[1]
                    $sNum = $Matches[2]
                    $effPhase = if ($sNum) { "Phase $pNum (S$sNum)" } else { "Phase $pNum" }
                    $autoSynced = $true
                    break
                }
            }
        }
    }

    $stKey = if ($statusCounts.ContainsKey($effStatus)) { $effStatus } else { "discovered" }
    $statusCounts[$stKey] = $statusCounts[$stKey] + 1
    $progressSum += $effProgress

    $enrichedCommands.Add([pscustomobject]@{
        id                      = $c.id
        shortText               = $c.shortText
        zhName                  = $c.zhName
        group                   = $c.group
        editCommand             = $c.editCommand
        aliasRef                = $c.aliasRef
        status                  = $effStatus
        phase                   = $effPhase
        progress                = $effProgress
        liveDocStatus           = $docInfo.liveStatus
        autoSynced              = $autoSynced
        newCommitsSinceManifest = $newSinceManifest.ToArray()
        summary                 = $c.summary
        completed               = @($c.completed)
        backlog                 = $backlogArr
        knownIssues             = $issuesArr
        docs                    = $docInfo.docs
        iconSvg                 = $iconSvg
        testCaseCount           = $cmdTests
        totalLines              = $cmdLines
        files                   = @($matchedFiles | Sort-Object path)
        capabilities            = [pscustomobject]@{
            hasEditCommand  = $hasEdit
            hasHistory      = $hasHistory
            hasPreSelection = $hasPreSel
            hasIcon         = $hasIcon
        }
        gitStats                = [pscustomobject]@{
            commitCount   = $cmdCommitCounts[$c.id]
            lastHash      = if ($lastCm) { $lastCm.shortHash } else { "" }
            lastDate      = if ($lastCm) { $lastCm.date } else { "" }
            lastSubject   = if ($lastCm) { $lastCm.subject } else { "" }
            recentCommits = $recent.ToArray()
        }
    })
}

$totalFiles = $allFiles.Count
$totalLines = ($allFiles | Measure-Object -Property lines -Sum).Sum
$totalTests = ($allFiles | Measure-Object -Property testCases -Sum).Sum
$avgProgress = if ($enrichedCommands.Count -gt 0) { [math]::Round($progressSum / $enrichedCommands.Count) } else { 0 }

$payload = [pscustomobject]@{
    generatedAt    = (Get-Date).ToString("yyyy-MM-dd HH:mm:ss")
    project        = $manifest.project
    statuses       = @($manifest.statuses)
    groups         = @($manifest.groups)
    git            = [pscustomobject]@{
        branch       = $branch
        headHash     = $headHash
        shortHead    = $shortHead
        headDate     = if ($headCommit) { $headCommit.date } else { "" }
        headSubject  = if ($headCommit) { $headCommit.subject } else { "" }
        dirtyCount   = $dirtyCount
        totalCommits = $commits.Count
    }
    summary        = [pscustomobject]@{
        totalMainCommands        = $enrichedCommands.Count
        totalRhinoCommands       = $discoveredMain.Count + $discoveredEdit.Count
        editCommandCount         = $editCmdCount
        historyCommandCount      = $histCmdCount
        preSelectionCommandCount = $preSelCmdCount
        iconCommandCount         = $iconCmdCount
        stableCount              = if ($statusCounts.ContainsKey("stable")) { $statusCounts["stable"] } else { 0 }
        averageProgress          = $avgProgress
        statusCounts             = $statusCounts
        totalFiles               = $totalFiles
        totalLines               = [int]$totalLines
        totalTestCases           = [int]$totalTests
        totalKnownIssues         = $totalKnownIssues
        totalBacklogItems        = $totalBacklogItems
    }
    commands       = $enrichedCommands.ToArray()
    commits        = $commits.ToArray()
    activityByDate = @($activityByDate)
}

# 6. Serialize and inject into HTML template atomically
$json = $payload | ConvertTo-Json -Depth 10 -Compress
$json = $json.Replace("</", "<\/")

$template = [System.IO.File]::ReadAllText($templatePath, $utf8NoBom)
$placeholder = "/*__WORKBENCH_DATA_JSON__*/"
if (-not $template.Contains($placeholder)) {
    throw "Template missing placeholder $placeholder"
}
$html = $template.Replace($placeholder, $json)

$outDir = Split-Path -Parent $OutputPath
if (-not [string]::IsNullOrWhiteSpace($outDir) -and -not (Test-Path $outDir)) {
    New-Item -ItemType Directory -Path $outDir -Force | Out-Null
}
$tempPath = "$OutputPath.tmp"
[System.IO.File]::WriteAllText($tempPath, $html, $utf8NoBom)
Move-Item -Path $tempPath -Destination $OutputPath -Force

if (-not $Quiet) {
    Write-Host "[workbench] Updated $OutputPath (HEAD $shortHead | $($enrichedCommands.Count) commands | $($discoveredMain.Count + $discoveredEdit.Count) Rhino cmds | $totalTests tests | $($commits.Count) commits)"
}

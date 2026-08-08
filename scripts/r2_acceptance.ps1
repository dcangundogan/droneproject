#requires -Version 5.1
# R2 acceptance: all renderer budgets are checked over the last 1,800 frames
# of a deterministic 10,000-drone, 1440p, VSync-off replay.
[CmdletBinding()]
param(
    [string]$BuildDir = "out/build/windows-cuda/Release",
    [int]$Drones = 10000
)

$ErrorActionPreference = "Stop"
$warmupFrames = 300
$measuredFrames = 1800
$totalFrames = $warmupFrames + $measuredFrames
$frameBudgetMs = 16.667
$budgets = @{
    pack_cpu = 0.5
    shadow_gpu = 2.0
    opaque_gpu = 5.0
    ui_gpu = 1.0
    frame_cpu = 2.0
    total_gpu = 8.0
}

if ($Drones -le 0) { throw "Drones must be positive" }

function Convert-ToMilliseconds {
    param([string]$Value)
    return [double]::Parse($Value, [System.Globalization.CultureInfo]::InvariantCulture)
}

function Get-Statistics {
    param([double[]]$Values)
    if ($Values.Count -eq 0) { throw "cannot calculate empty statistics" }
    $sorted = @($Values | Sort-Object)
    $p99Index = [int][Math]::Ceiling(0.99 * ($sorted.Count - 1))
    return [pscustomobject]@{
        mean = [double](($Values | Measure-Object -Average).Average)
        p99 = [double]$sorted[$p99Index]
    }
}

function Get-StageStatistics {
    param(
        [object[]]$Rows,
        [string]$Stage,
        [string]$Channel
    )
    $property = if ($Channel -eq "cpu") { "cpu_ms" } else { "gpu_ms" }
    $values = @(
        $Rows | Where-Object { $_.stage -eq $Stage } |
        ForEach-Object { Convert-ToMilliseconds $_.$property }
    )
    if ($values.Count -ne $measuredFrames) {
        throw "$Stage/$Channel has $($values.Count) samples; expected $measuredFrames"
    }
    return Get-Statistics $values
}

function Test-Budget {
    param(
        [string]$Name,
        [object]$Statistics,
        [double]$Budget
    )
    $passed = $Statistics.mean -le $Budget -and $Statistics.p99 -le $Budget
    Write-Host ("  {0,-12} mean={1,7:N3} p99={2,7:N3} budget={3,5:N3} {4}" -f `
        $Name, $Statistics.mean, $Statistics.p99, $Budget,
        $(if ($passed) { "PASS" } else { "FAIL" }))
    return $passed
}

$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
if (-not [System.IO.Path]::IsPathRooted($BuildDir)) {
    $BuildDir = Join-Path $repoRoot $BuildDir
}
$viewer = Join-Path $BuildDir "drone-view.exe"
$simulator = Join-Path $BuildDir "drone-sim.exe"
if (-not (Test-Path -LiteralPath $viewer -PathType Leaf)) {
    throw "drone-view not found: $viewer"
}

$outDir = Join-Path $repoRoot "out"
New-Item -ItemType Directory -Force $outDir | Out-Null
$fixture = Join-Path $outDir "fixture-$Drones.jsonl"
if (-not (Test-Path -LiteralPath $fixture -PathType Leaf)) {
    if (-not (Test-Path -LiteralPath $simulator -PathType Leaf)) {
        throw "drone-sim not found: $simulator"
    }
    $partial = "$fixture.partial"
    & $simulator --backend gpu --headless --drones $Drones --duration 10 `
        --scenario none --no-websocket --record $partial
    if ($LASTEXITCODE -ne 0) { throw "fixture generation failed with exit $LASTEXITCODE" }
    Move-Item -LiteralPath $partial -Destination $fixture -Force
}

$profile = Join-Path $outDir "r2-profile.csv"
$screenshot = Join-Path $outDir "r2.png"
$timer = [System.Diagnostics.Stopwatch]::StartNew()
& $viewer --replay $fixture --loop --camera path:orbit --realistic `
    --shadows on --width 2560 --height 1440 --vsync off --frames $totalFrames `
    --profile $profile --screenshot $screenshot
if ($LASTEXITCODE -ne 0) { throw "R2 drone-view failed with exit $LASTEXITCODE" }
$timer.Stop()

$lines = @(Get-Content -LiteralPath $profile)
$summaryHeader = "# stage,cpu_mean_ms,cpu_p99_ms,gpu_mean_ms,gpu_p99_ms,frames,dropped"
$summaryIndex = [Array]::IndexOf($lines, $summaryHeader)
if ($summaryIndex -lt 2) { throw "profile CSV has no summary block" }
$allRows = @($lines[0..($summaryIndex - 1)] | ConvertFrom-Csv)
$rows = @($allRows | Where-Object { [int]$_.frame -ge $warmupFrames })
$reportedFrames = @($rows | Select-Object -ExpandProperty frame -Unique).Count
if ($reportedFrames -ne $measuredFrames) {
    throw "profile has $reportedFrames measured frames; expected $measuredFrames"
}

$pack = Get-StageStatistics $rows "pack" "cpu"
$shadow = Get-StageStatistics $rows "shadow" "gpu"
$opaque = Get-StageStatistics $rows "opaque" "gpu"
$ui = Get-StageStatistics $rows "ui" "gpu"
$frame = Get-StageStatistics $rows "frame" "cpu"

$perFrame = @{}
foreach ($row in $rows) {
    $number = [int]$row.frame
    if (-not $perFrame.ContainsKey($number)) {
        $perFrame[$number] = [pscustomobject]@{ gpu = 0.0; total = 0.0 }
    }
    if ($row.stage -in @("shadow", "opaque", "ui")) {
        $perFrame[$number].gpu += Convert-ToMilliseconds $row.gpu_ms
    }
    if ($row.stage -eq "frame" -or $row.stage -eq "present") {
        $perFrame[$number].total += Convert-ToMilliseconds $row.cpu_ms
    }
}
$totalGpu = Get-Statistics @($perFrame.Values | ForEach-Object { [double]$_.gpu })
$totalFrame = Get-Statistics @($perFrame.Values | ForEach-Object { [double]$_.total })
$dropped = @($perFrame.Values | Where-Object { $_.total -gt $frameBudgetMs }).Count

Write-Host ""
Write-Host "R2 acceptance summary"
Write-Host ("  resolution=2560x1440 drones={0} warmup={1} measured={2} wall_s={3:N2}" -f `
    $Drones, $warmupFrames, $measuredFrames, $timer.Elapsed.TotalSeconds)
$passed = $true
$passed = (Test-Budget "pack CPU" $pack $budgets.pack_cpu) -and $passed
$passed = (Test-Budget "shadow GPU" $shadow $budgets.shadow_gpu) -and $passed
$passed = (Test-Budget "opaque GPU" $opaque $budgets.opaque_gpu) -and $passed
$passed = (Test-Budget "UI GPU" $ui $budgets.ui_gpu) -and $passed
$passed = (Test-Budget "render CPU" $frame $budgets.frame_cpu) -and $passed
$passed = (Test-Budget "total GPU" $totalGpu $budgets.total_gpu) -and $passed
$framePassed = $totalFrame.mean -le $frameBudgetMs -and `
    $totalFrame.p99 -le $frameBudgetMs -and $dropped -eq 0
Write-Host ("  frame total  mean={0,7:N3} p99={1,7:N3} budget={2,5:N3} dropped={3} {4}" -f `
    $totalFrame.mean, $totalFrame.p99, $frameBudgetMs, $dropped,
    $(if ($framePassed) { "PASS" } else { "FAIL" }))
$passed = $framePassed -and $passed
Write-Host ("  acceptance={0}" -f $(if ($passed) { "PASS" } else { "FAIL" }))

if (-not $passed) { throw "R2 renderer acceptance target was not met" }

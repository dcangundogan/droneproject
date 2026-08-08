#requires -Version 5.1
# R0 acceptance: a 10,000-drone replay over a fixed camera path for 1,800 frames.
#
# --scenario none is mandatory. main.cpp rejects scripted scenarios on the CUDA
# backend, and every named scenario opens with a formation whose transition
# assignment builds a dense N*N cost matrix (transitions.cpp) -- infeasible at
# N=10,000. The unscripted CUDA run still produces moving state.
[CmdletBinding()]
param(
    [string]$BuildDir = "out/build/windows-cuda/Release",
    [int]$Drones = 10000,
    [int]$Frames = 1800
)

$ErrorActionPreference = "Stop"
if ($Drones -le 0) { throw "Drones must be positive" }
if ($Frames -le 0) { throw "Frames must be positive" }

$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$outDir = Join-Path $repoRoot "out"
New-Item -ItemType Directory -Force $outDir | Out-Null

if (-not [System.IO.Path]::IsPathRooted($BuildDir)) {
    $BuildDir = Join-Path $repoRoot $BuildDir
}
$simulator = Join-Path $BuildDir "drone-sim.exe"
$viewer = Join-Path $BuildDir "drone-view.exe"
if (-not (Test-Path -LiteralPath $simulator -PathType Leaf)) {
    throw "drone-sim not found: $simulator"
}
if (-not (Test-Path -LiteralPath $viewer -PathType Leaf)) {
    throw "drone-view not found: $viewer"
}

$fixture = Join-Path $outDir "fixture-$Drones.jsonl"
$fixtureTimer = [System.Diagnostics.Stopwatch]::StartNew()
if (-not (Test-Path -LiteralPath $fixture -PathType Leaf)) {
    $partialFixture = "$fixture.partial"
    & $simulator --backend gpu --headless --drones $Drones --duration 10 `
        --scenario none --no-websocket --record $partialFixture
    if ($LASTEXITCODE -ne 0) { throw "fixture generation failed with exit $LASTEXITCODE" }
    Move-Item -LiteralPath $partialFixture -Destination $fixture -Force
    $fixtureAction = "generated"
} else {
    $fixtureAction = "reused"
}
$fixtureTimer.Stop()
$fixtureInfo = Get-Item -LiteralPath $fixture
$fixtureMiB = $fixtureInfo.Length / 1MB
Write-Host ("Fixture {0}: {1:N1} MiB in {2:N2} s" -f `
    $fixtureAction, $fixtureMiB, $fixtureTimer.Elapsed.TotalSeconds)

$profile = Join-Path $outDir "r0-profile.csv"
$screenshot = Join-Path $outDir "r0.png"
$renderTimer = [System.Diagnostics.Stopwatch]::StartNew()
& $viewer --replay $fixture --loop --camera path:orbit --frames $Frames `
    --profile $profile --screenshot $screenshot
if ($LASTEXITCODE -ne 0) { throw "drone-view failed with exit $LASTEXITCODE" }
$renderTimer.Stop()

$lines = @(Get-Content -LiteralPath $profile)
$summaryHeader = "# stage,cpu_mean_ms,cpu_p99_ms,gpu_mean_ms,gpu_p99_ms,frames,dropped"
$summaryIndex = [Array]::IndexOf($lines, $summaryHeader)
if ($summaryIndex -lt 2) { throw "profile CSV has no summary block" }

$dataRows = @($lines[0..($summaryIndex - 1)] | ConvertFrom-Csv)
$totalRows = @()
foreach ($group in ($dataRows | Group-Object frame)) {
    $frameRow = $group.Group | Where-Object { $_.stage -eq "frame" } | Select-Object -First 1
    $presentRow = $group.Group | Where-Object { $_.stage -eq "present" } | Select-Object -First 1
    if ($null -eq $frameRow -or $null -eq $presentRow) {
        throw "profile CSV is missing frame/present data for frame $($group.Name)"
    }
    $totalRows += [pscustomobject]@{
        frame = [int]$group.Name
        total_ms = [double]$frameRow.cpu_ms + [double]$presentRow.cpu_ms
    }
}
$totals = @($totalRows | Select-Object -ExpandProperty total_ms)
if ($totals.Count -ne $Frames) {
    throw "profile contains $($totals.Count) frames; expected $Frames"
}
$sortedTotals = @($totals | Sort-Object)
$p99Index = [int][Math]::Ceiling(0.99 * ($sortedTotals.Count - 1))
$frameMeanMs = [double](($totals | Measure-Object -Average).Average)
$frameP99Ms = [double]$sortedTotals[$p99Index]

$summaryRows = @(
    $lines[($summaryIndex + 1)..($lines.Count - 1)] |
        ConvertFrom-Csv -Header stage,cpu_mean_ms,cpu_p99_ms,gpu_mean_ms,gpu_p99_ms,frames,dropped
)
$frameSummary = $summaryRows | Where-Object { $_.stage -eq "frame" } | Select-Object -First 1
if ($null -eq $frameSummary) { throw "profile summary has no frame row" }
$dropped = [int64]$frameSummary.dropped
$targetMet = $frameMeanMs -le 16.667 -and $frameP99Ms -le 16.667 -and $dropped -eq 0

Write-Host ""
Write-Host "R0 acceptance summary"
Write-Host ("  drones={0} frames={1} render_wall_s={2:N2}" -f `
    $Drones, $Frames, $renderTimer.Elapsed.TotalSeconds)
Write-Host ("  total_frame_ms mean={0:N3} p99={1:N3} dropped={2}" -f `
    $frameMeanMs, $frameP99Ms, $dropped)
Write-Host "  stage             cpu_mean   cpu_p99   gpu_mean   gpu_p99 (ms)"
foreach ($row in $summaryRows) {
    Write-Host ("  {0,-15} {1,8:N3} {2,9:N3} {3,10:N3} {4,9:N3}" -f `
        $row.stage, [double]$row.cpu_mean_ms, [double]$row.cpu_p99_ms,
        [double]$row.gpu_mean_ms, [double]$row.gpu_p99_ms)
}
Write-Host ("  60_fps_target={0}" -f $(if ($targetMet) { "PASS" } else { "FAIL" }))

if (-not $targetMet) {
    $outliers = @($totalRows | Where-Object { $_.total_ms -gt 16.667 } | Sort-Object frame)
    if ($outliers.Count -ne 0) {
        $outlierText = ($outliers | ForEach-Object {
            "frame $($_.frame)=$([Math]::Round($_.total_ms, 3)) ms"
        }) -join ", "
        Write-Host "  over_budget: $outlierText"
    }
    throw "R0 60 FPS acceptance target was not met"
}

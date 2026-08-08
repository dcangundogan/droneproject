#requires -Version 5.1
# R6 acceptance: GL-free input/selection/layout contracts plus real OpenGL
# initialization and a deterministic 2,000-drone frame-p99 comparison.
[CmdletBinding()]
param(
    [string]$BuildDir = "out/build/windows-cuda/Release",
    [string]$Backend = "gpu",
    [string]$BaselineProfile = "docs/evidence/r6-baseline-cuda-2000.csv",
    [switch]$SkipViewer,
    [switch]$SkipPerformance
)

$ErrorActionPreference = "Stop"
$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
if (-not [IO.Path]::IsPathRooted($BuildDir)) {
    $BuildDir = Join-Path $repoRoot $BuildDir
}
if (-not [IO.Path]::IsPathRooted($BaselineProfile)) {
    $BaselineProfile = Join-Path $repoRoot $BaselineProfile
}
$tests = Join-Path $BuildDir "swarm_tests.exe"
$viewer = Join-Path $BuildDir "drone-view.exe"
if (-not (Test-Path -LiteralPath $tests -PathType Leaf)) {
    throw "swarm_tests not found: $tests"
}

& $tests "[r6]"
if ($LASTEXITCODE -ne 0) { throw "R6 GL-free acceptance tests failed" }

if (-not $SkipViewer) {
    if (-not (Test-Path -LiteralPath $viewer -PathType Leaf)) {
        throw "drone-view not found: $viewer"
    }
    & $viewer --live --backend cpu --drones 25 --camera orbit `
        --width 1280 --height 720 --vsync off --frames 30
    if ($LASTEXITCODE -ne 0) { throw "R6 interactive OpenGL smoke failed" }

    foreach ($size in @(@(1600, 900), @(3840, 2160))) {
        & $viewer --live --backend cpu --drones 25 --camera fixed:viewer-default `
            --width $size[0] --height $size[1] --vsync off --frames 5
        if ($LASTEXITCODE -ne 0) {
            throw "R6 OpenGL layout smoke failed at $($size[0])x$($size[1])"
        }
    }
}

$frameP99 = $null
$baselineP99 = $null
$regressionPercent = $null
if (-not $SkipPerformance) {
    if (-not (Test-Path -LiteralPath $viewer -PathType Leaf)) {
        throw "drone-view not found: $viewer"
    }
    if (-not (Test-Path -LiteralPath $BaselineProfile -PathType Leaf)) {
        throw "R6 baseline profile not found: $BaselineProfile"
    }
    $outDir = Join-Path $repoRoot "out"
    New-Item -ItemType Directory -Force $outDir | Out-Null
    $profile = Join-Path $outDir "r6-profile.csv"
    & $viewer --live --backend $Backend --drones 2000 --camera path:orbit `
        --width 1600 --height 900 --vsync off --frames 600 --profile $profile
    if ($LASTEXITCODE -ne 0) { throw "R6 profiler run failed" }

    function Get-FrameP99([string]$Path) {
        $lines = @(Get-Content -LiteralPath $Path)
        $header = "# stage,cpu_mean_ms,cpu_p99_ms,gpu_mean_ms,gpu_p99_ms,frames,dropped"
        $index = [Array]::IndexOf($lines, $header)
        if ($index -lt 0 -or $index + 1 -ge $lines.Count) {
            throw "profile has no summary block: $Path"
        }
        $summary = @($lines[($index + 1)..($lines.Count - 1)] | ConvertFrom-Csv `
            -Header stage,cpu_mean_ms,cpu_p99_ms,gpu_mean_ms,gpu_p99_ms,frames,dropped)
        $frame = $summary | Where-Object { $_.stage -eq "frame" } | Select-Object -First 1
        if ($null -eq $frame) { throw "profile has no frame summary: $Path" }
        return [double]::Parse(
            $frame.cpu_p99_ms, [Globalization.CultureInfo]::InvariantCulture)
    }

    $baselineP99 = Get-FrameP99 $BaselineProfile
    $frameP99 = Get-FrameP99 $profile
    $limit = $baselineP99 * 1.05
    $regressionPercent = 100.0 * ($frameP99 / $baselineP99 - 1.0)
    if ($frameP99 -gt $limit) {
        throw ("R6 frame p99 {0:N4} ms exceeds 5% limit {1:N4} ms" -f `
            $frameP99, $limit)
    }
}

Write-Host "R6 camera/HUD acceptance: PASS"
Write-Host "  ImGui/gizmo input priority + scripted camera determinism"
Write-Host "  shared multi-selection + allocation-free navigation"
Write-Host "  1280x720, 1600x900, 3840x2160 and 150%/200% layout contracts"
Write-Host "  framebuffer-scaled obstacle picking coordinates"
if (-not $SkipPerformance) {
    Write-Host ("  frame p99 baseline={0:N4} ms current={1:N4} ms delta={2:N2}%" -f `
        $baselineP99, $frameP99, $regressionPercent)
}

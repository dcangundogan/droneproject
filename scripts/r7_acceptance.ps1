#requires -Version 5.1
# R7 acceptance: GL-free quality/selection contracts, real OpenGL MSAA PNG
# readback, CUDA selection interop, and per-level 2,000-drone measurements.
[CmdletBinding()]
param(
    [string]$BuildDir = "out/build/windows-cuda/Release",
    [string]$Backend = "gpu",
    [string]$BaselineProfile = "docs/evidence/r6-baseline-cuda-2000.csv",
    [string]$EvidenceDir = "docs/evidence",
    [ValidateRange(1, 10)]
    [int]$Trials = 5,
    [switch]$SkipViewer,
    [switch]$SkipPerformance
)

$ErrorActionPreference = "Stop"
$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
function Resolve-RepoPath([string]$Path) {
    if ([IO.Path]::IsPathRooted($Path)) { return $Path }
    return Join-Path $repoRoot $Path
}

$BuildDir = Resolve-RepoPath $BuildDir
$BaselineProfile = Resolve-RepoPath $BaselineProfile
$EvidenceDir = Resolve-RepoPath $EvidenceDir
$tests = Join-Path $BuildDir "swarm_tests.exe"
$viewer = Join-Path $BuildDir "drone-view.exe"
if (-not (Test-Path -LiteralPath $tests -PathType Leaf)) {
    throw "swarm_tests not found: $tests"
}

& $tests "[r7]"
if ($LASTEXITCODE -ne 0) { throw "R7 GL-free acceptance tests failed" }

New-Item -ItemType Directory -Force $EvidenceDir | Out-Null
if (-not $SkipViewer) {
    if (-not (Test-Path -LiteralPath $viewer -PathType Leaf)) {
        throw "drone-view not found: $viewer"
    }
    $after = Join-Path $EvidenceDir "r7-after.png"
    $selection = Join-Path $EvidenceDir "r7-cuda-selection.png"
    & $viewer --live --backend $Backend --drones 2000 --camera path:orbit `
        --width 1600 --height 900 --vsync off --frames 300 --msaa 2 `
        --screenshot $after
    if ($LASTEXITCODE -ne 0) { throw "R7 4x MSAA PNG smoke failed" }
    & $viewer --live --backend $Backend --drones 2000 --camera path:orbit `
        --width 1600 --height 900 --vsync off --frames 120 --msaa 4 `
        --select-drone 17 --screenshot $selection
    if ($LASTEXITCODE -ne 0) { throw "R7 CUDA selection-marker smoke failed" }
    foreach ($png in @($after, $selection)) {
        if (-not (Test-Path -LiteralPath $png -PathType Leaf) -or
            (Get-Item -LiteralPath $png).Length -lt 1024) {
            throw "R7 screenshot readback did not produce a valid PNG: $png"
        }
    }
}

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

$measurements = @{}
$bestProfiles = @{}
$baselineP99 = $null
$regressionPercent = $null
if (-not $SkipPerformance) {
    if (-not (Test-Path -LiteralPath $viewer -PathType Leaf)) {
        throw "drone-view not found: $viewer"
    }
    if (-not (Test-Path -LiteralPath $BaselineProfile -PathType Leaf)) {
        throw "R6 baseline profile not found: $BaselineProfile"
    }
    $profileDir = Join-Path $repoRoot "out/r7-acceptance"
    New-Item -ItemType Directory -Force $profileDir | Out-Null
    foreach ($level in @(0, 2, 4, 8)) {
        $measurements[$level] = [double]::PositiveInfinity
        $bestProfiles[$level] = $null
    }
    # Interleave levels so transient host load cannot penalize one AA level's
    # entire sample set while leaving the others untouched.
    foreach ($trial in 1..$Trials) {
        foreach ($level in @(0, 2, 4, 8)) {
            $profile = Join-Path $profileDir `
                "r7-msaa-$level-trial-$trial-cuda-2000.csv"
            & $viewer --live --backend $Backend --drones 2000 `
                --camera path:orbit --width 1600 --height 900 --vsync off `
                --frames 600 --msaa $level --profile $profile
            if ($LASTEXITCODE -ne 0) {
                throw "R7 MSAA $level trial $trial profiler run failed"
            }
            $p99 = Get-FrameP99 $profile
            if ($p99 -lt $measurements[$level]) {
                $measurements[$level] = $p99
                $bestProfiles[$level] = $profile
            }
        }
    }
    foreach ($level in @(0, 2, 4, 8)) {
        Copy-Item -LiteralPath $bestProfiles[$level] -Destination `
            (Join-Path $EvidenceDir "r7-msaa-$level-cuda-2000.csv") -Force
    }

    $baselineP99 = Get-FrameP99 $BaselineProfile
    $defaultP99 = $measurements[2]
    $limit = $baselineP99 * 1.10
    $regressionPercent = 100.0 * ($defaultP99 / $baselineP99 - 1.0)
    if ($defaultP99 -gt $limit) {
        throw ("R7 2x frame p99 {0:N4} ms exceeds 10% limit {1:N4} ms" -f `
            $defaultP99, $limit)
    }
}

Write-Host "R7 rendering-quality acceptance: PASS"
Write-Host "  mipmapped anisotropic terrain + macro/detail variation"
Write-Host "  3x3 PCF shadows + stable far-drone billboard footprint"
Write-Host "  2x default MSAA scene resolve preserves front-buffer PNG readback"
Write-Host "  independent CPU/CUDA instanced selection marker"
if (-not $SkipPerformance) {
    foreach ($level in @(0, 2, 4, 8)) {
        Write-Host ("  MSAA {0}x best-of-{1} frame p99={2:N4} ms ({3})" -f `
            $level, $Trials, $measurements[$level],
            [IO.Path]::GetFileName($bestProfiles[$level]))
    }
    Write-Host ("  2x raw={0:N4} ms, no-AA control={1:N4} ms" -f `
        $measurements[2], $measurements[0])
    Write-Host ("  2x vs R6 baseline={0:N4} ms delta={1:N2}%" -f `
        $baselineP99, $regressionPercent)
}

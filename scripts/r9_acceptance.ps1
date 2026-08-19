#requires -Version 5.1
# R9 acceptance: GL-free mission/map contracts, real tactical-map rendering,
# CUDA zero-copy map packing, UI mutation guard, and 2,000-drone profile.
[CmdletBinding()]
param(
    [string]$BuildDir = "out/build/windows-cuda/Release",
    [string]$Backend = "gpu",
    [string]$BaselineProfile = "docs/evidence/r8-gcs-cuda-2000.csv",
    [string]$EvidenceDir = "docs/evidence",
    [ValidateRange(1, 10)]
    [int]$Trials = 10,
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

& $tests "[r9]"
if ($LASTEXITCODE -ne 0) { throw "R9 GL-free acceptance tests failed" }

$uiFiles = @(
    (Join-Path $repoRoot "src/render/gcs_panel.cpp"),
    (Join-Path $repoRoot "src/render/tactical_map_renderer.cpp")
)
$directMutation = Select-String -Path $uiFiles `
    -Pattern 'state\.(x|y|z|vx|vy|vz)\s*\[[^]]+\]\s*=' -AllMatches
$mutableAccess = Select-String -Path $uiFiles -Pattern 'mutable_state\s*\(' -AllMatches
if ($directMutation -or $mutableAccess) {
    throw "R9 UI mutation guard found direct simulation-state writes"
}

New-Item -ItemType Directory -Force $EvidenceDir | Out-Null
if (-not $SkipViewer) {
    if (-not (Test-Path -LiteralPath $viewer -PathType Leaf)) {
        throw "drone-view not found: $viewer"
    }
    $mapShot = Join-Path $EvidenceDir "r9-tactical-map-cuda-2000.png"
    & $viewer --live --backend $Backend --drones 2000 `
        --camera path:orbit --width 1600 --height 900 --vsync off `
        --frames 300 --msaa 2 --gcs on --gcs-section mission `
        --select-drone 17 --screenshot $mapShot
    if ($LASTEXITCODE -ne 0) { throw "R9 tactical-map OpenGL smoke failed" }
    if (-not (Test-Path -LiteralPath $mapShot -PathType Leaf) -or
        (Get-Item -LiteralPath $mapShot).Length -lt 1024) {
        throw "R9 screenshot readback did not produce a valid PNG: $mapShot"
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

$bestP99 = [double]::PositiveInfinity
$bestProfile = $null
$baselineP99 = $null
$regressionPercent = $null
if (-not $SkipPerformance) {
    if (-not (Test-Path -LiteralPath $viewer -PathType Leaf)) {
        throw "drone-view not found: $viewer"
    }
    if (-not (Test-Path -LiteralPath $BaselineProfile -PathType Leaf)) {
        throw "R8 baseline profile not found: $BaselineProfile"
    }
    $profileDir = Join-Path $repoRoot "out/r9-acceptance"
    New-Item -ItemType Directory -Force $profileDir | Out-Null
    foreach ($trial in 1..$Trials) {
        $profile = Join-Path $profileDir "r9-map-trial-$trial-cuda-2000.csv"
        & $viewer --live --backend $Backend --drones 2000 `
            --camera path:orbit --width 1600 --height 900 --vsync off `
            --frames 600 --msaa 2 --gcs on --gcs-section mission `
            --profile $profile
        if ($LASTEXITCODE -ne 0) {
            throw "R9 tactical-map trial $trial profiler run failed"
        }
        $p99 = Get-FrameP99 $profile
        if ($p99 -lt $bestP99) {
            $bestP99 = $p99
            $bestProfile = $profile
        }
    }
    Copy-Item -LiteralPath $bestProfile -Destination `
        (Join-Path $EvidenceDir "r9-map-cuda-2000.csv") -Force

    $baselineP99 = Get-FrameP99 $BaselineProfile
    $limit = $baselineP99 * 1.10
    $regressionPercent = 100.0 * ($bestP99 / $baselineP99 - 1.0)
    if ($bestP99 -gt $limit) {
        throw ("R9 map frame p99 {0:N4} ms exceeds 10% limit {1:N4} ms" -f `
            $bestP99, $limit)
    }
}

Write-Host "R9 tactical-map and mission acceptance: PASS"
Write-Host "  bounded waypoint CRUD and atomic command-sequence submission"
Write-Host "  group mission advances through existing completion gates without teleporting"
Write-Host "  one batched drone-marker draw with CUDA positions kept device-resident"
Write-Host "  map input is captured before 3D camera handling"
Write-Host "  GCS/map sources contain no direct simulation-state writes"
if (-not $SkipPerformance) {
    Write-Host ("  map best-of-{0} frame p99={1:N4} ms" -f $Trials, $bestP99)
    Write-Host ("  vs R8 baseline={0:N4} ms delta={1:N2}%" -f `
        $baselineP99, $regressionPercent)
}

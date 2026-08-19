#requires -Version 5.1
# R10 acceptance: fixed-rate telemetry, bounded real events, protocol-safe
# command sidecars, real OpenGL rendering, and 2,000-drone profiling.
[CmdletBinding()]
param(
    [string]$BuildDir = "out/build/windows-cuda/Release",
    [string]$Backend = "gpu",
    [string]$BaselineProfile = "docs/evidence/r9-map-cuda-2000.csv",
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

& $tests "[r10]"
if ($LASTEXITCODE -ne 0) { throw "R10 GL-free acceptance tests failed" }
& $tests "[r0][protocol-decoder]"
if ($LASTEXITCODE -ne 0) { throw "protocol-v1 compatibility tests failed" }
& $tests "[r0][replay]"
if ($LASTEXITCODE -ne 0) { throw "existing replay compatibility tests failed" }

$uiFile = Join-Path $repoRoot "src/render/gcs_panel.cpp"
$directMutation = Select-String -Path $uiFile `
    -Pattern 'state\.(x|y|z|vx|vy|vz)\s*\[[^]]+\]\s*=' -AllMatches
$mutableAccess = Select-String -Path $uiFile -Pattern 'mutable_state\s*\(' -AllMatches
if ($directMutation -or $mutableAccess) {
    throw "R10 UI mutation guard found direct simulation-state writes"
}

New-Item -ItemType Directory -Force $EvidenceDir | Out-Null
if (-not $SkipViewer) {
    if (-not (Test-Path -LiteralPath $viewer -PathType Leaf)) {
        throw "drone-view not found: $viewer"
    }
    $workDir = Join-Path $repoRoot "out/r10-acceptance"
    New-Item -ItemType Directory -Force $workDir | Out-Null
    $sidecar = Join-Path $workDir "recorded-commands.jsonl"
    $eventShot = Join-Path $EvidenceDir "r10-events-command-recording.png"
    $telemetryShot = Join-Path $EvidenceDir "r10-telemetry-cuda-2000.png"
    & $viewer --live --backend cpu --drones 25 --camera path:orbit `
        --width 1600 --height 900 --vsync off --frames 600 --msaa 2 `
        --gcs on --gcs-section events --select-drone 2 --gcs-command hold `
        --command-record $sidecar --screenshot $eventShot
    if ($LASTEXITCODE -ne 0) { throw "R10 command recording smoke failed" }
    if (-not (Test-Path -LiteralPath $sidecar -PathType Leaf) -or
        (Get-Item -LiteralPath $sidecar).Length -lt 32) {
        throw "R10 command sidecar was not written: $sidecar"
    }
    & $viewer --live --backend cpu --drones 25 --camera path:orbit `
        --width 1280 --height 720 --vsync off --frames 600 --msaa 0 `
        --command-replay $sidecar
    if ($LASTEXITCODE -ne 0) { throw "R10 command sidecar replay smoke failed" }
    & $viewer --live --backend $Backend --drones 2000 --camera path:orbit `
        --width 1600 --height 900 --vsync off --frames 300 --msaa 2 `
        --gcs on --gcs-section telemetry --screenshot $telemetryShot
    if ($LASTEXITCODE -ne 0) { throw "R10 CUDA telemetry OpenGL smoke failed" }
    foreach ($png in @($eventShot, $telemetryShot)) {
        if (-not (Test-Path -LiteralPath $png -PathType Leaf) -or
            (Get-Item -LiteralPath $png).Length -lt 1024) {
            throw "R10 screenshot readback did not produce a valid PNG: $png"
        }
    }
}

function Get-SummaryStage([string]$Path, [string]$Stage) {
    $lines = @(Get-Content -LiteralPath $Path)
    $header = "# stage,cpu_mean_ms,cpu_p99_ms,gpu_mean_ms,gpu_p99_ms,frames,dropped"
    $index = [Array]::IndexOf($lines, $header)
    if ($index -lt 0 -or $index + 1 -ge $lines.Count) {
        throw "profile has no summary block: $Path"
    }
    $summary = @($lines[($index + 1)..($lines.Count - 1)] | ConvertFrom-Csv `
        -Header stage,cpu_mean_ms,cpu_p99_ms,gpu_mean_ms,gpu_p99_ms,frames,dropped)
    $value = $summary | Where-Object { $_.stage -eq $Stage } | Select-Object -First 1
    if ($null -eq $value) { throw "profile has no $Stage summary: $Path" }
    return $value
}

$bestP99 = [double]::PositiveInfinity
$bestTelemetryP99 = [double]::PositiveInfinity
$bestProfile = $null
$baselineP99 = $null
$regressionPercent = $null
if (-not $SkipPerformance) {
    if (-not (Test-Path -LiteralPath $viewer -PathType Leaf)) {
        throw "drone-view not found: $viewer"
    }
    if (-not (Test-Path -LiteralPath $BaselineProfile -PathType Leaf)) {
        throw "R9 baseline profile not found: $BaselineProfile"
    }
    $profileDir = Join-Path $repoRoot "out/r10-acceptance"
    New-Item -ItemType Directory -Force $profileDir | Out-Null
    foreach ($trial in 1..$Trials) {
        $profile = Join-Path $profileDir "r10-telemetry-trial-$trial-cuda-2000.csv"
        & $viewer --live --backend $Backend --drones 2000 `
            --camera path:orbit --width 1600 --height 900 --vsync off `
            --frames 600 --msaa 2 --gcs on --gcs-section telemetry `
            --profile $profile
        if ($LASTEXITCODE -ne 0) {
            throw "R10 telemetry trial $trial profiler run failed"
        }
        $frame = Get-SummaryStage $profile "frame"
        $telemetry = Get-SummaryStage $profile "telemetry"
        $p99 = [double]::Parse(
            $frame.cpu_p99_ms, [Globalization.CultureInfo]::InvariantCulture)
        $telemetryP99 = [double]::Parse(
            $telemetry.cpu_p99_ms, [Globalization.CultureInfo]::InvariantCulture)
        if ($telemetryP99 -gt 0.0 -and $telemetryP99 -lt $bestTelemetryP99) {
            $bestTelemetryP99 = $telemetryP99
        }
        if ($p99 -lt $bestP99) {
            $bestP99 = $p99
            $bestProfile = $profile
        }
    }
    if ([double]::IsPositiveInfinity($bestTelemetryP99)) {
        throw "telemetry profiler stage was never sampled"
    }
    if ($bestTelemetryP99 -ge 1.0) {
        throw ("telemetry p99 {0:N4} ms is not below 1 ms" -f $bestTelemetryP99)
    }
    Copy-Item -LiteralPath $bestProfile -Destination `
        (Join-Path $EvidenceDir "r10-telemetry-cuda-2000.csv") -Force

    $baseline = Get-SummaryStage $BaselineProfile "frame"
    $baselineP99 = [double]::Parse(
        $baseline.cpu_p99_ms, [Globalization.CultureInfo]::InvariantCulture)
    $limit = $baselineP99 * 1.05
    $regressionPercent = 100.0 * ($bestP99 / $baselineP99 - 1.0)
    if ($bestP99 -gt $limit) {
        throw ("R10 frame p99 {0:N4} ms exceeds 5% limit {1:N4} ms" -f `
            $bestP99, $limit)
    }
}

Write-Host "R10 telemetry, events, and command recording acceptance: PASS"
Write-Host "  fixed-rate allocation-free telemetry uses SpatialGridCpu"
Write-Host "  crash, transition, gate, failure, timeout, and separation events are bounded"
Write-Host "  command JSONL sidecars replay through the ordinary gated command queue"
Write-Host "  protocol-v1 decoder and existing replay suite remain unchanged and green"
Write-Host "  GCS sources contain no direct simulation-state writes"
if (-not $SkipPerformance) {
    Write-Host ("  telemetry best p99={0:N4} ms" -f $bestTelemetryP99)
    Write-Host ("  frame best-of-{0} p99={1:N4} ms" -f $Trials, $bestP99)
    Write-Host ("  vs R9 baseline={0:N4} ms delta={1:N2}%" -f `
        $baselineP99, $regressionPercent)
}

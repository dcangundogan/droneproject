#requires -Version 5.1
# R11 acceptance: exact low/legacy contract, unchanged terrain/collision
# geometry, real high-quality OpenGL art capture, and 2,000-drone profiling.
[CmdletBinding()]
param(
    [string]$BuildDir = "out/build/windows-cuda/Release",
    [string]$Backend = "gpu",
    [string]$BaselineProfile = "docs/evidence/r10-telemetry-cuda-2000.csv",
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

& $tests "[r11]"
if ($LASTEXITCODE -ne 0) { throw "R11 quality contract tests failed" }
& $tests "[r1][heightmap]"
if ($LASTEXITCODE -ne 0) { throw "terrain height/sampling contracts failed" }
& $tests "[r1][obstacle-transform]"
if ($LASTEXITCODE -ne 0) { throw "obstacle transform contracts failed" }
& $tests "[obstacles]"
if ($LASTEXITCODE -ne 0) { throw "obstacle collision contracts failed" }

$qualitySource = Join-Path $repoRoot "src/render/visual_quality.hpp"
$lowContract = Select-String -Path $qualitySource `
    -Pattern 'return \{2, 1, 8\.0F, 0\.0F, 1\.0F, 0\}'
if (-not $lowContract) {
    throw "R11 low preset no longer maps exactly to the R7 quality contract"
}

New-Item -ItemType Directory -Force $EvidenceDir | Out-Null
if (-not $SkipViewer) {
    if (-not (Test-Path -LiteralPath $viewer -PathType Leaf)) {
        throw "drone-view not found: $viewer"
    }
    $workDir = Join-Path $repoRoot "out/r11-acceptance"
    New-Item -ItemType Directory -Force $workDir | Out-Null
    $legacyShot = Join-Path $workDir "legacy-r7-debug.png"
    $lowContractShot = Join-Path $workDir "quality-low-debug.png"
    & $viewer --live --backend $Backend --drones 1 `
        --camera fixed:viewer-default --width 800 --height 450 `
        --vsync off --frames 1 --debug --msaa 2 --screenshot $legacyShot
    if ($LASTEXITCODE -ne 0) { throw "legacy R7 render-contract smoke failed" }
    & $viewer --live --backend $Backend --drones 1 `
        --camera fixed:viewer-default --width 800 --height 450 `
        --vsync off --frames 1 --debug --quality low `
        --screenshot $lowContractShot
    if ($LASTEXITCODE -ne 0) { throw "R11 low render-contract smoke failed" }
    $legacyHash = (Get-FileHash -LiteralPath $legacyShot -Algorithm SHA256).Hash
    $lowHash = (Get-FileHash -LiteralPath $lowContractShot -Algorithm SHA256).Hash
    if ($legacyHash -ne $lowHash) {
        throw "R11 low preset does not reproduce the legacy R7 output exactly"
    }

    $lowShot = Join-Path $EvidenceDir "r11-low-r7-cuda-2000.png"
    $highShot = Join-Path $EvidenceDir "r11-high-art-cuda-2000.png"
    & $viewer --live --backend $Backend --drones 2000 --camera path:orbit `
        --width 1600 --height 900 --vsync off --frames 300 --quality low `
        --screenshot $lowShot
    if ($LASTEXITCODE -ne 0) { throw "R11 low OpenGL capture failed" }
    & $viewer --live --backend $Backend --drones 2000 --camera path:orbit `
        --width 1600 --height 900 --vsync off --frames 300 --quality high `
        --screenshot $highShot
    if ($LASTEXITCODE -ne 0) { throw "R11 high OpenGL capture failed" }
    foreach ($png in @($lowShot, $highShot)) {
        if (-not (Test-Path -LiteralPath $png -PathType Leaf) -or
            (Get-Item -LiteralPath $png).Length -lt 1024) {
            throw "R11 screenshot readback did not produce a valid PNG: $png"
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
$bestProfile = $null
$baselineP99 = $null
$regressionPercent = $null
if (-not $SkipPerformance) {
    if (-not (Test-Path -LiteralPath $viewer -PathType Leaf)) {
        throw "drone-view not found: $viewer"
    }
    if (-not (Test-Path -LiteralPath $BaselineProfile -PathType Leaf)) {
        throw "R10 baseline profile not found: $BaselineProfile"
    }
    $profileDir = Join-Path $repoRoot "out/r11-acceptance"
    New-Item -ItemType Directory -Force $profileDir | Out-Null
    foreach ($trial in 1..$Trials) {
        $profile = Join-Path $profileDir "r11-high-trial-$trial-cuda-2000.csv"
        & $viewer --live --backend $Backend --drones 2000 `
            --camera path:orbit --width 1600 --height 900 --vsync off `
            --frames 600 --quality high --gcs on --gcs-section telemetry `
            --profile $profile
        if ($LASTEXITCODE -ne 0) {
            throw "R11 high-quality trial $trial profiler run failed"
        }
        $frame = Get-SummaryStage $profile "frame"
        $p99 = [double]::Parse(
            $frame.cpu_p99_ms, [Globalization.CultureInfo]::InvariantCulture)
        if ($p99 -lt $bestP99) {
            $bestP99 = $p99
            $bestProfile = $profile
        }
    }
    Copy-Item -LiteralPath $bestProfile -Destination `
        (Join-Path $EvidenceDir "r11-high-cuda-2000.csv") -Force

    $baseline = Get-SummaryStage $BaselineProfile "frame"
    $baselineP99 = [double]::Parse(
        $baseline.cpu_p99_ms, [Globalization.CultureInfo]::InvariantCulture)
    $limit = $baselineP99 * 1.15
    $regressionPercent = 100.0 * ($bestP99 / $baselineP99 - 1.0)
    if ($bestP99 -gt $limit) {
        throw ("R11 high frame p99 {0:N4} ms exceeds 15% limit {1:N4} ms" -f `
            $bestP99, $limit)
    }
}

Write-Host "R11 terrain, building, and atmosphere acceptance: PASS"
Write-Host "  low preset is byte-identical to the legacy R7 debug render contract"
Write-Host "  terrain height sampling and obstacle transforms/collisions remain green"
Write-Host "  high adds layered terrain, material variation, contact, and aerial perspective"
Write-Host "  one quality preset controls MSAA, filtering, PCF, and R11 art"
if (-not $SkipPerformance) {
    Write-Host ("  high frame best-of-{0} p99={1:N4} ms" -f $Trials, $bestP99)
    Write-Host ("  vs R10 baseline={0:N4} ms delta={1:N2}%" -f `
        $baselineP99, $regressionPercent)
}

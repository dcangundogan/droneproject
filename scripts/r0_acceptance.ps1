#requires -Version 5.1
# R0 acceptance: renderer throughput and desktop presentation health are
# measured independently over the same 10,000-drone deterministic replay.
[CmdletBinding()]
param(
    [string]$BuildDir = "out/build/windows-cuda/Release",
    [int]$Drones = 10000
)

$ErrorActionPreference = "Stop"
$budgetMs = 16.667
$warmupFrames = 300
$measuredFrames = 1800
$throughputFrames = $warmupFrames + $measuredFrames
$presentationFrames = $throughputFrames

if ($Drones -le 0) { throw "Drones must be positive" }

function Convert-ToMilliseconds {
    param([string]$Value)
    return [double]::Parse($Value, [System.Globalization.CultureInfo]::InvariantCulture)
}

function Read-ProfileRows {
    param(
        [string]$Path,
        [int]$ExpectedFrames
    )

    $lines = @(Get-Content -LiteralPath $Path)
    $summaryHeader = "# stage,cpu_mean_ms,cpu_p99_ms,gpu_mean_ms,gpu_p99_ms,frames,dropped"
    $summaryIndex = [Array]::IndexOf($lines, $summaryHeader)
    if ($summaryIndex -lt 2) { throw "profile CSV has no summary block: $Path" }

    $rows = @($lines[0..($summaryIndex - 1)] | ConvertFrom-Csv)
    $frameCount = @($rows | Select-Object -ExpandProperty frame -Unique).Count
    if ($frameCount -ne $ExpectedFrames) {
        throw "profile contains $frameCount frames; expected $ExpectedFrames`: $Path"
    }
    return $rows
}

function Get-TotalFrameRows {
    param([object[]]$Rows)

    foreach ($group in ($Rows | Group-Object frame)) {
        $frameRow = $group.Group | Where-Object { $_.stage -eq "frame" } | Select-Object -First 1
        $presentRow = $group.Group | Where-Object { $_.stage -eq "present" } | Select-Object -First 1
        if ($null -eq $frameRow -or $null -eq $presentRow) {
            throw "profile CSV is missing frame/present data for frame $($group.Name)"
        }

        $frameMs = Convert-ToMilliseconds $frameRow.cpu_ms
        $presentMs = Convert-ToMilliseconds $presentRow.cpu_ms
        [pscustomobject]@{
            frame = [int]$group.Name
            frame_ms = $frameMs
            present_ms = $presentMs
            total_ms = $frameMs + $presentMs
        }
    }
}

function Get-Statistics {
    param([double[]]$Values)

    if ($Values.Count -eq 0) { throw "cannot calculate statistics for an empty sample" }
    $sorted = @($Values | Sort-Object)
    $p99Index = [int][Math]::Ceiling(0.99 * ($sorted.Count - 1))
    return [pscustomobject]@{
        mean = [double](($Values | Measure-Object -Average).Average)
        p99 = [double]$sorted[$p99Index]
    }
}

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

# --scenario none is mandatory for the 10,000-drone CUDA fixture. Named
# scenarios begin with a dense N*N transition assignment, while the unscripted
# CUDA run still publishes moving state.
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

$throughputProfile = Join-Path $outDir "r0-profile.csv"
$presentationProfile = Join-Path $outDir "r0-present-profile.csv"
$screenshot = Join-Path $outDir "r0.png"

$throughputTimer = [System.Diagnostics.Stopwatch]::StartNew()
& $viewer --replay $fixture --loop --camera path:orbit --vsync off `
    --frames $throughputFrames --profile $throughputProfile --screenshot $screenshot
if ($LASTEXITCODE -ne 0) { throw "VSync-off drone-view failed with exit $LASTEXITCODE" }
$throughputTimer.Stop()

$throughputData = @(Read-ProfileRows $throughputProfile $throughputFrames)
$allTotals = @(Get-TotalFrameRows $throughputData)
$measuredTotals = @($allTotals | Where-Object { $_.frame -ge $warmupFrames } | Sort-Object frame)
if ($measuredTotals.Count -ne $measuredFrames) {
    throw "throughput profile has $($measuredTotals.Count) measured frames; expected $measuredFrames"
}
$throughputStats = Get-Statistics @($measuredTotals | Select-Object -ExpandProperty total_ms)
$throughputOutliers = @($measuredTotals | Where-Object { $_.total_ms -gt $budgetMs })
$throughputPassed = $throughputStats.mean -le $budgetMs -and `
    $throughputStats.p99 -le $budgetMs -and $throughputOutliers.Count -eq 0

$presentationTimer = [System.Diagnostics.Stopwatch]::StartNew()
& $viewer --replay $fixture --loop --camera path:orbit --vsync on `
    --frames $presentationFrames --profile $presentationProfile
if ($LASTEXITCODE -ne 0) { throw "VSync-on drone-view failed with exit $LASTEXITCODE" }
$presentationTimer.Stop()

$presentationData = @(Read-ProfileRows $presentationProfile $presentationFrames)
$presentationRows = @(
    $presentationData |
        Where-Object { $_.stage -eq "present" } |
        ForEach-Object {
            [pscustomobject]@{
                frame = [int]$_.frame
                present_ms = Convert-ToMilliseconds $_.cpu_ms
            }
        } |
        Sort-Object frame
)
if ($presentationRows.Count -ne $presentationFrames) {
    throw "presentation profile has $($presentationRows.Count) present samples; expected $presentationFrames"
}
$presentationStats = Get-Statistics @($presentationRows | Select-Object -ExpandProperty present_ms)
$presentationStalls = @($presentationRows | Where-Object { $_.present_ms -gt $budgetMs })

Write-Host ""
Write-Host "R0 acceptance summary"
Write-Host ("  throughput (VSync off): frames={0} warmup={1} measured={2} wall_s={3:N2}" -f `
    $throughputFrames, $warmupFrames, $measuredFrames, $throughputTimer.Elapsed.TotalSeconds)
Write-Host ("  total_cpu_ms (frame + present): mean={0:N3} p99={1:N3} measured_dropped={2}" -f `
    $throughputStats.mean, $throughputStats.p99, $throughputOutliers.Count)
Write-Host ("  throughput_acceptance={0}" -f $(if ($throughputPassed) { "PASS" } else { "FAIL" }))
Write-Host ("  presentation health (VSync on): frames={0} wall_s={1:N2}" -f `
    $presentationFrames, $presentationTimer.Elapsed.TotalSeconds)
Write-Host ("  present_cpu_ms: mean={0:N3} p99={1:N3} over_budget={2}" -f `
    $presentationStats.mean, $presentationStats.p99, $presentationStalls.Count)
Write-Host "  Presentation stalls are reported separately and do not change renderer-capacity acceptance."

if ($presentationStalls.Count -ne 0) {
    Write-Host "  VSync-on presentation stalls:"
    foreach ($stall in $presentationStalls) {
        Write-Host ("    frame {0}: present={1:N3} ms" -f $stall.frame, $stall.present_ms)
    }
}

if (-not $throughputPassed) {
    if ($throughputOutliers.Count -ne 0) {
        Write-Host "  Measured VSync-off throughput outliers:"
        foreach ($outlier in $throughputOutliers) {
            Write-Host ("    frame {0}: total={1:N3} ms (frame={2:N3}, present={3:N3})" -f `
                $outlier.frame, $outlier.total_ms, $outlier.frame_ms, $outlier.present_ms)
        }
    }
    throw "R0 renderer-throughput acceptance target was not met"
}

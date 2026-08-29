[CmdletBinding()]
param(
    [string]$Preset = "windows-msvc",
    [string]$OutputRoot = "docs/evidence/p2-sample",
    [double]$SimDuration = 10.0,
    [double]$MetricsPeriod = 0.25
)

$ErrorActionPreference = "Stop"
$repoRoot = Split-Path -Parent $PSScriptRoot
$runningOnWindows = $env:OS -eq "Windows_NT"
Push-Location $repoRoot
try {
    & cmake --build --preset $Preset --config Release --target drone-sim swarm_tests
    if ($LASTEXITCODE -ne 0) { throw "P2 build failed" }

    & ctest --preset $Preset -R 'P2|p2_|phase7_retirement_layout|phase7_native_runner' --output-on-failure
    if ($LASTEXITCODE -ne 0) { throw "P2 targeted tests failed" }

    $configuration = if ($Preset -eq "dev" -or $Preset -eq "linux-gcc" -or
        $Preset -eq "sanitizers") { "" } else { "Release" }
    $buildRoot = Join-Path $repoRoot "out/build/$Preset"
    $executable = if ($configuration) {
        Join-Path $buildRoot "$configuration/drone-sim.exe"
    } elseif ($runningOnWindows) {
        Join-Path $buildRoot "drone-sim.exe"
    } else {
        Join-Path $buildRoot "drone-sim"
    }
    if (-not (Test-Path -LiteralPath $executable -PathType Leaf)) {
        $fallback = Join-Path $buildRoot "drone-sim"
        if (Test-Path -LiteralPath $fallback -PathType Leaf) {
            $executable = $fallback
        } else {
            throw "Cannot locate drone-sim for preset $Preset"
        }
    }

    if (-not [System.IO.Path]::IsPathRooted($OutputRoot)) {
        $OutputRoot = Join-Path $repoRoot $OutputRoot
    }
    $OutputRoot = [System.IO.Path]::GetFullPath($OutputRoot)
    & (Join-Path $PSScriptRoot "run_experiments.ps1") `
        -Executable $executable -OutputRoot $OutputRoot `
        -SimDuration $SimDuration -MetricsPeriod $MetricsPeriod
    if ($LASTEXITCODE -ne 0) { throw "P2 smoke matrix failed" }

    $indexPath = Join-Path $OutputRoot "index.csv"
    $index = @(Import-Csv -LiteralPath $indexPath)
    if ($index.Count -ne 6) { throw "Expected six P2 cells, found $($index.Count)" }
    if (@($index | Where-Object { $_.status -ne "success" }).Count -ne 0) {
        throw "At least one P2 matrix cell failed"
    }

    $rawHashes = @{}
    foreach ($cell in $index) {
        foreach ($required in @($cell.metrics_path, $cell.manifest_path,
                $cell.stdout_path, $cell.stderr_path)) {
            if (-not (Test-Path -LiteralPath $required -PathType Leaf)) {
                throw "Missing P2 cell artifact: $required"
            }
        }
        $manifest = Get-Content -Raw -LiteralPath $cell.manifest_path | ConvertFrom-Json
        if ($manifest.schema -ne "p2-metadata-v1" -or
            $manifest.raw_csv_schema -ne "p2-v1" -or
            $manifest.run_status -ne "success" -or
            [double]$manifest.final_simulated_time -ne $SimDuration -or
            [int]$manifest.dropped_count -ne 0) {
            throw "Invalid P2 manifest: $($cell.manifest_path)"
        }
        $rows = @(Import-Csv -LiteralPath $cell.metrics_path)
        if ($rows.Count -eq 0) { throw "Empty P2 metrics file: $($cell.metrics_path)" }
        $final = $rows[-1]
        if ([double]$final.sample_time -ne $SimDuration -or
            [double]$final.state_time -ne $SimDuration) {
            throw "P2 final row is not at exact simulated duration: $($cell.metrics_path)"
        }
        $rawHashes[$cell.metrics_path] = (Get-FileHash -Algorithm SHA256 -LiteralPath $cell.metrics_path).Hash
    }

    $aggregatePath = Join-Path $OutputRoot "aggregate.csv"
    & python (Join-Path $repoRoot "paper/tools/aggregate_metrics.py") `
        --index $indexPath --output $aggregatePath
    if ($LASTEXITCODE -ne 0) { throw "P2 aggregation failed" }
    if (-not (Test-Path -LiteralPath $aggregatePath -PathType Leaf)) {
        throw "P2 aggregation did not create aggregate.csv"
    }
    foreach ($metricsPath in $rawHashes.Keys) {
        $after = (Get-FileHash -Algorithm SHA256 -LiteralPath $metricsPath).Hash
        if ($after -ne $rawHashes[$metricsPath]) {
            throw "Aggregation modified raw metrics: $metricsPath"
        }
    }

    Write-Output "P2 acceptance passed: six cells, exact ${SimDuration}s duration, zero drops"
    Write-Output "P2 retained sample: $OutputRoot"
} finally {
    Pop-Location
}

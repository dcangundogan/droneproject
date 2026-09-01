# P3 parity acceptance gate.
#
# Runs the two small cells in order, forecasts the large cells from them, and
# stops with a recorded NO-GO if either small cell or the forecast is not
# clean. The large cells are never reached implicitly: they require
# -ContinueLarge and a forecast artifact whose recorded source hashes still
# match the raw files on disk.
#
# Raw evidence is immutable. The gate refuses to overwrite an existing raw
# file rather than silently replacing evidence a manuscript may already cite.

[CmdletBinding()]
param(
    [string]$Preset = "windows-cuda",
    [string]$OutputRoot = "docs/evidence/p3-raw",
    [string]$ForecastOut = "docs/evidence/p3-divergence-forecast.md",
    [switch]$ContinueLarge,
    # Highest agent count to run. Lets the large cells be taken one at a time
    # so a red cell is recorded before the next is attempted.
    [long]$MaximumN = 0,
    [string]$AcceptanceCommand = "",
    [string]$PythonExe = "python",
    [string]$ForecastScript = "paper/tools/p3_divergence_forecast.py",
    [string]$CMakeCommand = "cmake",
    [string]$CTestCommand = "ctest",
    [switch]$SkipBuild,
    [switch]$SkipTests
)

$ErrorActionPreference = "Stop"

$smallCells = @(
    [pscustomobject]@{ Drones = 25;    Horizon = 60 },
    [pscustomobject]@{ Drones = 100;   Horizon = 60 }
)
$largeCells = @(
    [pscustomobject]@{ Drones = 2000;  Horizon = 10 },
    [pscustomobject]@{ Drones = 10000; Horizon = 2 }
)

function Resolve-FullPath([string]$PathValue) {
    if ([System.IO.Path]::IsPathRooted($PathValue)) {
        return [System.IO.Path]::GetFullPath($PathValue)
    }
    return [System.IO.Path]::GetFullPath((Join-Path (Get-Location) $PathValue))
}

function Stop-NoGo([string]$Reason) {
    Write-Output "P3 ACCEPTANCE: NO-GO -- $Reason"
    exit 1
}

$rootPath = Resolve-FullPath $OutputRoot
$forecastPath = Resolve-FullPath $ForecastOut
$forecastCsvPath = [System.IO.Path]::ChangeExtension($forecastPath, ".csv")
$hashPath = "$forecastPath.sources.sha256"

function Get-CellPaths($cell) {
    $dir = Join-Path $rootPath ("n-" + $cell.Drones)
    $csv = Join-Path $dir "parity.csv"
    return [pscustomobject]@{
        Directory = $dir
        Csv       = $csv
        Metadata  = "$csv.metadata.json"
    }
}

# An output path that lands on a raw input would destroy the evidence it is
# meant to summarise.
foreach ($cell in ($smallCells + $largeCells)) {
    $paths = Get-CellPaths $cell
    foreach ($produced in @($forecastPath, $forecastCsvPath, $hashPath)) {
        if ($produced -eq $paths.Csv -or $produced -eq $paths.Metadata) {
            Stop-NoGo "forecast output '$produced' aliases raw evidence"
        }
    }
}

# Hashes pinned by a previous run of this gate. A small cell whose raw files
# are already present may be reused only when it is byte-for-byte the evidence
# that pin describes; anything else is treated as evidence that must not be
# overwritten.
$pinnedHashes = @{}
if (Test-Path -LiteralPath $hashPath -PathType Leaf) {
    foreach ($line in [System.IO.File]::ReadAllLines($hashPath)) {
        if ($line -match '^([0-9A-Fa-f]{64})\s\s(.+)$') {
            $pinnedHashes[(Resolve-FullPath $Matches[2])] = $Matches[1]
        }
    }
}

if ($AcceptanceCommand -eq "") {
    $AcceptanceCommand = Join-Path (Get-Location) `
        "out/build/$Preset/Release/p3-parity-acceptance.exe"
}
$AcceptanceCommand = Resolve-FullPath $AcceptanceCommand

if (-not $SkipBuild) {
    & $CMakeCommand --build --preset $Preset --config Release
    if ($LASTEXITCODE -ne 0) { Stop-NoGo "build failed" }
}

if (-not $SkipTests) {
    # The semantic and allocation gates must hold before any measurement is
    # taken; a measurement from a broken model is not evidence.
    & $CTestCommand --preset $Preset --output-on-failure -R `
        "(P3 crash|P3 transition|P3 command|P3 readback|P3 parity gate|P3 end-to-end|allocate)"
    if ($LASTEXITCODE -ne 0) { Stop-NoGo "pre-measurement tests failed" }
}

if (-not (Test-Path -LiteralPath $AcceptanceCommand -PathType Leaf)) {
    Stop-NoGo "acceptance command does not exist: $AcceptanceCommand"
}

# Deliberately returns nothing: anything this function wrote to the pipeline
# would be collected by the caller alongside the value it expects.
function Invoke-Cell($cell, $paths) {
    $hasCsv = Test-Path -LiteralPath $paths.Csv -PathType Leaf
    $hasMetadata = Test-Path -LiteralPath $paths.Metadata -PathType Leaf
    if ($hasCsv -or $hasMetadata) {
        if (-not ($hasCsv -and $hasMetadata)) {
            Stop-NoGo ("raw evidence is incomplete and is immutable: " +
                       "$($paths.Directory)")
        }
        $pinned = $pinnedHashes[(Resolve-FullPath $paths.Csv)]
        if ($null -eq $pinned) {
            Stop-NoGo "raw evidence already exists and is immutable: $($paths.Csv)"
        }
        $actual = (Get-FileHash -Algorithm SHA256 -LiteralPath $paths.Csv).Hash
        if ($actual -ne $pinned) {
            Stop-NoGo "raw evidence already exists and is immutable: $($paths.Csv)"
        }
        [Console]::Out.WriteLine(
            "P3 ACCEPTANCE: reusing measured N=$($cell.Drones) cell")
        return
    }
    New-Item -ItemType Directory -Force -Path $paths.Directory | Out-Null
    [Console]::Out.WriteLine(
        "P3 ACCEPTANCE: running N=$($cell.Drones) H=$($cell.Horizon)s")
    & $AcceptanceCommand --drones $cell.Drones --horizon $cell.Horizon `
        --seed 42 --scenario patrol --csv $paths.Csv --metadata $paths.Metadata
    if ($LASTEXITCODE -ne 0) {
        Stop-NoGo "N=$($cell.Drones) cell did not pass (exit $LASTEXITCODE)"
    }
    foreach ($produced in @($paths.Csv, $paths.Metadata)) {
        if (-not (Test-Path -LiteralPath $produced -PathType Leaf)) {
            Stop-NoGo "N=$($cell.Drones) cell produced no $produced"
        }
    }
}

# Small cells, in order. N=100 is only attempted once N=25 is clean.
$smallPaths = @()
foreach ($cell in $smallCells) {
    $paths = Get-CellPaths $cell
    Invoke-Cell $cell $paths
    $smallPaths += $paths
}

$forecastArguments = @($ForecastScript)
foreach ($paths in $smallPaths) {
    $forecastArguments += @("--small", $paths.Csv)
}
$forecastArguments += @("--out", $forecastPath)

Write-Output "P3 ACCEPTANCE: forecasting large cells"
& $PythonExe @forecastArguments
if ($LASTEXITCODE -ne 0) {
    Stop-NoGo "forecast rejected the small cells or exceeded a large-cell bound"
}
if (-not (Test-Path -LiteralPath $forecastPath -PathType Leaf)) {
    Stop-NoGo "forecast produced no record"
}

# Pin the raw files the forecast was computed from, so -ContinueLarge cannot
# run on a forecast that describes different evidence.
$hashLines = @()
foreach ($paths in $smallPaths) {
    $digest = (Get-FileHash -Algorithm SHA256 -LiteralPath $paths.Csv).Hash
    $hashLines += "$digest  $($paths.Csv)"
}
# Evidence artifacts are hashed byte-for-byte, so the line ending is fixed to
# LF rather than left to WriteAllLines' platform default.
$encoding = New-Object System.Text.UTF8Encoding($false)
[System.IO.File]::WriteAllText(
    $hashPath, (($hashLines -join "`n") + "`n"), $encoding)

Write-Output "P3 ACCEPTANCE: small cells and forecast are green"

if (-not $ContinueLarge) {
    Write-Output ("P3 ACCEPTANCE: stopping before the large cells; " +
                  "pass -ContinueLarge to run them")
    exit 0
}

# Re-verify the forecast still describes the raw files present now.
if (-not (Test-Path -LiteralPath $hashPath -PathType Leaf)) {
    Stop-NoGo "no recorded source hashes for the forecast"
}
foreach ($line in [System.IO.File]::ReadAllLines($hashPath)) {
    if ($line -notmatch '^([0-9A-Fa-f]{64})\s\s(.+)$') {
        Stop-NoGo "malformed source hash line: $line"
    }
    $expected = $Matches[1]
    $target = $Matches[2]
    if (-not (Test-Path -LiteralPath $target -PathType Leaf)) {
        Stop-NoGo "forecast source is missing: $target"
    }
    $actual = (Get-FileHash -Algorithm SHA256 -LiteralPath $target).Hash
    if ($actual -ne $expected) {
        Stop-NoGo "forecast source changed since the forecast: $target"
    }
}

foreach ($cell in $largeCells) {
    if ($MaximumN -gt 0 -and $cell.Drones -gt $MaximumN) {
        Write-Output ("P3 ACCEPTANCE: stopping at N=$MaximumN; " +
                      "N=$($cell.Drones) not attempted")
        break
    }
    Invoke-Cell $cell (Get-CellPaths $cell)
}

Write-Output "P3 ACCEPTANCE: all cells green"
exit 0

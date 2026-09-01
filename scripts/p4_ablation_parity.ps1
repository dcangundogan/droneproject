# P4 Block E: CPU/CUDA parity for every non-default ablation.
#
# P3's gates ran with the default configuration only. An ablation that applied
# on CPU but not on CUDA would make every CUDA ablation cell in campaign blocks
# B and C wrong, and it would be undetectable in the campaign output. This runs
# all four single- and multi-knob ablations at the P3 N=100 cell against the
# UNCHANGED P3 bounds recorded in docs/cuda-parity-architecture.md. No tolerance
# here is new, and none may be edited.
#
# All four run, not just apf-naive: a plumbing failure in one knob could be
# masked by another in the combined ablation, and the four single-knob cells
# localise it.
#
# Raw evidence is immutable. The gate refuses to overwrite an existing cell
# rather than silently replacing evidence the manuscript may already cite.

[CmdletBinding()]
param(
    [string]$Preset = "windows-cuda",
    [string]$OutputRoot = "docs/evidence/p4-raw/block-e",
    [string]$AcceptanceCommand = ""
)

$ErrorActionPreference = "Stop"

# The four non-default ablations. apf-full is not run here: it is exactly the
# configuration P3 already measured and recorded in docs/evidence/p3-raw.
$ablations = @("apf-no-tangent", "apf-no-lookahead",
               "apf-no-closing-rate", "apf-naive")

# The P3 N=100 cell, unchanged.
$cellDrones = 100
$cellHorizon = 60
$cellSeed = 42
$cellScenario = "patrol"

function Resolve-FullPath([string]$PathValue) {
    if ([System.IO.Path]::IsPathRooted($PathValue)) {
        return [System.IO.Path]::GetFullPath($PathValue)
    }
    return [System.IO.Path]::GetFullPath((Join-Path (Get-Location) $PathValue))
}

function Stop-NoGo([string]$Reason) {
    Write-Output "P4 BLOCK E: NO-GO -- $Reason"
    exit 1
}

$rootPath = Resolve-FullPath $OutputRoot

if ($AcceptanceCommand -eq "") {
    $AcceptanceCommand = Join-Path (Get-Location) `
        "out/build/$Preset/Release/p3-parity-acceptance.exe"
}
$AcceptanceCommand = Resolve-FullPath $AcceptanceCommand
if (-not (Test-Path -LiteralPath $AcceptanceCommand -PathType Leaf)) {
    Stop-NoGo "acceptance command does not exist: $AcceptanceCommand"
}

foreach ($ablation in $ablations) {
    $directory = Join-Path $rootPath $ablation
    $csv = Join-Path $directory "parity.csv"
    $metadata = "$csv.metadata.json"

    # Raw evidence is written once. A partially written cell counts as
    # existing: it is evidence of an interrupted attempt, not scratch space.
    foreach ($produced in @($csv, $metadata)) {
        if (Test-Path -LiteralPath $produced) {
            Stop-NoGo "raw evidence already exists and is immutable: $produced"
        }
    }

    [void](New-Item -ItemType Directory -Force -Path $directory)
    Write-Output "P4 BLOCK E: running $ablation at N=$cellDrones H=${cellHorizon}s"
    & $AcceptanceCommand --drones $cellDrones --horizon $cellHorizon `
        --seed $cellSeed --scenario $cellScenario --controller $ablation `
        --csv $csv --metadata $metadata
    if ($LASTEXITCODE -ne 0) {
        Stop-NoGo "$ablation cell did not pass (exit $LASTEXITCODE)"
    }
    foreach ($produced in @($csv, $metadata)) {
        if (-not (Test-Path -LiteralPath $produced -PathType Leaf)) {
            Stop-NoGo "$ablation cell produced no $produced"
        }
    }
}

Write-Output "P4 BLOCK E: all ablation parity cells green"
exit 0

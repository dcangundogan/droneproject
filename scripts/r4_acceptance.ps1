#requires -Version 5.1
# R4 acceptance: switch a live 10k swarm between shipped packs while the old
# scene continues rendering, then gate the one-frame commit and generation.
[CmdletBinding()]
param(
    [string]$BuildDir = "out/build/windows-cuda/Release",
    [int]$Drones = 10000,
    [string]$From = "default",
    [string]$To = "dusk"
)

$ErrorActionPreference = "Stop"
$frames = 600
$switchFrame = 240
$frameBudgetMs = 16.667

$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
if (-not [IO.Path]::IsPathRooted($BuildDir)) {
    $BuildDir = Join-Path $repoRoot $BuildDir
}
$viewer = Join-Path $BuildDir "drone-view.exe"
if (-not (Test-Path -LiteralPath $viewer -PathType Leaf)) {
    throw "drone-view not found: $viewer"
}

$outDir = Join-Path $repoRoot "out"
New-Item -ItemType Directory -Force $outDir | Out-Null
$profile = Join-Path $outDir "r4-profile.csv"
$output = @(& $viewer --live --backend gpu --drones $Drones --camera path:orbit `
    --environment $From --switch-environment $To --switch-frame $switchFrame `
    --realistic --shadows on --width 2560 --height 1440 --vsync off `
    --frames $frames --profile $profile 2>&1)
if ($LASTEXITCODE -ne 0) {
    $output | ForEach-Object { Write-Host $_ }
    throw "R4 drone-view failed with exit $LASTEXITCODE"
}

$swapLine = $output | Where-Object { $_ -match '^environment_swap ' } |
    Select-Object -Last 1
if ($null -eq $swapLine) { throw "drone-view did not report an environment swap" }
if ($swapLine -notmatch 'id=([^ ]+) cpu_ms=([0-9.eE+-]+) frame=([0-9]+) obstacle_generation=([0-9]+)') {
    throw "malformed environment swap report: $swapLine"
}
$id = $Matches[1]
$swapCpuMs = [double]::Parse(
    $Matches[2], [Globalization.CultureInfo]::InvariantCulture)
$committedFrame = [int]$Matches[3]
$generation = [uint64]$Matches[4]
if ($id -ne $To) { throw "active pack is $id; expected $To" }
if ($generation -lt 2) { throw "obstacle generation did not advance" }

$lines = @(Get-Content -LiteralPath $profile)
$summary = [Array]::IndexOf(
    $lines, "# stage,cpu_mean_ms,cpu_p99_ms,gpu_mean_ms,gpu_p99_ms,frames,dropped")
if ($summary -lt 2) { throw "profile CSV has no summary block" }
$rows = @($lines[0..($summary - 1)] | ConvertFrom-Csv)
$swapRows = @($rows | Where-Object { [int]$_.frame -eq $committedFrame })
if ($swapRows.Count -eq 0) { throw "swap frame $committedFrame is absent from profile" }
$swapFrameMs = 0.0
foreach ($row in $swapRows) {
    if ($row.stage -in @('frame', 'present')) {
        $swapFrameMs += [double]::Parse(
            $row.cpu_ms, [Globalization.CultureInfo]::InvariantCulture)
    }
}

$passed = $swapCpuMs -le $frameBudgetMs -and $swapFrameMs -le $frameBudgetMs
Write-Host "R4 environment-pack acceptance summary"
Write-Host ("  {0} -> {1} requested={2} committed={3}" -f `
    $From, $To, $switchFrame, $committedFrame)
Write-Host ("  swap_cpu_ms={0:N3} swap_frame_ms={1:N3} budget_ms={2:N3}" -f `
    $swapCpuMs, $swapFrameMs, $frameBudgetMs)
Write-Host ("  obstacle_generation={0} acceptance={1}" -f `
    $generation, $(if ($passed) { 'PASS' } else { 'FAIL' }))
if (-not $passed) { throw "R4 hot swap exceeded one frame" }

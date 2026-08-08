#requires -Version 5.1
# R3 acceptance: live 10k CUDA simulation + zero-copy CUDA/OpenGL rendering.
[CmdletBinding()]
param(
    [string]$BuildDir = "out/build/windows-cuda/Release",
    [int]$Drones = 10000,
    [switch]$SkipNsys
)

$ErrorActionPreference = "Stop"
$warmupFrames = 300
$measuredFrames = 1800
$totalFrames = $warmupFrames + $measuredFrames
$frameBudgetMs = 16.667
$budgets = @{
    sim_cpu = 4.0
    pack_cpu = 0.5
    frame_cpu = 2.0
    total_gpu = 8.0
}

if ($Drones -le 0) { throw "Drones must be positive" }

function Convert-ToMilliseconds {
    param([string]$Value)
    return [double]::Parse($Value, [System.Globalization.CultureInfo]::InvariantCulture)
}

function Get-Statistics {
    param([double[]]$Values)
    if ($Values.Count -eq 0) { throw "cannot calculate empty statistics" }
    $sorted = @($Values | Sort-Object)
    $p99Index = [int][Math]::Ceiling(0.99 * ($sorted.Count - 1))
    return [pscustomobject]@{
        mean = [double](($Values | Measure-Object -Average).Average)
        p99 = [double]$sorted[$p99Index]
    }
}

function Get-StageStatistics {
    param([object[]]$Rows, [string]$Stage, [string]$Channel)
    $property = if ($Channel -eq "cpu") { "cpu_ms" } else { "gpu_ms" }
    $values = @(
        $Rows | Where-Object { $_.stage -eq $Stage } |
        ForEach-Object { Convert-ToMilliseconds $_.$property }
    )
    if ($values.Count -ne $measuredFrames) {
        throw "$Stage/$Channel has $($values.Count) samples; expected $measuredFrames"
    }
    return Get-Statistics $values
}

function Test-Budget {
    param([string]$Name, [object]$Statistics, [double]$Budget)
    $passed = $Statistics.mean -le $Budget -and $Statistics.p99 -le $Budget
    Write-Host ("  {0,-12} mean={1,7:N3} p99={2,7:N3} budget={3,5:N3} {4}" -f `
        $Name, $Statistics.mean, $Statistics.p99, $Budget,
        $(if ($passed) { "PASS" } else { "FAIL" }))
    return $passed
}

$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
if (-not [System.IO.Path]::IsPathRooted($BuildDir)) {
    $BuildDir = Join-Path $repoRoot $BuildDir
}
$viewer = Join-Path $BuildDir "drone-view.exe"
if (-not (Test-Path -LiteralPath $viewer -PathType Leaf)) {
    throw "drone-view not found: $viewer"
}

$outDir = Join-Path $repoRoot "out"
New-Item -ItemType Directory -Force $outDir | Out-Null
$profile = Join-Path $outDir "r3-profile.csv"
$screenshot = Join-Path $outDir "r3.png"
$timer = [System.Diagnostics.Stopwatch]::StartNew()
& $viewer --live --backend gpu --drones $Drones --camera path:orbit `
    --realistic --shadows on --width 2560 --height 1440 --vsync off `
    --frames $totalFrames --profile $profile --screenshot $screenshot
if ($LASTEXITCODE -ne 0) { throw "R3 drone-view failed with exit $LASTEXITCODE" }
$timer.Stop()

$lines = @(Get-Content -LiteralPath $profile)
$summaryHeader = "# stage,cpu_mean_ms,cpu_p99_ms,gpu_mean_ms,gpu_p99_ms,frames,dropped"
$summaryIndex = [Array]::IndexOf($lines, $summaryHeader)
if ($summaryIndex -lt 2) { throw "profile CSV has no summary block" }
$allRows = @($lines[0..($summaryIndex - 1)] | ConvertFrom-Csv)
$rows = @($allRows | Where-Object { [int]$_.frame -ge $warmupFrames })
$reportedFrames = @($rows | Select-Object -ExpandProperty frame -Unique).Count
if ($reportedFrames -ne $measuredFrames) {
    throw "profile has $reportedFrames measured frames; expected $measuredFrames"
}

$sim = Get-StageStatistics $rows "sim" "cpu"
$pack = Get-StageStatistics $rows "pack" "cpu"
$frame = Get-StageStatistics $rows "frame" "cpu"
$perFrame = @{}
foreach ($row in $rows) {
    $number = [int]$row.frame
    if (-not $perFrame.ContainsKey($number)) {
        $perFrame[$number] = [pscustomobject]@{ gpu = 0.0; total = 0.0 }
    }
    if ($row.stage -in @("shadow", "opaque", "ui")) {
        $perFrame[$number].gpu += Convert-ToMilliseconds $row.gpu_ms
    }
    if ($row.stage -eq "frame" -or $row.stage -eq "present") {
        $perFrame[$number].total += Convert-ToMilliseconds $row.cpu_ms
    }
}
$totalGpu = Get-Statistics @($perFrame.Values | ForEach-Object { [double]$_.gpu })
$totalFrame = Get-Statistics @($perFrame.Values | ForEach-Object { [double]$_.total })
$dropped = @($perFrame.Values | Where-Object { $_.total -gt $frameBudgetMs }).Count

Write-Host ""
Write-Host "R3 live-engine acceptance summary"
Write-Host ("  resolution=2560x1440 drones={0} warmup={1} measured={2} wall_s={3:N2}" -f `
    $Drones, $warmupFrames, $measuredFrames, $timer.Elapsed.TotalSeconds)
$passed = $true
$passed = (Test-Budget "sim CPU" $sim $budgets.sim_cpu) -and $passed
$passed = (Test-Budget "pack CPU" $pack $budgets.pack_cpu) -and $passed
$passed = (Test-Budget "render CPU" $frame $budgets.frame_cpu) -and $passed
$passed = (Test-Budget "total GPU" $totalGpu $budgets.total_gpu) -and $passed
$framePassed = $totalFrame.mean -le $frameBudgetMs -and `
    $totalFrame.p99 -le $frameBudgetMs -and $dropped -eq 0
Write-Host ("  frame total  mean={0,7:N3} p99={1,7:N3} budget={2,5:N3} dropped={3} {4}" -f `
    $totalFrame.mean, $totalFrame.p99, $frameBudgetMs, $dropped,
    $(if ($framePassed) { "PASS" } else { "FAIL" }))
$passed = $framePassed -and $passed

if (-not $SkipNsys) {
    $nsys = Get-Command nsys.exe -ErrorAction SilentlyContinue
    if ($null -eq $nsys) {
        $installed = Get-ChildItem `
            "C:/Program Files/NVIDIA Corporation/Nsight Systems*/target-windows-x64/nsys.exe" `
            -ErrorAction SilentlyContinue | Select-Object -First 1
        if ($null -ne $installed) { $nsys = $installed }
    }
    if ($null -eq $nsys) {
        throw "Nsight Systems not found; use -SkipNsys only for a renderer-only check"
    }
    $traceBase = Join-Path $outDir "r3-nsys"
    & $nsys.FullName profile --trace=cuda,opengl --sample=none --cpuctxsw=none `
        --cuda-event-trace=false --force-overwrite=true --output=$traceBase `
        $viewer --live --backend gpu --drones $Drones --camera path:orbit `
        --frames 120 --width 1280 --height 720 --vsync off
    if ($LASTEXITCODE -ne 0) { throw "Nsight capture failed with exit $LASTEXITCODE" }
    $statsOut = Join-Path $outDir "r3-nsys-memops.csv"
    $statsError = Join-Path $outDir "r3-nsys-stats.log"
    $statsProcess = Start-Process -FilePath $nsys.FullName -NoNewWindow -Wait `
        -PassThru -RedirectStandardOutput $statsOut -RedirectStandardError $statsError `
        -ArgumentList @("stats", "--force-export=true", `
                        "--report", "cuda_gpu_mem_size_sum", `
                        "--format", "csv", "$traceBase.nsys-rep")
    if ($statsProcess.ExitCode -ne 0) {
        throw "Nsight stats failed with exit $($statsProcess.ExitCode)"
    }
    $memops = Get-Content -LiteralPath $statsOut -Raw
    $zeroCopyPassed = $memops -notmatch "Device-to-Host"
    Write-Host ("  CUDA DtoH copies {0}" -f $(if ($zeroCopyPassed) { "0 PASS" } else { "present FAIL" }))
    $passed = $zeroCopyPassed -and $passed
}

Write-Host ("  acceptance={0}" -f $(if ($passed) { "PASS" } else { "FAIL" }))
if (-not $passed) { throw "R3 live-engine acceptance target was not met" }

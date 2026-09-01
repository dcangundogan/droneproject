# P4 campaign orchestration guards. The schedule in scripts/p4_campaign.ps1 is
# precommitted by docs/p4-campaign-design.md, so these cases pin the properties
# a silent drift would invalidate an entire campaign block with: the expensive
# blocks staying behind their gate, a recorded block staying immutable, the
# parity gate halting the campaign, and every dispatched invocation carrying
# the design record's seeds rather than seed 42.
#
# The real executables are replaced by recorders, so the guards cost no
# measurement time and can run in the CPU-only dev matrix.
if(NOT DEFINED POWERSHELL OR NOT DEFINED SOURCE_DIR OR NOT DEFINED TEST_ROOT)
    message(FATAL_ERROR "POWERSHELL, SOURCE_DIR, and TEST_ROOT are required")
endif()

set(root "${TEST_ROOT}/p4 campaign guards")
file(REMOVE_RECURSE "${root}")
file(MAKE_DIRECTORY "${root}")
set(driver "${root}/check.ps1")
file(WRITE "${driver}" [=[
param([string]$Campaign, [string]$Root)
$ErrorActionPreference = "Stop"
function Assert([bool]$Condition, [string]$Message) {
    if (-not $Condition) { throw $Message }
}

# A recorder standing in for run_experiments.ps1. It appends the arguments it
# was given to a transcript and creates the index the orchestrator expects, so
# the dispatched matrix can be inspected without running any simulation.
$recorder = Join-Path $Root 'recorder.ps1'
[System.IO.File]::WriteAllText($recorder, @'
param(
    [string]$Executable, [long[]]$Seeds, [int[]]$DroneCounts,
    [string[]]$Scenarios, [string[]]$Backends, [double]$SimDuration,
    [double]$MetricsPeriod, [string]$NeighborSearch, [string[]]$Controllers,
    [double]$FormationSpacing, [double]$RunTimeoutSeconds, [string]$Block,
    [string]$Telemetry = "on", [string]$OutputRoot
)
$ErrorActionPreference = "Stop"
[void](New-Item -ItemType Directory -Force -Path $OutputRoot)
$record = [pscustomobject][ordered]@{
    output = $OutputRoot
    seeds = ($Seeds -join ",")
    counts = ($DroneCounts -join ",")
    scenarios = ($Scenarios -join ",")
    backends = ($Backends -join ",")
    controllers = ($Controllers -join ",")
    spacing = $FormationSpacing
    duration = $SimDuration
    telemetry = $Telemetry
    block = $Block
    timeout = $RunTimeoutSeconds
}
$transcript = Join-Path $env:P4_GUARD_ROOT 'dispatch.jsonl'
[System.IO.File]::AppendAllText($transcript, ($record | ConvertTo-Json -Compress) + "`n")
[System.IO.File]::WriteAllText((Join-Path $OutputRoot 'index.csv'), "run_id`n")
exit 0
'@)

# A parity recorder standing in for p4_ablation_parity.ps1. $env:P4_PARITY_EXIT
# lets the gate be made to fail without any measurement.
$parity = Join-Path $Root 'parity.ps1'
[System.IO.File]::WriteAllText($parity, @'
param([string]$Preset, [string]$OutputRoot, [string]$AcceptanceCommand)
$ErrorActionPreference = "Stop"
$transcript = Join-Path $env:P4_GUARD_ROOT 'parity.jsonl'
[System.IO.File]::AppendAllText($transcript, $OutputRoot + "`n")
if ($env:P4_PARITY_EXIT -eq '1') { exit 1 }
[void](New-Item -ItemType Directory -Force -Path $OutputRoot)
[System.IO.File]::WriteAllText((Join-Path $OutputRoot 'parity.csv'), "ok`n")
exit 0
'@)

# The benchmark is a native executable taking POSIX-style flags, so it needs a
# recorder with no typed parameters: everything lands in $args.
$benchmark = Join-Path $Root 'benchmark.ps1'
[System.IO.File]::WriteAllText($benchmark, @'
$ErrorActionPreference = "Stop"
$transcript = Join-Path $env:P4_GUARD_ROOT 'benchmark.jsonl'
[System.IO.File]::AppendAllText($transcript, ($args -join " ") + "`n")
$csv = $null
for ($i = 0; $i -lt $args.Count - 1; $i++) {
    if ($args[$i] -eq '--csv') { $csv = $args[$i + 1] }
}
if ($csv) {
    [void](New-Item -ItemType Directory -Force -Path (Split-Path -Parent $csv))
    [System.IO.File]::WriteAllText($csv, "schema_version`n")
}
exit 0
'@)

function Reset-Transcript([string]$Output) {
    if (Test-Path -LiteralPath $Output) { Remove-Item -Recurse -Force $Output }
    [void](New-Item -ItemType Directory -Force -Path $Output)
    $env:P4_GUARD_ROOT = $Output
}

function Invoke-Campaign([string]$Output, [string]$Block, [switch]$Expensive) {
    $arguments = @{
        Block = $Block; OutputRoot = $Output
        RunnerScript = $recorder; ParityScript = $parity
        Executable = $recorder; BenchmarkCommand = $benchmark
        AcceptanceCommand = $recorder
    }
    if ($Expensive) { $arguments.ContinueExpensive = $true }
    # The campaign writes progress to the pipeline; without Out-Null it would
    # be collected into this function's return value alongside the exit code.
    & $Campaign @arguments | Out-Null
    return $LASTEXITCODE
}

# PowerShell unwraps a single-element array on return, so every call site
# wraps the result in @() rather than trusting the @() here.
function Get-Dispatch([string]$Output) {
    $path = Join-Path $Output 'dispatch.jsonl'
    if (-not (Test-Path -LiteralPath $path)) { return @() }
    return @(Get-Content -LiteralPath $path | ForEach-Object { $_ | ConvertFrom-Json })
}

# 1. Every expensive block is refused without -ContinueExpensive, and nothing
#    is written. The budget is named so the cost of proceeding is stated.
foreach ($block in @('A', 'B', 'C', 'D')) {
    $output = Join-Path $Root "gate-$block"
    Reset-Transcript $output
    $exit = Invoke-Campaign $output $block
    Assert ($exit -ne 0) "Block $block ran without -ContinueExpensive"
    Assert ((@(Get-Dispatch $output)).Count -eq 0) "Block $block dispatched work while refused"
    Assert (-not (Test-Path -LiteralPath (Join-Path $output "block-$($block.ToLowerInvariant())"))) `
        "Block $block created its output root while refused"
}

# 2. The cheap blocks need no flag.
foreach ($block in @('E', '0')) {
    $output = Join-Path $Root "cheap-$block"
    Reset-Transcript $output
    $exit = Invoke-Campaign $output $block
    Assert ($exit -eq 0) "Block $block was refused"
}

# 3. A failing parity gate halts the campaign and reports NO-GO.
$output = Join-Path $Root 'parity-nogo'
Reset-Transcript $output
$env:P4_PARITY_EXIT = '1'
try {
    $exit = Invoke-Campaign $output 'E'
} finally {
    Remove-Item Env:\P4_PARITY_EXIT -ErrorAction SilentlyContinue
}
Assert ($exit -ne 0) 'Failing parity gate did not halt the campaign'

# 4. A recorded block is immutable: re-running it is refused and the recorded
#    output is not touched.
$output = Join-Path $Root 'immutable'
Reset-Transcript $output
Assert ((Invoke-Campaign $output '0') -eq 0) 'Calibration block failed'
$before = @{}
Get-ChildItem -LiteralPath (Join-Path $output 'block-0') -Recurse -File | ForEach-Object {
    $before[$_.FullName] = (Get-FileHash -LiteralPath $_.FullName -Algorithm SHA256).Hash
}
Assert ($before.Count -gt 0) 'Calibration block wrote nothing'
$dispatchedBefore = (@(Get-Dispatch $output)).Count
$exit = Invoke-Campaign $output '0'
Assert ($exit -ne 0) 'Recorded block was re-run'
Assert ((@(Get-Dispatch $output)).Count -eq $dispatchedBefore) 'Refused rerun still dispatched work'
foreach ($path in $before.Keys) {
    $now = (Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash
    Assert ($now -eq $before[$path]) "Refused rerun changed $path"
}

# 5. Every dispatched invocation carries the design record's schedule.
$stochastic = (1001..1030) -join ','
$repeats = (1001..1010) -join ','
$allN = '100,500,1000,2000,10000'
$ablations = 'apf-full,apf-no-tangent,apf-no-lookahead,apf-no-closing-rate,apf-naive'

$output = Join-Path $Root 'schedule-0'
Reset-Transcript $output
Assert ((Invoke-Campaign $output '0') -eq 0) 'Calibration block failed'
$calibration = @(Get-Dispatch $output)
Assert ($calibration.Count -eq 1) 'Calibration dispatched more than one matrix'
Assert ($calibration[0].seeds -eq '1001') 'Calibration seed changed'
Assert ($calibration[0].counts -eq $allN) 'Calibration agent counts changed'
Assert ($calibration[0].counts -match '10000') 'Calibration must still cover the largest cell'
Assert ($calibration[0].backends -eq 'cpu,gpu') 'Calibration must cover both backends'
Assert ($calibration[0].controllers -eq 'apf-full') 'Calibration must use the full controller'
Assert ($calibration[0].spacing -eq 10.8) 'Calibration spacing is not the amended 10.8 m'
Assert ($calibration[0].duration -eq 220) 'Primary horizon changed'
Assert ($calibration[0].timeout -ge 60) 'Timeout floor lost'

$output = Join-Path $Root 'schedule-a'
Reset-Transcript $output
Assert ((Invoke-Campaign $output 'A' -Expensive) -eq 0) 'Block A failed'
$blockA = @(Get-Dispatch $output)
Assert ($blockA[0].seeds -eq $repeats) 'Block A is not a ten-repeat block'
Assert ($blockA[0].backends -eq 'cpu,gpu') 'Block A must carry both scalability arms'
Assert ($blockA[0].counts -eq $allN) 'Block A must keep the largest cell'

$output = Join-Path $Root 'schedule-b'
Reset-Transcript $output
Assert ((Invoke-Campaign $output 'B' -Expensive) -eq 0) 'Block B failed'
$blockB = @(Get-Dispatch $output)
Assert ($blockB[0].seeds -eq $stochastic) 'Block B is not a thirty-seed block'
Assert ($blockB[0].controllers -eq $ablations) 'Block B ablation set changed'
Assert ($blockB[0].scenarios -eq 'patrol,survey') 'Block B must cover both primary scenarios'
Assert ($blockB[0].counts -eq '100,500,1000,2000') 'Block B must stop at N=2000'
Assert ($blockB[0].spacing -eq 10.8) 'Block B must be dense'
Assert ($blockB[0].backends -eq 'gpu') 'Block B backend changed'

$output = Join-Path $Root 'schedule-c'
Reset-Transcript $output
Assert ((Invoke-Campaign $output 'C' -Expensive) -eq 0) 'Block C failed'
$blockC = @(Get-Dispatch $output)
Assert ($blockC[0].counts -eq '100,500,1000,2000') 'Block C must stop at N=2000'
Assert ($blockC[0].seeds -eq $stochastic) 'Block C is not a thirty-seed block'
Assert ($blockC[0].spacing -eq 0) 'Block C must use the shipped automatic spacing'
Assert ($blockC[0].scenarios -eq 'patrol') 'Block C scenario changed'

$output = Join-Path $Root 'schedule-d'
Reset-Transcript $output
Assert ((Invoke-Campaign $output 'D' -Expensive) -eq 0) 'Block D failed'
$blockD = @(Get-Dispatch $output)
$telemetryStates = @($blockD | ForEach-Object { $_.telemetry })
Assert ($telemetryStates -contains 'on' -and $telemetryStates -contains 'off') `
    'Block D must measure telemetry both on and off'
foreach ($row in $blockD) {
    Assert ($row.duration -eq 20) 'Throughput horizon changed'
    Assert ($row.scenarios -eq 'none') 'Throughput must not run a mission'
    Assert ($row.seeds -eq $repeats) 'Throughput repeat count changed'
}

# The neighbour-search sweep is a throughput measurement, and all-pairs is
# capped because it is O(N^2): a full-mission all-pairs cell would cost more
# than the rest of the campaign.
$sweeps = @(Get-Content -LiteralPath (Join-Path $output 'benchmark.jsonl'))
Assert ($sweeps.Count -eq 2) 'Expected one grid and one all-pairs sweep'
$grid = @($sweeps | Where-Object { $_ -match '--search grid' })
$allPairs = @($sweeps | Where-Object { $_ -match '--search all-pairs' })
Assert ($grid.Count -eq 1) 'Missing the grid sweep'
Assert ($allPairs.Count -eq 1) 'Missing the all-pairs sweep'
Assert ($grid[0] -match '--drones 100,500,1000,2000,10000') 'Grid sweep agent counts changed'
Assert ($allPairs[0] -match '--drones 100,500,1000,2000(\s|$)') 'All-pairs sweep is not capped at N=2000'
foreach ($sweep in $sweeps) {
    Assert ($sweep -match '--mode end-to-end') 'Throughput sweep must be end-to-end'
    Assert ($sweep -match '--backend all') 'Throughput sweep must cover both backends'
}

# 6. No dispatched invocation anywhere may carry seed 42: it is drawn from a
#    different initialization law than every other seed.
foreach ($name in @('schedule-0', 'schedule-a', 'schedule-b', 'schedule-c', 'schedule-d')) {
    foreach ($row in @(Get-Dispatch (Join-Path $Root $name))) {
        Assert (@($row.seeds -split ',') -notcontains '42') "Seed 42 reached $name"
    }
}

# 7. The parity gate is handed the block E root, so its cells land with the
#    rest of the campaign evidence rather than in a private location.
$output = Join-Path $Root 'parity-root'
Reset-Transcript $output
Assert ((Invoke-Campaign $output 'E') -eq 0) 'Block E failed'
$parityRoots = @(Get-Content -LiteralPath (Join-Path $output 'parity.jsonl'))
Assert ($parityRoots.Count -eq 1) 'Parity gate was not invoked exactly once'
Assert ($parityRoots[0].EndsWith('block-e')) 'Parity gate did not receive the block E root'

Write-Output 'P4 campaign guards passed'
]=])
execute_process(
    COMMAND "${POWERSHELL}" -NoProfile -ExecutionPolicy Bypass -File "${driver}"
        -Campaign "${SOURCE_DIR}/scripts/p4_campaign.ps1" -Root "${root}"
    RESULT_VARIABLE result
    OUTPUT_VARIABLE stdout
    ERROR_VARIABLE stderr
    TIMEOUT 120
)
if(NOT result EQUAL 0)
    message(FATAL_ERROR "P4 campaign guards failed (${result})\n${stdout}\n${stderr}")
endif()

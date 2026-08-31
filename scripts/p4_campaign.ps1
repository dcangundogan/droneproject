# P4 campaign block orchestrator.
#
# The schedule is data, held once at the top of this file, so it can be read
# against docs/p4-campaign-design.md section 5.3 without tracing control flow.
# Nothing here may be changed in response to a measurement: the seeds, agent
# counts, horizons, spacing and repeat counts are precommitted.
#
# Blocks run in the order E -> 0 -> A -> B -> C -> D, each committing its raw
# data before the next starts, exactly as scripts/p3_acceptance.ps1 stages its
# large cells. Each block is completable on its own, so a halt after any block
# leaves a self-contained data set rather than a half-finished matrix.

[CmdletBinding()]
param(
    [string]$Preset = "windows-cuda",
    [Parameter(Mandatory = $true)]
    [ValidateSet("E", "0", "0b", "A", "B", "C", "D")]
    [string]$Block,
    # Blocks A, B, C and D carry the campaign's 12.6 h budget. They are never
    # reached implicitly.
    [switch]$ContinueExpensive,
    [string]$OutputRoot = "docs/evidence/p4-raw",
    [string]$Executable = "",
    [string]$BenchmarkCommand = "",
    [string]$AcceptanceCommand = "",
    [string]$RunnerScript = "",
    [string]$ParityScript = ""
)

$ErrorActionPreference = "Stop"
$culture = [System.Globalization.CultureInfo]::InvariantCulture

# ---------------------------------------------------------------------------
# The precommitted schedule (docs/p4-campaign-design.md sections 4.1, 5.1-5.3)
# ---------------------------------------------------------------------------

# Seed 42 installs the pinned layout with no jitter, while every other seed
# permutes the spawn slots and jitters by +/-0.2 m. It is drawn from a
# different law and is excluded from every stochastic sample. The ten-repeat
# list is a prefix of the thirty, so cross-block comparisons are paired.
$stochasticSeeds = 1001..1030
$repeatSeeds     = 1001..1010
$calibrationSeed = @(1001)

# N = 5,000 was removed by the 2026-08-31 amendment (A3) after the calibration
# probe projected the core matrix at twice its budget. Both ends of the scale
# and the headline 10,000-agent cell are kept. This is below the roadmap
# minimum and was explicitly authorised; it belongs in Limitations.
$allN            = @(100, 500, 1000, 2000, 10000)
$allPairsN       = @(100, 500, 1000, 2000)
$ablations       = @("apf-full", "apf-no-tangent", "apf-no-lookahead",
                     "apf-no-closing-rate", "apf-naive")
$primaryScenarios = @("patrol", "survey")

# 11,000 ticks of 0.020 s. The scenario's own step timeouts, settles and dwells
# sum to 217 s; 220 s rounds that up to a whole tick count.
$primaryHorizon  = 220.0
# The spacing the shipped configuration computes at its default N = 25,
# round((avoidance_radius * 1.5) * 120) / 100. The 2026-08-31 amendment (A2)
# moved the level here from 6.0 m, which sat exactly on the APF engagement
# boundary and where the probe found the mission is not flyable.
$denseSpacing    = 10.8
# Automatic spacing, as shipped. Grows linearly with N.
$sparseSpacing   = 0.0
$metricsPeriod   = 0.25
# Throughput is a per-tick cost question, not a mission question.
$throughputHorizon = 20.0

# Budget in hours from design record section 9.3, reported when a block is
# refused so the cost of proceeding is stated rather than implied.
$budget = @{
    "E" = 0.02; "0" = 0.11; "0b" = 0.11
    "A" = 0.90; "B" = 4.70; "C" = 2.35; "D" = 0.35
}
$expensive = @("A", "B", "C", "D")

# ---------------------------------------------------------------------------

function Resolve-FullPath([string]$PathValue) {
    if ([System.IO.Path]::IsPathRooted($PathValue)) {
        return [System.IO.Path]::GetFullPath($PathValue)
    }
    return [System.IO.Path]::GetFullPath((Join-Path (Get-Location) $PathValue))
}

function Stop-NoGo([string]$Reason) {
    Write-Output "P4 CAMPAIGN: NO-GO -- $Reason"
    exit 1
}

# Wall-clock cost model from design record section 9.1, fitted to the P1
# end-to-end aggregates and the P3 acceptance wall times. It sizes a schedule
# and a timeout; it is never quoted as a performance result.
function Get-ModelledRunSeconds([string]$Backend, [int]$Count, [double]$Horizon) {
    $ticks = $Horizon / 0.02
    $msPerTick = if ($Backend -eq "cpu") {
        0.30 + 0.00135 * $Count
    } else {
        0.38 + 0.000066 * $Count
    }
    $overhead = if ($Backend -eq "cpu") { 1.05 } else { 1.15 }
    return ($ticks * $msPerTick / 1000.0) * $overhead + 2.0
}

# Eight times the modelled cost of the largest cell in the invocation, floor
# 60 s. One value covers the whole invocation, so smaller cells get a more
# generous bound; the timeout is a hang guard, not a measurement.
function Get-RunTimeout([string[]]$Backends, [int[]]$Counts, [double]$Horizon) {
    $largest = 0.0
    foreach ($backend in $Backends) {
        foreach ($count in $Counts) {
            $modelled = Get-ModelledRunSeconds $backend $count $Horizon
            if ($modelled -gt $largest) { $largest = $modelled }
        }
    }
    return [Math]::Max(60.0, 8.0 * $largest)
}

$root = Resolve-FullPath $OutputRoot
$blockRoot = Join-Path $root ("block-" + $Block.ToLowerInvariant())

if ($RunnerScript -eq "") {
    $RunnerScript = Join-Path $PSScriptRoot "run_experiments.ps1"
}
$RunnerScript = Resolve-FullPath $RunnerScript
if ($ParityScript -eq "") {
    $ParityScript = Join-Path $PSScriptRoot "p4_ablation_parity.ps1"
}
$ParityScript = Resolve-FullPath $ParityScript
if ($Executable -eq "") {
    $Executable = Join-Path (Get-Location) "out/build/$Preset/Release/drone-sim.exe"
}
if ($BenchmarkCommand -eq "") {
    $BenchmarkCommand = Join-Path (Get-Location) `
        "out/build/$Preset/Release/swarm-benchmark.exe"
}

# --- Guards, each enforcing a rule from design record section 9.4 ------------

if ($expensive -contains $Block -and -not $ContinueExpensive) {
    Stop-NoGo ("block $Block is budgeted at $($budget[$Block]) h; " +
               "run block 0 first and pass -ContinueExpensive to run it")
}
if (Test-Path -LiteralPath $blockRoot) {
    Stop-NoGo "block $Block has already been recorded and is immutable: $blockRoot"
}

function Assert-CampaignSeeds([int[]]$Seeds) {
    foreach ($seed in $Seeds) {
        if ($seed -eq 42) {
            Stop-NoGo ("seed 42 uses a different initialization law and is " +
                       "excluded from every stochastic sample")
        }
    }
}

function Invoke-Runner([hashtable]$Options) {
    Assert-CampaignSeeds $Options.Seeds
    & $RunnerScript @Options
    if ($LASTEXITCODE -ne 0) {
        # A failed cell is data and stays in the index; the block still stops
        # so the failure is seen before the next block spends its budget.
        Stop-NoGo "block $Block reported failed cells; see $($Options.OutputRoot)"
    }
}

function New-RunnerOptions(
    [string]$Output, [string[]]$Controllers, [int[]]$Counts,
    [string[]]$Scenarios, [string[]]$Backends, [int[]]$Seeds,
    [double]$Horizon, [double]$Spacing, [string]$TelemetryState = "on"
) {
    return @{
        Executable = $Executable
        OutputRoot = $Output
        Controllers = $Controllers
        DroneCounts = $Counts
        Scenarios = $Scenarios
        Backends = $Backends
        Seeds = $Seeds
        SimDuration = $Horizon
        MetricsPeriod = $metricsPeriod
        FormationSpacing = $Spacing
        Telemetry = $TelemetryState
        Block = $Block
        RunTimeoutSeconds = (Get-RunTimeout $Backends $Counts $Horizon)
    }
}

Write-Output ("P4 CAMPAIGN: block $Block, budgeted at $($budget[$Block]) h, " +
              "output $blockRoot")

switch ($Block) {
    "E" {
        # Gate. Any parity failure halts the campaign.
        & $ParityScript -Preset $Preset -OutputRoot $blockRoot `
            -AcceptanceCommand $AcceptanceCommand
        if ($LASTEXITCODE -ne 0) {
            Stop-NoGo "ablation parity gate did not pass"
        }
    }
    { $_ -in @("0", "0b") } {
        # Calibration probe. Its measured wall time is compared against
        # Get-ModelledRunSeconds before any expensive block is allowed. Block 0
        # is immutable and already recorded, so the probe repeated after the
        # 2026-08-31 amendment is recorded separately as 0b.
        Invoke-Runner (New-RunnerOptions $blockRoot @("apf-full") $allN `
            @("patrol") @("cpu", "gpu") $calibrationSeed `
            $primaryHorizon $denseSpacing)
    }
    "A" {
        # CPU arm of the scalability comparison. Its GPU arm is the
        # apf-full/patrol slice of block B restricted to seeds 1001-1010, and
        # is not re-run here.
        Invoke-Runner (New-RunnerOptions $blockRoot @("apf-full") $allN `
            @("patrol") @("cpu") $repeatSeeds $primaryHorizon $denseSpacing)
    }
    "B" {
        # The ablation block, both primary scenarios, dense spacing.
        Invoke-Runner (New-RunnerOptions $blockRoot $ablations $allN `
            $primaryScenarios @("gpu") $stochasticSeeds `
            $primaryHorizon $denseSpacing)
    }
    "C" {
        # The density contrast: automatic spacing against block B's dense
        # spacing at the same controller, agent count and seed.
        Invoke-Runner (New-RunnerOptions $blockRoot $ablations $allN `
            @("patrol") @("gpu") $stochasticSeeds `
            $primaryHorizon $sparseSpacing)
    }
    "D" {
        # Throughput. Two separable questions, kept in separate sub-roots.
        #
        # Telemetry on against off measures the cost of the metrics path
        # itself, which on CUDA forces a synchronized_state() readback per
        # sample. In a headless run there is no renderer, so this is the
        # measurable equivalent of the zero-copy axis; the renderer zero-copy
        # claim stays with its R3/R11 evidence (design record section 11).
        foreach ($state in @("on", "off")) {
            Invoke-Runner (New-RunnerOptions (Join-Path $blockRoot "telemetry-$state") `
                @("apf-full") $allN @("none") @("cpu", "gpu") $repeatSeeds `
                $throughputHorizon $denseSpacing $state)
        }

        # Grid against all-pairs is a throughput question, not a mission one:
        # the spatial grid enumerates the same neighbours whenever its cell
        # size is at least the avoidance radius. All-pairs is capped at
        # N=2,000 because it is O(N^2) and a full-mission cell would cost more
        # than the rest of the campaign (design record section 9.3).
        $benchmarkRoot = Join-Path $blockRoot "benchmark"
        [void](New-Item -ItemType Directory -Force -Path $benchmarkRoot)
        if (-not (Test-Path -LiteralPath $BenchmarkCommand -PathType Leaf)) {
            Stop-NoGo "benchmark command does not exist: $BenchmarkCommand"
        }
        $sweeps = @(
            @{ Search = "grid";      Counts = $allN },
            @{ Search = "all-pairs"; Counts = $allPairsN }
        )
        foreach ($sweep in $sweeps) {
            $csv = Join-Path $benchmarkRoot "end-to-end-$($sweep.Search).csv"
            if (Test-Path -LiteralPath $csv) {
                Stop-NoGo "raw evidence already exists and is immutable: $csv"
            }
            $counts = ($sweep.Counts | ForEach-Object { $_.ToString($culture) }) -join ","
            & $BenchmarkCommand --mode end-to-end --backend all `
                --search $sweep.Search --drones $counts `
                --samples 200 --warmup 20 --repeats 10 --seed 1001 `
                --csv $csv --metadata "$csv.metadata.json"
            if ($LASTEXITCODE -ne 0) {
                Stop-NoGo "benchmark sweep $($sweep.Search) failed (exit $LASTEXITCODE)"
            }
        }
    }
}

Write-Output "P4 CAMPAIGN: block $Block complete"
exit 0

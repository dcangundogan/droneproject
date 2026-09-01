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
# Amendment A6, 2026-08-31. N = 10,000 is 93% of the GPU cost of the sweep, and
# that cost is a single host-side O(N^3) formation assignment rather than
# per-tick work. The axes are factored by what each block needs: scalability
# keeps the largest cell with one controller, while the ablation and density
# blocks keep all five controllers and 30 seeds and stop at N = 2,000. This is
# a further reduction below the roadmap minimum and belongs in Limitations.
$ablationN       = @(100, 500, 1000, 2000)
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
    # Projected from the Block 0b measured table under amendment A6.
    "A" = 3.34; "B" = 1.88; "C" = 0.94; "D" = 0.35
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

# Measured wall time per backend and agent count at H = 220 s, from the Block 0b
# calibration at 10.8 m spacing (docs/evidence/p4-raw/block-0b/index.csv).
#
# Amendment A7 replaced the per-tick linear model of section 9.1 with this
# table. The model was wrong in kind, not only in its coefficients: the
# dominant cost is a one-off O(N^3) formation assignment in
# Simulation::install_transition, which no per-tick fit can represent. These
# numbers size a schedule and a timeout and are never quoted as a performance
# result -- they are dominated by that assignment, not by the controller.
$measuredAt220 = @{
    "cpu" = @{ 100 = 3.83; 500 = 19.40; 1000 = 38.18; 2000 = 80.12; 10000 = 754.58 }
    "gpu" = @{ 100 = 4.47; 500 = 4.85;  1000 = 5.31;  2000 = 7.89;  10000 = 284.09 }
}

function Get-ModelledRunSeconds([string]$Backend, [int]$Count, [double]$Horizon) {
    $table = $measuredAt220[$Backend]
    $points = @($table.Keys | Sort-Object)
    $value = $null
    if ($table.ContainsKey($Count)) {
        $value = $table[$Count]
    } elseif ($Count -le $points[0]) {
        $value = $table[$points[0]]
    } elseif ($Count -ge $points[-1]) {
        $value = $table[$points[-1]]
    } else {
        for ($i = 1; $i -lt $points.Count; $i++) {
            if ($Count -le $points[$i]) {
                $low = $points[$i - 1]; $high = $points[$i]
                $t = ($Count - $low) / [double]($high - $low)
                $value = $table[$low] + $t * ($table[$high] - $table[$low])
                break
            }
        }
    }
    # Scaling by horizon over-estimates short runs, because the assignment cost
    # is fixed rather than proportional. That is the safe direction for a hang
    # guard.
    return [Math]::Max(1.0, $value * ($Horizon / 220.0))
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
        # Scalability, both backends. Block B used to supply the GPU arm, but
        # amendment A6 stops it at N = 2,000, so it no longer reaches the
        # headline cell. Block A carries both arms on one seed set instead,
        # which also makes it a self-contained scalability data set rather than
        # two blocks stitched together. The overlap with block B at N <= 2,000
        # costs about four GPU-minutes.
        Invoke-Runner (New-RunnerOptions $blockRoot @("apf-full") $allN `
            @("patrol") @("cpu", "gpu") $repeatSeeds $primaryHorizon $denseSpacing)
    }
    "B" {
        # The ablation block, both primary scenarios, dense spacing.
        Invoke-Runner (New-RunnerOptions $blockRoot $ablations $ablationN `
            $primaryScenarios @("gpu") $stochasticSeeds `
            $primaryHorizon $denseSpacing)
    }
    "C" {
        # The density contrast: automatic spacing against block B's dense
        # spacing at the same controller, agent count and seed.
        Invoke-Runner (New-RunnerOptions $blockRoot $ablations $ablationN `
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

[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)]
    [string]$Executable,
    [long[]]$Seeds = @(42, 43, 44),
    [int[]]$DroneCounts = @(3, 5),
    [string[]]$Scenarios = @("none"),
    [ValidateSet("cpu", "gpu", "auto")]
    [string[]]$Backends = @("cpu"),
    [double]$SimDuration = 0.10,
    [double]$MetricsPeriod = 0.05,
    [ValidateSet("grid", "all-pairs")]
    [string]$NeighborSearch = "grid",
    [string]$OutputRoot = "experiment-runs"
)

$ErrorActionPreference = "Stop"
$culture = [System.Globalization.CultureInfo]::InvariantCulture

function Resolve-FullPath([string]$PathValue) {
    if ([System.IO.Path]::IsPathRooted($PathValue)) {
        return [System.IO.Path]::GetFullPath($PathValue)
    }
    return [System.IO.Path]::GetFullPath((Join-Path (Get-Location) $PathValue))
}

function Convert-ToRunToken([string]$Value) {
    $token = $Value -replace '[^A-Za-z0-9._-]', '-'
    if ([string]::IsNullOrWhiteSpace($token)) {
        throw "A matrix value produced an empty run token"
    }
    return $token
}

function Write-Utf8Csv([string]$PathValue, [object[]]$Rows) {
    $lines = @($Rows | ConvertTo-Csv -NoTypeInformation)
    # Evidence artifacts are hashed byte-for-byte, so the line ending is fixed
    # to LF rather than left to WriteAllLines' platform default. This matches
    # the C++ recorders, which all open their outputs in binary mode.
    $encoding = New-Object System.Text.UTF8Encoding($false)
    [System.IO.File]::WriteAllText(
        $PathValue, (($lines -join "`n") + "`n"), $encoding)
}

function Test-Finite([double]$Value) {
    return -not [double]::IsNaN($Value) -and -not [double]::IsInfinity($Value)
}

$executablePath = Resolve-FullPath $Executable
if (-not (Test-Path -LiteralPath $executablePath -PathType Leaf)) {
    throw "Experiment executable does not exist: $executablePath"
}
if ($Seeds.Count -eq 0 -or $DroneCounts.Count -eq 0 -or
    $Scenarios.Count -eq 0 -or $Backends.Count -eq 0) {
    throw "Every matrix dimension must contain at least one value"
}
if ($DroneCounts | Where-Object { $_ -le 0 }) {
    throw "Drone counts must be positive"
}
if (-not (Test-Finite $SimDuration) -or $SimDuration -le 0.0) {
    throw "SimDuration must be finite and positive"
}
if (-not (Test-Finite $MetricsPeriod) -or $MetricsPeriod -le 0.0) {
    throw "MetricsPeriod must be finite and positive"
}

$root = Resolve-FullPath $OutputRoot
[void](New-Item -ItemType Directory -Force -Path $root)
$rows = New-Object System.Collections.Generic.List[object]
$seen = New-Object 'System.Collections.Generic.HashSet[string]'
$resolvedSeen = New-Object 'System.Collections.Generic.HashSet[string]'
$anyFailure = $false

foreach ($backend in $Backends) {
    foreach ($count in $DroneCounts) {
        foreach ($scenario in $Scenarios) {
            foreach ($seed in $Seeds) {
                $cellId = "backend-$(Convert-ToRunToken $backend)_n-$count" +
                    "_scenario-$(Convert-ToRunToken $scenario)_seed-$seed"
                if (-not $seen.Add($cellId)) {
                    throw "Duplicate matrix cell: $cellId"
                }
                $runDirectory = Join-Path $root $cellId
                [void](New-Item -ItemType Directory -Force -Path $runDirectory)
                $metricsPath = Join-Path $runDirectory "metrics.csv"
                $manifestPath = Join-Path $runDirectory "metrics.csv.metadata.json"
                $stdoutPath = Join-Path $runDirectory "stdout.log"
                $stderrPath = Join-Path $runDirectory "stderr.log"
                $arguments = @(
                    "--backend", $backend,
                    "--headless",
                    "--drones", $count.ToString($culture),
                    "--sim-duration", $SimDuration.ToString("R", $culture),
                    "--metrics", $metricsPath,
                    "--metadata", $manifestPath,
                    "--metrics-period", $MetricsPeriod.ToString("R", $culture),
                    "--seed", $seed.ToString($culture),
                    "--scenario", $scenario,
                    "--no-websocket"
                )
                if ($NeighborSearch -eq "all-pairs") {
                    $arguments += "--all-pairs"
                }

                & $executablePath @arguments 1> $stdoutPath 2> $stderrPath
                $exitCode = $LASTEXITCODE
                $resolvedBackend = $backend
                $resolvedRunId = $cellId
                $manifestValid = $false
                if (Test-Path -LiteralPath $manifestPath -PathType Leaf) {
                    try {
                        $manifest = Get-Content -Raw -LiteralPath $manifestPath |
                            ConvertFrom-Json
                        $manifestValid = $manifest.schema -eq "p2-metadata-v1" -and
                            -not [string]::IsNullOrWhiteSpace($manifest.run_id) -and
                            @("cpu", "cuda") -contains $manifest.configuration.backend
                        if ($manifestValid) {
                            $resolvedBackend = $manifest.configuration.backend
                            $resolvedRunId = $manifest.run_id
                        }
                    } catch {
                        $manifestValid = $false
                    }
                }
                if ($manifestValid -and -not $resolvedSeen.Add($resolvedRunId)) {
                    throw "Duplicate resolved run ID: $resolvedRunId"
                }
                $succeeded = $exitCode -eq 0 -and
                    (Test-Path -LiteralPath $metricsPath -PathType Leaf) -and
                    $manifestValid
                $status = if ($succeeded) { "success" } else { "failed" }
                if (-not $succeeded) { $anyFailure = $true }
                $rows.Add([pscustomobject][ordered]@{
                    run_id = $resolvedRunId
                    requested_backend = $backend
                    backend = $resolvedBackend
                    drone_count = $count
                    scenario = $scenario
                    seed = $seed
                    neighbor_search = $NeighborSearch
                    process_exit_code = $exitCode
                    status = $status
                    metrics_path = $metricsPath
                    manifest_path = $manifestPath
                    stdout_path = $stdoutPath
                    stderr_path = $stderrPath
                })
            }
        }
    }
}

$indexPath = Join-Path $root "index.csv"
Write-Utf8Csv $indexPath $rows.ToArray()
Write-Output "P2 matrix complete: $($rows.Count) cells; index=$indexPath"
if ($anyFailure) { exit 1 }

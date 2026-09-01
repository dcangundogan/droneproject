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
    [string[]]$Controllers = @("apf-full"),
    # Block D measures the cost of the metrics path itself, which on CUDA
    # forces a synchronized_state() readback per sample. "off" omits --metrics
    # entirely, so such a cell produces wall time and logs but no raw CSV and
    # no sidecar; every other block leaves this at "on".
    [ValidateSet("on", "off")]
    [string]$Telemetry = "on",
    [double]$FormationSpacing = 0.0,
    [double]$RunTimeoutSeconds = 0.0,
    [string]$Block = "adhoc",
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

function Write-Utf8Text([string]$PathValue, [string]$Text, [System.IO.Stream]$Stream = $null) {
    $ownsStream = $null -eq $Stream
    if ($ownsStream) {
        $Stream = [System.IO.File]::Open($PathValue, [System.IO.FileMode]::CreateNew,
            [System.IO.FileAccess]::Write, [System.IO.FileShare]::Read)
    }
    try {
        $bytes = (New-Object System.Text.UTF8Encoding($false)).GetBytes($Text)
        $Stream.Write($bytes, 0, $bytes.Length)
    } finally {
        if ($ownsStream) { $Stream.Dispose() }
    }
}

function Write-Utf8Csv([string]$PathValue, [object[]]$Rows, [string[]]$Columns = @(),
                       [System.IO.Stream]$Stream = $null) {
    $lines = @($Rows | ConvertTo-Csv -NoTypeInformation)
    if ($Rows.Count -eq 0 -and $Columns.Count -gt 0) {
        $lines = @('"' + ($Columns -join '","') + '"')
    }
    # Evidence artifacts are hashed byte-for-byte, so the line ending is fixed
    # to LF rather than left to WriteAllLines' platform default. This matches
    # the C++ recorders, which all open their outputs in binary mode.
    Write-Utf8Text $PathValue (($lines -join "`n") + "`n") $Stream
}

function Write-RunLog([string]$LogPath, [string]$Text) {
    Write-Utf8Text $LogPath $Text.Replace("`r`n", "`n").Replace("`r", "`n")
}

function Test-Finite([double]$Value) {
    return -not [double]::IsNaN($Value) -and -not [double]::IsInfinity($Value)
}

function Convert-ToProcessArgument([string]$Value) {
    # Quote every argument in the native command line, escaping quotes and
    # trailing backslashes for native argv parsing.
    $escaped = $Value -replace '(\\*)"', '$1$1\"'
    $escaped = $escaped -replace '(\\+)$', '$1$1'
    return '"' + $escaped + '"'
}

function Stop-RunProcess([System.Diagnostics.Process]$Process) {
    if ($Process.HasExited) { return }
    if ([System.Environment]::OSVersion.Platform -eq [System.PlatformID]::Win32NT) {
        # Windows PowerShell 5.1 has no Process.Kill(entireProcessTree) overload.
        & "$env:SystemRoot\System32\taskkill.exe" /PID $Process.Id /T /F 2>$null | Out-Null
    } else {
        $Process.Kill($true)
    }
    if (-not $Process.WaitForExit(5000)) {
        throw "Could not stop timed-out experiment process $($Process.Id)"
    }
}

function Write-RawManifest([string]$PathValue, [object[]]$Rows, [string]$Root) {
    $manifestRows = New-Object System.Collections.Generic.List[object]
    foreach ($row in $Rows) {
        if ([string]::IsNullOrEmpty($row.metrics_path)) { continue }
        # Recorded paths are relative to the index, so they are resolved
        # against the root here rather than assumed absolute.
        $absolute = Join-Path $Root $row.metrics_path
        if (-not (Test-Path -LiteralPath $absolute -PathType Leaf)) { continue }
        $digest = (Get-FileHash -Algorithm SHA256 -LiteralPath $absolute).Hash
        $info = Get-Item -LiteralPath $absolute
        $lineCount = 0
        foreach ($line in [System.IO.File]::ReadLines($absolute)) { $lineCount++ }
        $manifestRows.Add([pscustomobject][ordered]@{
            path = $row.metrics_path
            sha256 = $digest
            bytes = $info.Length
            rows = [Math]::Max(0, $lineCount - 1)
        })
    }
    Write-Utf8Csv $PathValue $manifestRows.ToArray() @('path', 'sha256', 'bytes', 'rows')
}

$executablePath = Resolve-FullPath $Executable
if (-not (Test-Path -LiteralPath $executablePath -PathType Leaf)) {
    throw "Experiment executable does not exist: $executablePath"
}
if ($Seeds.Count -eq 0 -or $DroneCounts.Count -eq 0 -or
    $Scenarios.Count -eq 0 -or $Backends.Count -eq 0 -or $Controllers.Count -eq 0) {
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

$validControllers = @('apf-full', 'apf-no-tangent', 'apf-no-lookahead',
                     'apf-no-closing-rate', 'apf-naive')
foreach ($controller in $Controllers) {
    if ($validControllers -cnotcontains $controller) {
        throw "Unknown controller: $controller"
    }
}
if (-not (Test-Finite $FormationSpacing) -or $FormationSpacing -lt 0.0) {
    throw "FormationSpacing must be finite and non-negative"
}
if (-not (Test-Finite $RunTimeoutSeconds) -or $RunTimeoutSeconds -lt 0.0 -or
    $RunTimeoutSeconds -gt [int]::MaxValue / 1000.0) {
    throw "RunTimeoutSeconds must be finite and between 0 and $([int]::MaxValue / 1000.0)"
}

$root = Resolve-FullPath $OutputRoot
$indexPath = Join-Path $root 'index.csv'
$rawManifestPath = Join-Path $root 'raw-manifest.csv'
foreach ($path in @($indexPath, $rawManifestPath)) {
    if (Test-Path -LiteralPath $path) {
        throw "raw evidence already exists and is immutable: $path"
    }
}
$densityToken = if ($FormationSpacing -gt 0.0) {
    's' + $FormationSpacing.ToString('R', $culture)
} else { 'auto' }
$spacingValue = if ($FormationSpacing -gt 0.0) {
    $FormationSpacing.ToString('R', $culture)
} else { 'automatic' }

# Preflight every cell before writing anything, including interrupted runs
# that left only a log or a metadata sidecar rather than a metrics CSV.
$cells = New-Object System.Collections.Generic.List[object]
$seen = New-Object 'System.Collections.Generic.HashSet[string]' ([StringComparer]::OrdinalIgnoreCase)
foreach ($controller in $Controllers) {
    foreach ($backend in $Backends) {
        foreach ($count in $DroneCounts) {
            foreach ($scenario in $Scenarios) {
                foreach ($seed in $Seeds) {
                    $cellId = "controller-$(Convert-ToRunToken $controller)" +
                        "_backend-$(Convert-ToRunToken $backend)_n-$count" +
                        "_scenario-$(Convert-ToRunToken $scenario)" +
                        "_density-$(Convert-ToRunToken $densityToken)_seed-$seed"
                    # Appended only when telemetry is off, so every existing
                    # cell identifier keeps the form the P2 and P4 guards pin.
                    if ($Telemetry -eq 'off') { $cellId += '_telemetry-off' }
                    if (-not $seen.Add($cellId)) {
                        throw "Duplicate matrix cell: $cellId"
                    }
                    $runDirectory = Join-Path $root $cellId
                    if (Test-Path -LiteralPath $runDirectory) {
                        throw "raw evidence already exists and is immutable: $runDirectory"
                    }
                    $cells.Add([pscustomobject]@{
                        Controller = $controller; Backend = $backend; Count = $count
                        Scenario = $scenario; Seed = $seed; Id = $cellId; Directory = $runDirectory
                    })
                }
            }
        }
    }
}

[void](New-Item -ItemType Directory -Force -Path $root)
$rows = New-Object System.Collections.Generic.List[object]
$resolvedSeen = New-Object 'System.Collections.Generic.HashSet[string]'
$anyFailure = $false
# Reserve the root atomically, including against invocations with other cells.
# Keep the same handle through publication so no existing index is reopened.
try {
    $indexStream = [System.IO.File]::Open($indexPath, [System.IO.FileMode]::CreateNew,
        [System.IO.FileAccess]::Write, [System.IO.FileShare]::Read)
} catch {
    throw "raw evidence already exists or cannot be reserved and is immutable: $indexPath"
}
try {
    foreach ($cell in $cells) {
        $controller = $cell.Controller
        $backend = $cell.Backend
        $count = $cell.Count
        $scenario = $cell.Scenario
        $seed = $cell.Seed
        $cellId = $cell.Id
        $runDirectory = $cell.Directory
        [void](New-Item -ItemType Directory -Path $runDirectory)
        $telemetryOn = $Telemetry -eq 'on'
        # Every recorded path is relative to the index, with forward slashes,
        # so a recorded tree can be read after it is moved, archived, or
        # deposited. The child runs inside its own cell directory and is given
        # bare file names, which makes the sidecar's own raw_csv_path relative
        # too; aggregation resolves both against the file that names them.
        $metricsAbsolute = Join-Path $runDirectory "metrics.csv"
        $manifestAbsolute = Join-Path $runDirectory "metrics.csv.metadata.json"
        $stdoutAbsolute = Join-Path $runDirectory "stdout.log"
        $stderrAbsolute = Join-Path $runDirectory "stderr.log"
        $metricsPath = if ($telemetryOn) { "$cellId/metrics.csv" } else { '' }
        $manifestPath = if ($telemetryOn) {
            "$cellId/metrics.csv.metadata.json"
        } else { '' }
        $stdoutPath = "$cellId/stdout.log"
        $stderrPath = "$cellId/stderr.log"
        $arguments = @(
            "--backend", $backend,
            "--headless",
            "--controller", $controller,
            "--drones", $count.ToString($culture),
            "--sim-duration", $SimDuration.ToString("R", $culture),
            "--seed", $seed.ToString($culture),
            "--scenario", $scenario,
            "--scenario-no-loop",
            "--no-websocket"
        )
        if ($telemetryOn) {
            $arguments += @(
                "--metrics", "metrics.csv",
                "--metadata", "metrics.csv.metadata.json",
                "--metrics-period", $MetricsPeriod.ToString("R", $culture)
            )
        }
        if ($FormationSpacing -gt 0.0) {
            $arguments += @('--formation-spacing', $FormationSpacing.ToString('R', $culture))
        }
        if ($NeighborSearch -eq "all-pairs") {
            $arguments += "--all-pairs"
        }

        $attemptedUtc = [DateTime]::UtcNow.ToString('o', $culture)
        $stopwatch = [System.Diagnostics.Stopwatch]::StartNew()
        $process = $null
        $processStarted = $false
        $stdoutRead = $null
        $stderrRead = $null
        $stdoutText = ''
        $stderrText = ''
        $launchError = ''
        $timedOut = $false
        $exitCode = -1
        try {
            $startInfo = New-Object System.Diagnostics.ProcessStartInfo
            $startInfo.FileName = $executablePath
            $startInfo.Arguments = ($arguments | ForEach-Object { Convert-ToProcessArgument $_ }) -join ' '
            $startInfo.WorkingDirectory = $runDirectory
            $startInfo.UseShellExecute = $false
            $startInfo.CreateNoWindow = $true
            $startInfo.RedirectStandardOutput = $true
            $startInfo.RedirectStandardError = $true
            $process = New-Object System.Diagnostics.Process
            $process.StartInfo = $startInfo
            if (-not $process.Start()) { throw 'Could not start experiment process' }
            $processStarted = $true
            # Drain both streams concurrently, including on timeout, without
            # PowerShell's redirected-file handles outliving the child process.
            $stdoutRead = $process.StandardOutput.ReadToEndAsync()
            $stderrRead = $process.StandardError.ReadToEndAsync()
            if ($RunTimeoutSeconds -gt 0.0 -and -not $process.WaitForExit(
                    [int][Math]::Ceiling($RunTimeoutSeconds * 1000.0))) {
                $timedOut = $true
                Stop-RunProcess $process
            }
            $process.WaitForExit()
            $exitCode = if ($timedOut) { -1 } else { $process.ExitCode }
        } catch {
            if ($processStarted -and -not $process.HasExited) { Stop-RunProcess $process }
            $launchError = $_.Exception.Message + "`n"
        } finally {
            $stopwatch.Stop()
            try {
                if ($null -ne $stdoutRead) { $stdoutText = $stdoutRead.GetAwaiter().GetResult() }
                if ($null -ne $stderrRead) { $stderrText = $stderrRead.GetAwaiter().GetResult() }
            } finally {
                if ($null -ne $process) { $process.Dispose() }
            }
        }
        # Finalize captured logs as LF before publishing the attempt.
        Write-RunLog $stdoutAbsolute $stdoutText
        Write-RunLog $stderrAbsolute ($stderrText + $launchError)
        $resolvedBackend = $backend
        $resolvedRunId = $cellId
        $manifestValid = $false
        if ($telemetryOn -and (Test-Path -LiteralPath $manifestAbsolute -PathType Leaf)) {
            try {
                $manifest = Get-Content -Raw -LiteralPath $manifestAbsolute |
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
        # Raw run IDs predate the campaign axes. Preserve them in the
        # index, but scope cpu/auto collision detection to each axis cell.
        $resolvedKey = "$controller|$densityToken|$resolvedRunId"
        $collision = $manifestValid -and -not $resolvedSeen.Add($resolvedKey)
        # With telemetry off there is no CSV and no sidecar to validate, so the
        # process exit code is the whole outcome; the cell contributes wall
        # time only.
        $succeeded = -not $timedOut -and -not $collision -and $exitCode -eq 0 -and (
            -not $telemetryOn -or (
                (Test-Path -LiteralPath $metricsAbsolute -PathType Leaf) -and
                $manifestValid -and $manifest.run_status -eq 'success'))
        $status = if ($timedOut) { 'timeout' } elseif ($succeeded) { 'success' } else { 'failed' }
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
            controller = $controller
            formation_spacing = $spacingValue
            block = $Block
            telemetry = $Telemetry
            wall_seconds = $stopwatch.Elapsed.TotalSeconds.ToString('R', $culture)
            attempted_utc = $attemptedUtc
        })
        if ($collision) { throw "Duplicate resolved run ID: $resolvedRunId" }
    }
} finally {
    try {
        if ($rows.Count -gt 0) {
            Write-Utf8Csv $indexPath $rows.ToArray() -Stream $indexStream
            Write-RawManifest $rawManifestPath $rows.ToArray() $root
        }
    } finally {
        $indexStream.Dispose()
    }
}
Write-Output "Experiment matrix complete: $($rows.Count) cells; index=$indexPath"
if ($anyFailure) { exit 1 }
exit 0

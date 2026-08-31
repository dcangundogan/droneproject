# P4 runner guards: no-loop, immutable raw output, both campaign axes and
# complete metrics hashes. Real short runs also exercise quoting and timeouts.
if(NOT DEFINED POWERSHELL OR NOT DEFINED DRONE_SIM OR
   NOT DEFINED SOURCE_DIR OR NOT DEFINED TEST_ROOT)
    message(FATAL_ERROR "POWERSHELL, DRONE_SIM, SOURCE_DIR, and TEST_ROOT are required")
endif()

set(root "${TEST_ROOT}/p4 runner guards")
file(REMOVE_RECURSE "${root}")
file(MAKE_DIRECTORY "${root}")
set(driver "${root}/check.ps1")
file(WRITE "${driver}" [=[
param([string]$Executable, [string]$Runner, [string]$Root)
$ErrorActionPreference = "Stop"
$culture = [System.Globalization.CultureInfo]::InvariantCulture
function Assert([bool]$Condition, [string]$Message) {
    if (-not $Condition) { throw $Message }
}
function Snapshot([string]$Directory) {
    $result = @{}
    Get-ChildItem -LiteralPath $Directory -Recurse -File | ForEach-Object {
        $result[$_.FullName] = (Get-FileHash -LiteralPath $_.FullName -Algorithm SHA256).Hash
    }
    return $result
}
function Assert-Immutable([string]$Directory, [hashtable]$Before) {
    $after = Snapshot $Directory
    Assert ($after.Count -eq $Before.Count) "Rerun added or deleted raw artifacts"
    foreach ($path in $Before.Keys) {
        Assert ($after[$path] -eq $Before[$path]) "Rerun changed $path"
    }
}
function Assert-RawManifest([string]$Directory) {
    foreach ($log in Get-ChildItem -LiteralPath $Directory -Recurse -File -Filter '*.log') {
        Assert (-not ([System.IO.File]::ReadAllText($log.FullName)).Contains("`r")) "Log must use LF: $($log.Name)"
    }
    $manifest = Join-Path $Directory 'raw-manifest.csv'
    Assert (Test-Path -LiteralPath $manifest) 'Missing raw-manifest.csv'
    $text = [System.IO.File]::ReadAllText($manifest)
    Assert ($text.StartsWith('"path","sha256","bytes","rows"')) 'Wrong raw manifest header'
    Assert (-not $text.Contains("`r")) 'Raw manifest must use LF'
    $rows = @(Import-Csv -LiteralPath $manifest)
    $files = @(Get-ChildItem -LiteralPath $Directory -Recurse -File -Filter metrics.csv)
    Assert ($rows.Count -eq $files.Count) 'Raw manifest does not list every metrics CSV'
    foreach ($file in $files) {
        # Recorded paths must be relative to the manifest, so an archived or
        # relocated tree still resolves.
        $relative = $file.FullName.Substring($Directory.Length).Replace([char]92, '/').Trim('/')
        $entry = @($rows | Where-Object { $_.path -eq $relative })
        Assert ($entry.Count -eq 1) "Missing or duplicate metrics hash for $relative"
        $digest = (Get-FileHash -LiteralPath $file.FullName -Algorithm SHA256).Hash
        Assert ($entry[0].sha256 -eq $digest) 'Incorrect SHA256'
        Assert ([long]$entry[0].bytes -eq $file.Length) 'Incorrect byte count'
        $lines = @([System.IO.File]::ReadLines($file.FullName))
        Assert ([long]$entry[0].rows -eq [Math]::Max(0, $lines.Count - 1)) 'Incorrect row count'
    }
}

function Assert-PortablePaths([string]$Directory) {
    $index = Join-Path $Directory 'index.csv'
    foreach ($row in @(Import-Csv -LiteralPath $index)) {
        foreach ($field in @('metrics_path', 'manifest_path', 'stdout_path', 'stderr_path')) {
            $value = $row.$field
            if ([string]::IsNullOrEmpty($value)) { continue }
            Assert (-not [System.IO.Path]::IsPathRooted($value)) `
                "Recorded $field is absolute and will not survive relocation: $value"
            Assert ($value.IndexOf([char]92) -lt 0) "Recorded $field is not in portable form: $value"
            Assert (Test-Path -LiteralPath (Join-Path $Directory $value)) `
                "Recorded $field does not resolve against the index: $value"
        }
        if ([string]::IsNullOrEmpty($row.manifest_path)) { continue }
        # The sidecar names its own raw CSV; that name must be relative too, or
        # aggregation fails everywhere except the machine that produced it.
        $meta = Get-Content -LiteralPath (Join-Path $Directory $row.manifest_path) -Raw | ConvertFrom-Json
        Assert (-not [System.IO.Path]::IsPathRooted($meta.raw_csv_path)) `
            "Sidecar raw_csv_path is absolute: $($meta.raw_csv_path)"
    }
}

# A second invocation must not claim the same root, even with different cells.
$concurrentRoot = Join-Path $Root 'concurrent'
$job = Start-Job -ScriptBlock {
    param($Runner, $Executable, $OutputRoot)
    & $Runner -Executable $Executable -OutputRoot $OutputRoot -Seeds 1001 -DroneCounts 3 `
        -SimDuration 3600 -RunTimeoutSeconds 2
} -ArgumentList $Runner, $Executable, $concurrentRoot
try {
    $deadline = [DateTime]::UtcNow.AddSeconds(10)
    $firstCell = Join-Path $concurrentRoot 'controller-apf-full_backend-cpu_n-3_scenario-none_density-auto_seed-1001'
    while (-not (Test-Path -LiteralPath $firstCell) -and [DateTime]::UtcNow -lt $deadline) {
        Start-Sleep -Milliseconds 20
    }
    Assert (Test-Path -LiteralPath $firstCell) 'First runner did not launch'
    Assert ($job.State -eq 'Running') 'First runner finished before overlap check'
    $refused = $false
    try {
        & $Runner -Executable $Executable -OutputRoot $concurrentRoot -Seeds 1001 -DroneCounts 3 `
            -Controllers @('apf-no-tangent')
    } catch { $refused = $_.Exception.Message -match 'immutable' }
    Assert $refused 'Concurrent runner was allowed to replace root manifests'
    $completed = Wait-Job $job -Timeout 10
    Assert ($null -ne $completed) 'First runner did not stop within its timeout'
    Receive-Job $job | Out-Null
    $concurrent = @(Import-Csv -LiteralPath (Join-Path $concurrentRoot 'index.csv'))
    Assert ($concurrent.Count -eq 1 -and $concurrent[0].controller -eq 'apf-full') 'Root index lost its owner'
    Assert ($concurrent[0].status -eq 'timeout') 'First attempt was not retained'
    Assert (@(Get-ChildItem -LiteralPath $concurrentRoot -Directory).Count -eq 1) 'Concurrent runner created raw output'
    Assert-RawManifest $concurrentRoot
} finally {
    Wait-Job $job -Timeout 10 | Out-Null
    if ($job.State -eq 'Running') { Stop-Job $job }
    Remove-Job $job -Force
}

$output = Join-Path $Root 'axes & spaces'
$options = @{
    Executable = $Executable; OutputRoot = $output; Seeds = @(1001)
    DroneCounts = @(3); Scenarios = @('none'); Backends = @('cpu')
    SimDuration = 0.10; MetricsPeriod = 0.05
    Controllers = @('apf-full', 'apf-no-tangent'); FormationSpacing = 6.0
    Block = 'guard'; RunTimeoutSeconds = 30.0
}
& $Runner @options
Assert ($LASTEXITCODE -eq 0) 'Controller matrix failed'
$indexPath = Join-Path $output 'index.csv'
$index = @(Import-Csv -LiteralPath $indexPath)
Assert ($index.Count -eq 2) 'Expected two controller cells'
Assert ($index[0].controller -eq 'apf-full' -and $index[1].controller -eq 'apf-no-tangent') 'Controller loop order changed'
foreach ($row in $index) {
    Assert ($row.formation_spacing -eq '6' -and $row.block -eq 'guard') 'Axes missing from index'
    Assert ($row.status -eq 'success' -and $row.process_exit_code -eq '0') 'Run did not succeed'
    Assert ([double]::Parse($row.wall_seconds, $culture) -gt 0) 'Missing wall time'
    Assert (-not [string]::IsNullOrWhiteSpace($row.attempted_utc)) 'Missing attempted UTC'
    [void][DateTime]::Parse($row.attempted_utc, $culture)
    $meta = Get-Content -LiteralPath (Join-Path $output $row.manifest_path) -Raw | ConvertFrom-Json
    Assert ($meta.schema -eq 'p2-metadata-v1') 'Metadata schema changed'
    Assert ($meta.command_line -match '--scenario-no-loop') 'Missing mandatory no-loop flag'
    Assert ($meta.configuration.scenario_loop -eq $false) 'Scenario still loops'
    Assert ($meta.configuration.controller -eq $row.controller) 'Controller not passed to executable'
    Assert ($meta.configuration.formation_spacing -eq '6') 'Spacing not passed to executable'
    Assert ($meta.run_id -eq $row.run_id) 'Canonical run ID was replaced'
    Assert ($meta.configuration.backend -eq $row.backend) 'Resolved backend lost'
}
Assert (-not ([System.IO.File]::ReadAllText($indexPath)).Contains("`r")) 'Index must use LF'
Assert-RawManifest $output
Assert-PortablePaths $output
$before = Snapshot $output
$refused = $false
try { & $Runner @options } catch { $refused = $_.Exception.Message -match 'immutable' }
Assert $refused 'Existing raw output was not refused'
Assert-Immutable $output $before

# Even an interrupted cell with only a stderr log is immutable, before launch.
$partial = Join-Path $Root 'partial'
$cell = Join-Path $partial 'controller-apf-full_backend-cpu_n-3_scenario-none_density-auto_seed-1001'
[void](New-Item -ItemType Directory -Path $cell)
[System.IO.File]::WriteAllText((Join-Path $cell 'stderr.log'), 'retain this failure')
$before = Snapshot $partial
$refused = $false
try {
    & $Runner -Executable $Executable -OutputRoot $partial -Seeds 1001 -DroneCounts 3
} catch { $refused = $_.Exception.Message -match 'immutable' }
Assert $refused 'Incomplete raw output was not refused'
Assert-Immutable $partial $before

# A real run cannot finish this horizon before the small wall-clock timeout.
$timeoutRoot = Join-Path $Root 'timeout'
& $Runner -Executable $Executable -OutputRoot $timeoutRoot -Seeds 1001 -DroneCounts 3 `
    -SimDuration 3600 -RunTimeoutSeconds 0.05
Assert ($LASTEXITCODE -ne 0) 'Timeout did not fail the batch'
$timeout = @(Import-Csv -LiteralPath (Join-Path $timeoutRoot 'index.csv'))
Assert ($timeout.Count -eq 1 -and $timeout[0].status -eq 'timeout') 'Timeout not retained in index'
Assert ($timeout[0].process_exit_code -eq '-1') 'Timeout exit code changed'
Assert ([double]::Parse($timeout[0].wall_seconds, $culture) -lt 10) 'Timeout did not bound execution'
Assert ($timeout[0].formation_spacing -eq 'automatic') 'Automatic spacing not recorded'
Assert-RawManifest $timeoutRoot

# Failed cells remain indexed; a later successful cell must still run.
$failureRoot = Join-Path $Root 'failure'
& $Runner -Executable $Executable -OutputRoot $failureRoot -Seeds 1001 -DroneCounts 3 `
    -Scenarios @('unknown-scenario', 'none')
Assert ($LASTEXITCODE -ne 0) 'Failed process did not fail the batch'
$failed = @(Import-Csv -LiteralPath (Join-Path $failureRoot 'index.csv'))
Assert ($failed.Count -eq 2) 'Failed cell was dropped'
Assert ($failed[0].status -eq 'failed' -and $failed[0].process_exit_code -ne '0') 'Process failure not retained'
Assert ($failed[1].status -eq 'success') 'Batch did not continue after failed cell'
Assert-RawManifest $failureRoot

# A launch error still publishes the attempted cell and its diagnostic log.
$badExecutable = Join-Path $Root 'invalid-executable.exe'
[System.IO.File]::WriteAllText($badExecutable, 'not an executable')
$launchRoot = Join-Path $Root 'launch failure'
& $Runner -Executable $badExecutable -OutputRoot $launchRoot -Seeds 1001 -DroneCounts 3
Assert ($LASTEXITCODE -ne 0) 'Launch error did not fail the batch'
$launch = @(Import-Csv -LiteralPath (Join-Path $launchRoot 'index.csv'))
Assert ($launch.Count -eq 1 -and $launch[0].status -eq 'failed') 'Launch attempt was lost'
Assert ($launch[0].process_exit_code -eq '-1') 'Launch error exit code changed'
Assert ((Get-Item -LiteralPath (Join-Path $launchRoot $launch[0].stderr_path)).Length -gt 0) 'Launch diagnostic was lost'
Assert-RawManifest $launchRoot

# Reject invalid dimensions before producing any output.
foreach ($invalid in @(
    @{Controllers = @('unknown-controller')}, @{Controllers = @()},
    @{Controllers = @('apf-full', 'apf-full')}, @{FormationSpacing = -1.0},
    @{FormationSpacing = [double]::NaN}, @{RunTimeoutSeconds = -1.0},
    @{RunTimeoutSeconds = [double]::PositiveInfinity}
)) {
    $invalidRoot = Join-Path $Root 'invalid'
    $refused = $false
    try { & $Runner -Executable $Executable -OutputRoot $invalidRoot @invalid } catch { $refused = $true }
    Assert $refused 'Invalid matrix value was accepted'
    Assert (-not (Test-Path -LiteralPath $invalidRoot)) 'Invalid matrix wrote output'
}
# Block D measures the metrics path itself, so a telemetry-off cell must omit
# --metrics entirely, still be indexed with its wall time, and contribute no
# row to the raw manifest.
$telemetryRoot = Join-Path $Root 'telemetry off'
& $Runner -Executable $Executable -OutputRoot $telemetryRoot -Seeds 1001 -DroneCounts 3 `
    -SimDuration 0.10 -Telemetry off -Block 'D'
Assert ($LASTEXITCODE -eq 0) 'Telemetry-off cell failed'
$telemetry = @(Import-Csv -LiteralPath (Join-Path $telemetryRoot 'index.csv'))
Assert ($telemetry.Count -eq 1) 'Expected one telemetry-off cell'
Assert ($telemetry[0].telemetry -eq 'off') 'Telemetry axis missing from index'
Assert ($telemetry[0].status -eq 'success') 'Telemetry-off cell not successful'
Assert ([double]::Parse($telemetry[0].wall_seconds, $culture) -gt 0) 'Missing wall time'
Assert ([string]::IsNullOrEmpty($telemetry[0].metrics_path)) 'Telemetry-off cell claimed a metrics path'
Assert ([string]::IsNullOrEmpty($telemetry[0].manifest_path)) 'Telemetry-off cell claimed a manifest path'
Assert ($telemetry[0].run_id -match '_telemetry-off$') 'Telemetry-off cell id is not distinct'
Assert-PortablePaths $telemetryRoot
$telemetryCell = Join-Path $telemetryRoot $telemetry[0].run_id
Assert (-not (Test-Path -LiteralPath (Join-Path $telemetryCell 'metrics.csv'))) 'Telemetry-off wrote a metrics CSV'
Assert (Test-Path -LiteralPath (Join-Path $telemetryCell 'stdout.log')) 'Telemetry-off lost its log'
$telemetryManifest = @(Import-Csv -LiteralPath (Join-Path $telemetryRoot 'raw-manifest.csv'))
Assert ($telemetryManifest.Count -eq 0) 'Telemetry-off cell entered the raw manifest'
Assert-RawManifest $telemetryRoot

# The default is unchanged: telemetry stays on unless asked otherwise.
Assert ($index[0].telemetry -eq 'on') 'Telemetry default changed'

Write-Output 'P4 runner guards passed'
]=])
execute_process(
    COMMAND "${POWERSHELL}" -NoProfile -ExecutionPolicy Bypass -File "${driver}"
        -Executable "${DRONE_SIM}"
        -Runner "${SOURCE_DIR}/scripts/run_experiments.ps1" -Root "${root}"
    RESULT_VARIABLE result
    OUTPUT_VARIABLE stdout
    ERROR_VARIABLE stderr
    TIMEOUT 60
)
if(NOT result EQUAL 0)
    message(FATAL_ERROR "P4 runner guards failed (${result})\n${stdout}\n${stderr}")
endif()

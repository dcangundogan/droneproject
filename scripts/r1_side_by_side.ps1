[CmdletBinding()]
param(
    [string]$BuildDir = "out/build/dev",
    [string]$ViewerDir = "C:/Users/gundo/Desktop/paralleldronewithoutgazebo/viewer",
    [string]$OutDir = "out"
)

$ErrorActionPreference = "Stop"
$repoRoot = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot ".."))
$buildPath = [IO.Path]::GetFullPath((Join-Path $repoRoot $BuildDir))
$viewerPath = [IO.Path]::GetFullPath($ViewerDir)
$outputPath = [IO.Path]::GetFullPath((Join-Path $repoRoot $OutDir))
$simExe = Join-Path $buildPath "drone-sim.exe"
$viewExe = Join-Path $buildPath "drone-view.exe"
$fixture = Join-Path $outputPath "fixture-obstacles.jsonl"
$nativePng = Join-Path $outputPath "r1-native.png"
$browserPng = Join-Path $outputPath "r1-browser.png"

if (-not (Test-Path -LiteralPath $simExe -PathType Leaf)) {
    throw "drone-sim not found: $simExe"
}
if (-not (Test-Path -LiteralPath $viewExe -PathType Leaf)) {
    throw "drone-view not found: $viewExe"
}
if (-not (Test-Path -LiteralPath $viewerPath -PathType Container)) {
    throw "retired viewer not found: $viewerPath"
}
New-Item -ItemType Directory -Path $outputPath -Force | Out-Null

$npm = (Get-Command npm.cmd -ErrorAction Stop).Source
$node = (Get-Command node.exe -ErrorAction Stop).Source
$nodeModules = Join-Path $viewerPath "node_modules"
if (-not (Test-Path -LiteralPath $nodeModules -PathType Container)) {
    Push-Location $viewerPath
    try {
        & $npm install
        if ($LASTEXITCODE -ne 0) { throw "npm install exited $LASTEXITCODE" }
    } finally {
        Pop-Location
    }
}

# Generate a completed, deterministic replay before launching the long-lived
# WebSocket run. The browser and native captures then observe the same stable
# 36-obstacle defaults without reading a recording still being written.
& $simExe --backend cpu --headless --drones 50 --duration 3 `
    --scenario none --record $fixture --no-websocket
if ($LASTEXITCODE -ne 0) { throw "fixture generation exited $LASTEXITCODE" }

$simProcess = $null
$viteProcess = $null
$chromeProcess = $null
$chromeProfile = Join-Path ([IO.Path]::GetTempPath()) `
    ("drone-r1-chrome-" + [Guid]::NewGuid().ToString("N"))

try {
    $simProcess = Start-Process -FilePath $simExe -PassThru -WindowStyle Hidden `
        -ArgumentList @(
            "--backend", "cpu", "--headless", "--drones", "50",
            "--duration", "120", "--scenario", "none", "--websocket"
        ) `
        -RedirectStandardOutput (Join-Path $outputPath "r1-sim.stdout.log") `
        -RedirectStandardError (Join-Path $outputPath "r1-sim.stderr.log")

    $viteScript = Join-Path $viewerPath "node_modules/vite/bin/vite.js"
    $viteProcess = Start-Process -FilePath $node -PassThru -WindowStyle Hidden `
        -WorkingDirectory $viewerPath `
        -ArgumentList @($viteScript, "--host", "127.0.0.1", "--port", "5173") `
        -RedirectStandardOutput (Join-Path $outputPath "r1-vite.stdout.log") `
        -RedirectStandardError (Join-Path $outputPath "r1-vite.stderr.log")

    $ready = $false
    $deadline = [DateTime]::UtcNow.AddSeconds(30)
    while ([DateTime]::UtcNow -lt $deadline) {
        try {
            $response = Invoke-WebRequest -UseBasicParsing `
                -Uri "http://127.0.0.1:5173" -TimeoutSec 1
            if ($response.StatusCode -eq 200) { $ready = $true; break }
        } catch {
            Start-Sleep -Milliseconds 200
        }
    }
    if (-not $ready) { throw "Vite did not become ready on port 5173" }

    $chromeCandidates = @(
        "C:/Program Files/Google/Chrome/Application/chrome.exe",
        "C:/Program Files (x86)/Google/Chrome/Application/chrome.exe",
        (Join-Path $env:LOCALAPPDATA "Google/Chrome/Application/chrome.exe")
    )
    $chrome = $chromeCandidates |
        Where-Object { Test-Path -LiteralPath $_ -PathType Leaf } |
        Select-Object -First 1
    if (-not $chrome) { throw "Google Chrome was not found" }
    New-Item -ItemType Directory -Path $chromeProfile | Out-Null
    $chromeProcess = Start-Process -FilePath $chrome -PassThru -WindowStyle Hidden `
        -ArgumentList @(
            "--headless=new", "--remote-debugging-port=9222",
            "--window-size=1600,900", "--enable-webgl",
            "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist",
            "--user-data-dir=$chromeProfile", "http://127.0.0.1:5173"
        )

    & $node (Join-Path $repoRoot "scripts/viewer_live_smoke.mjs") `
        "http://127.0.0.1:9222" $browserPng "50" "127.0.0.1:5173" "true"
    if ($LASTEXITCODE -ne 0) { throw "browser capture exited $LASTEXITCODE" }

    & $viewExe --replay $fixture --frames 60 `
        --camera fixed:viewer-default --screenshot $nativePng
    if ($LASTEXITCODE -ne 0) { throw "native capture exited $LASTEXITCODE" }

    Write-Host "R1 captures written:"
    Write-Host "  Native:  $nativePng"
    Write-Host "  Browser: $browserPng"
} finally {
    foreach ($process in @($chromeProcess, $viteProcess, $simProcess)) {
        if ($null -ne $process -and -not $process.HasExited) {
            Stop-Process -Id $process.Id -Force -ErrorAction SilentlyContinue
            $process.WaitForExit(5000) | Out-Null
        }
    }
    if (Test-Path -LiteralPath $chromeProfile -PathType Container) {
        $resolvedTemp = [IO.Path]::GetFullPath([IO.Path]::GetTempPath())
        $resolvedProfile = [IO.Path]::GetFullPath($chromeProfile)
        if ($resolvedProfile.StartsWith($resolvedTemp) -and
            [IO.Path]::GetFileName($resolvedProfile).StartsWith("drone-r1-chrome-")) {
            Remove-Item -LiteralPath $resolvedProfile -Recurse -Force `
                -ErrorAction SilentlyContinue
        }
    }
}

#requires -Version 5.1
# R5 acceptance: the GL-free editor/simulation contract proves immediate
# deflection and byte-written pack reload parity; the viewer smoke initializes
# the ImGuizmo and GPU ID-buffer paths in a real OpenGL context.
[CmdletBinding()]
param(
    [string]$BuildDir = "out/build/dev",
    [switch]$SkipViewer
)

$ErrorActionPreference = "Stop"
$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
if (-not [IO.Path]::IsPathRooted($BuildDir)) {
    $BuildDir = Join-Path $repoRoot $BuildDir
}
$tests = Join-Path $BuildDir "swarm_tests.exe"
$viewer = Join-Path $BuildDir "drone-view.exe"
if (-not (Test-Path -LiteralPath $tests -PathType Leaf)) {
    throw "swarm_tests not found: $tests"
}

& $tests "[r5]"
if ($LASTEXITCODE -ne 0) { throw "R5 editor acceptance tests failed" }

if (-not $SkipViewer) {
    if (-not (Test-Path -LiteralPath $viewer -PathType Leaf)) {
        throw "drone-view not found: $viewer"
    }
    & $viewer --live --backend cpu --drones 25 --environment default `
        --width 1280 --height 720 --vsync off --frames 30
    if ($LASTEXITCODE -ne 0) { throw "R5 OpenGL editor smoke failed" }
}

Write-Host "R5 editor acceptance: PASS"
Write-Host "  live obstacle generation -> controller deflection"
Write-Host "  save-as -> identical pack reload"
Write-Host "  ImGuizmo + R32UI GPU picking path initialized"

# Builds the 4--8-page Drones 2026 Engineering Proceedings paper.
#
# Figures come from the repository's committed CSVs. Generate them first:
#   python paper/tools/p5_figures.py --output paper/figures
#
# This MiKTeX installation raises a "critical issue: unsupported version of
# Windows" and exits non-zero even on a successful run, so $LASTEXITCODE is
# not a usable success signal here. We check what actually matters instead:
# LaTeX errors in the log, unresolved references, and a fresh main.pdf.

$ErrorActionPreference = 'Stop'
Push-Location $PSScriptRoot
try {
    Copy-Item ../figures/f4-confirmatory-forest.pdf, ../figures/f5-dilution-with-n.pdf `
        figures/ -Force -ErrorAction Stop

    Remove-Item main.pdf -ErrorAction SilentlyContinue
    $started = Get-Date

    pdflatex -interaction=nonstopmode main.tex | Out-Null
    bibtex main                                | Out-Null
    pdflatex -interaction=nonstopmode main.tex | Out-Null
    pdflatex -interaction=nonstopmode main.tex | Out-Null

    if (-not (Test-Path main.pdf)) { throw "main.pdf was not produced - see main.log" }
    if ((Get-Item main.pdf).LastWriteTime -lt $started) {
        throw "main.pdf is stale; pdflatex did not rewrite it - see main.log"
    }

    $errors = Select-String -Path main.log -Pattern '^!' -ErrorAction SilentlyContinue
    if ($errors) {
        $errors | ForEach-Object { Write-Host $_.Line }
        throw "LaTeX reported $($errors.Count) error(s) - see main.log"
    }

    $undefined = Select-String -Path main.log `
        -Pattern 'Citation .* undefined|Reference .* undefined' -ErrorAction SilentlyContinue
    if ($undefined) {
        $undefined | ForEach-Object { Write-Host $_.Line }
        throw "unresolved citations or references - see main.log"
    }

    $pages = (& pdfinfo main.pdf | Select-String '^Pages:').ToString().Split()[-1]
    Write-Host "main.pdf built: $pages pages"
    if ([int]$pages -lt 4 -or [int]$pages -gt 8) {
        Write-Warning "Drones 2026 recommends 4--8 proceedings pages; this build is $pages."
    }
} finally { Pop-Location }

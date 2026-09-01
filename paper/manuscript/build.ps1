# Builds the manuscript. Figures must be generated first:
#   python paper/tools/p5_figures.py --output paper/figures
$ErrorActionPreference = 'Stop'
Push-Location $PSScriptRoot
try {
    pdflatex -interaction=nonstopmode main.tex
    if ($LASTEXITCODE -ne 0) { throw "pdflatex (pass 1) failed - see main.log" }

    bibtex main
    if ($LASTEXITCODE -ne 0) {
        $blg = Get-Content main.blg -Raw
        if ($blg -notmatch 'I found no \\citation commands') {
            throw "bibtex failed - see main.blg"
        }
        Write-Warning "bibtex: no citations yet (expected at skeleton stage)"
    }

    pdflatex -interaction=nonstopmode main.tex
    if ($LASTEXITCODE -ne 0) { throw "pdflatex (pass 2) failed - see main.log" }
    pdflatex -interaction=nonstopmode main.tex
    if ($LASTEXITCODE -ne 0) { throw "pdflatex (pass 3) failed - see main.log" }

    if (-not (Test-Path main.pdf)) { throw "main.pdf was not produced" }
} finally { Pop-Location }

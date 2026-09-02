# Builds the manuscript. The eight data figures must be generated first:
#   python paper/tools/p5_figures.py --output paper/figures
#
# The ninth figure, paper/figures/architecture.pdf, is NOT produced by
# p5_figures.py -- it is a hand-drawn TikZ standalone whose source
# (paper/figures/architecture.tex) is versioned while its PDF is gitignored.
# sections/architecture.tex \includegraphics it, and pdflatex stops with
# "! Emergency stop." if it is absent, so this script builds it first
# whenever it is missing or older than its source. That makes a clean
# checkout buildable with no manual pre-step.
$ErrorActionPreference = 'Stop'
Push-Location $PSScriptRoot
try {
    $figuresDir = Join-Path (Split-Path -Parent $PSScriptRoot) 'figures'
    $architectureTex = Join-Path $figuresDir 'architecture.tex'
    $architecturePdf = Join-Path $figuresDir 'architecture.pdf'
    if (-not (Test-Path $architectureTex)) {
        throw "missing $architectureTex - it is versioned and must be present"
    }
    $architectureStale = -not (Test-Path $architecturePdf)
    if (-not $architectureStale) {
        $architectureStale = (Get-Item $architectureTex).LastWriteTimeUtc -gt
                             (Get-Item $architecturePdf).LastWriteTimeUtc
    }
    if ($architectureStale) {
        Push-Location $figuresDir
        try {
            pdflatex -interaction=nonstopmode architecture.tex
            if ($LASTEXITCODE -ne 0) {
                throw "pdflatex (architecture.tex) failed - see paper/figures/architecture.log"
            }
        } finally { Pop-Location }
        if (-not (Test-Path $architecturePdf)) {
            throw "architecture.pdf was not produced"
        }
    }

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

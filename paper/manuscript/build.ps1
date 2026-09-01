# Builds the manuscript. Figures must be generated first:
#   python paper/tools/p5_figures.py --output paper/figures
$ErrorActionPreference = 'Stop'
Push-Location $PSScriptRoot
try {
    pdflatex -interaction=nonstopmode main.tex
    bibtex main
    pdflatex -interaction=nonstopmode main.tex
    pdflatex -interaction=nonstopmode main.tex
} finally { Pop-Location }

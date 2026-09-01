# Manuscript skeleton

`main.tex` `\input`s eight empty section files (`sections/introduction.tex`,
`related-work.tex`, `architecture.tex`, `methodology.tex`, `results.tex`,
`discussion.tex`, `limitations.tex`, `conclusions.tex`), matching the
roadmap's manuscript structure. No prose has been written yet -- this task
only proves the LaTeX build chain (`pdflatex` -> `bibtex` -> `pdflatex` ->
`pdflatex`, via `build.ps1`) works end to end before any content is added,
so a later build failure can never be confused with a content problem.

## Stand-in document class -- NOT submission-ready

`main.tex` currently compiles against the standard `article` class, not the
official MDPI Drones class (`mdpi.cls`). `mdpi.cls` is not installed on the
machine this skeleton was built on (`kpsewhich mdpi.cls` finds nothing) and
is not obtainable through MiKTeX's package manager -- it is not a CTAN
package, only a direct download from
[mdpi.com/authors/latex](https://www.mdpi.com/authors/latex) (or an
unofficial mirror). Fetching a third-party file needs the user's explicit
go-ahead, which this non-interactive build could not request.

Every `\input` filename in `main.tex` is already the name the MDPI version
will use, so the eight-section structure does not move when the class is
swapped in: see the header comment in `main.tex` and `Definitions/README.md`
for the exact steps (vendor the class into `Definitions/`, record it in
`docs/asset-licenses.md` as a dependency, switch `\documentclass`, rebuild).
That swap is not a one-line change, though -- `mdpi.cls` replaces the front
matter too, so `\title`/`\author`/`\maketitle` must become MDPI's own macros
(`\Title`, `\Author`, `\firstpage`, etc., per the vendored `template.tex`).

**Do not treat any PDF built from this skeleton as submission-ready.**

## Building

```bash
python paper/tools/p5_figures.py --output paper/figures
powershell -NoProfile -ExecutionPolicy Bypass -File paper/manuscript/build.ps1
```

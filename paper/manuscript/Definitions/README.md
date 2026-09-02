# Definitions/ (MDPI class files — not yet vendored)

This directory is the designated home for the official MDPI LaTeX class
bundle (`mdpi.cls` and its supporting `.bst`/logo files), exactly as it
ships in the "Definitions" subfolder of the template zip at
<https://www.mdpi.com/authors/latex>.

It is currently **empty**. `mdpi.cls` could not be obtained on the machine
this skeleton was built on:

- `kpsewhich mdpi.cls` finds nothing — it is not installed.
- MiKTeX's package manager does not offer an `mdpi` package — `mdpi.cls` is
  not distributed via CTAN, only directly from MDPI's own site (and
  unofficial GitHub mirrors).
- Fetching it from either source means downloading a third-party file,
  which needs the user's explicit go-ahead and could not be requested
  during this non-interactive build.

`paper/manuscript/main.tex` therefore currently compiles against the
standard `article` class as a stand-in. Before submission:

1. Download the official MDPI Drones LaTeX template from
   <https://www.mdpi.com/authors/latex>.
2. Copy its `Definitions/` contents into this directory.
3. Record the file(s), origin, and licence in `docs/asset-licenses.md` as a
   **dependency** entry (a document class is not rendered content, so it
   does not touch claim C17).
4. Switch the `\documentclass` line in `main.tex` to the MDPI class per the
   instructions in that file's header comment. This is not a one-line
   swap: `mdpi.cls` also replaces the front matter, so `\title`/`\author`/
   `\maketitle` must become MDPI's own macros (`\Title`, `\Author`,
   `\firstpage`, etc., per the vendored `template.tex`).
5. Re-run `build.ps1` and confirm `main.pdf` still builds.

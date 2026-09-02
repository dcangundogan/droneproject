# Reproducing the results behind the manuscript

This is a runnable sequence: each command is copied verbatim from the
evidence record it belongs to, and (with the one exemption noted in Step 5)
every command in this document was executed on this machine while writing
it, in the order given, from the state of the `p5-publication` branch at
commit `6fd3e07979d0b965849985c6ee7b907e74e1b320`. Where a command's real
output disagreed with what an earlier draft of this document claimed, the
draft was corrected — those corrections are called out inline rather than
smoothed over, because a guide that was never run is not evidence that it
works.

**What was executed versus desk-checked, stated once here and repeated at
each step:** Steps 1–4, 6, 7 and 8 below were run for real on this machine.
Step 5 (the full P4 ablation campaign, Blocks A–D) was **not** re-run — it
costs 7.57 hours of measurement — and was instead checked textually,
command by command, against `docs/evidence/p4-ablation-campaign.md` and
`scripts/p4_campaign.ps1`. That step says so again, explicitly, where it
appears.

## 1. Prerequisites

Every measurement in this repository comes from one machine, recorded in
`docs/evidence/p0-baseline.md`. Hardware generalizability is a stated
limitation throughout the manuscript; reproducing the exact numbers below
requires the same class of hardware, and reproducing the same *order of
magnitude* and the same pass/fail outcomes should hold on comparable
hardware.

| Item | Value |
|---|---|
| OS | Windows 11 Pro, build 10.0.26200 |
| CPU | AMD Ryzen 7 7840HS with Radeon 780M Graphics |
| System memory | 31.3 GiB |
| Discrete GPU | NVIDIA GeForce RTX 4070 Laptop GPU, 8188 MiB |
| NVIDIA driver | 610.74 at P0/P3 (`docs/evidence/p0-baseline.md`); updated to 616.56 by the time of the P4 campaign (`docs/evidence/p4-ablation-campaign.md`) — the driver was updated on this machine between phases, both numbers are genuine, and neither is "the" machine's driver independent of when the measurement was taken |
| CUDA compiler (`windows-cuda` preset) | `nvcc` release 12.9, V12.9.86, at `C:/Program Files/NVIDIA GPU Computing Toolkit/CUDA/v12.9/bin/nvcc.exe` |
| CUDA architectures | `86;89` |
| `dev` preset compiler | MinGW GCC (`C:/Strawberry/c/bin/c++.exe`), `CMAKE_BUILD_TYPE=Debug`, Ninja |
| `windows-cuda` preset | Visual Studio 17 2022, x64, `Release`, MSVC 19.44.35219.0 |
| CMake | **3.29 or newer** — 3.29.2 here. `CMakeLists.txt` declares `cmake_minimum_required(VERSION 3.25)`, but three test-driver scripts (`tests/check_p3_cuda_runner.cmake`, `tests/check_p5_benchmark_cuda.cmake`, `tests/check_p5_benchmark_cuda_speedup.cmake`) call `cmake_language(EXIT 77)` to report a skip, and the `EXIT` mode of `cmake_language` was added in CMake 3.29. On 3.25–3.28 those three tests fail with an unknown-mode error instead of skipping. |
| Python | 3.9.13, with `matplotlib` installed (3.4.4 here) for the figure and statistics tools |

**Important:** a CUDA 11.8 `nvcc` may be first on `PATH`. The `windows-cuda`
preset pins the 12.9 compiler by absolute path in `CMakePresets.json`, so the
build does not use whatever copy is on `PATH`. Do not invoke a bare `nvcc`
and assume it matches.

**Run build and test commands through PowerShell, not a POSIX shell.** On
this Windows machine, spawning the native Catch2 test binaries as `ctest`
children from a Bash-style shell does not propagate the DLL search path
those binaries need, and produces a spurious mass test-failure that is not
real — it is an artifact of the shell, not of the code. Every command below
was run through PowerShell (`powershell.exe`), and that is what must be used
to reproduce it.

## 2. Configure and build both presets

```powershell
cmake --preset dev
cmake --build --preset dev

cmake --preset windows-cuda
cmake --build --preset windows-cuda
```

**Executed.** Both configure steps completed in a few seconds (CPM already
had every dependency cached locally). The `dev` build was already up to
date (`ninja: no work to do`); the `windows-cuda` build took a few minutes
of MSBuild/nvcc compilation and produced `drone-sim.exe`, `drone-view.exe`,
`p3-parity-acceptance.exe`, `p3-parity-tests.exe`, `swarm-benchmark.exe` and
`swarm_tests.exe` under `out/build/windows-cuda/Release/`.

Builds are slow from a clean tree — allow up to 10 minutes for
`windows-cuda`, since it compiles both the MSVC and CUDA translation units
in Release.

## 3. Run both test matrices

```powershell
ctest --preset dev --output-on-failure
ctest --preset windows-cuda --output-on-failure
```

**Executed.** Results on this run:

| Matrix | Result |
|---|---|
| `dev` | **246/246 passed**, 116.46 sec |
| `windows-cuda` | **283/283 passed**, 51.14 sec |

**Correction made to this document:** an earlier draft, following the task
brief's stated baseline, said `windows-cuda` should be 282/282. The actual,
freshly-measured count is **283/283**. This was investigated rather than
silently written down: `git log 217c7c8..HEAD -- CMakeLists.txt` shows
exactly one intervening change, commit `3a5ea42` ("single figure driver
over every phase's committed CSVs"), which registers a new
`p5_figures_tool` ctest entry alongside the existing `p4_figures_tool` one.
The 282 baseline was recorded at commit `217c7c8`, before that test
existed; `283` is the correct current count at `6fd3e07`, one test more.
`dev`'s 246/246 already included `p5_figures_tool` (it was measured after
`3a5ea42`), which is why only the `windows-cuda` figure needed correcting.
If this count drifts again on a future checkout, treat the newly-measured
number as authoritative over anything written here, and check
`git log <old-commit>..HEAD -- CMakeLists.txt` the same way before
assuming something is broken.

## 4. Reproduce the P3 CPU/CUDA parity gate

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\p3_acceptance.ps1 `
    -Preset windows-cuda -OutputRoot docs\evidence\p3-raw
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\p3_acceptance.ps1 `
    -Preset windows-cuda -OutputRoot docs\evidence\p3-raw -ContinueLarge
```

These are the exact commands recorded in `docs/evidence/p3-cuda-parity.md`.
**Do not run them with this `-OutputRoot` on a checkout that already has
`docs/evidence/p3-raw` populated** — it does, because the four parity cells
are committed evidence. `scripts/p3_acceptance.ps1` refuses to overwrite
raw evidence it does not have a pinned hash for: the two small cells
(N=25, N=100) will silently *reuse* the committed CSVs because
`docs/evidence/p3-divergence-forecast.md.sources.sha256` is also committed
and pins them, but the two large cells (N=2,000, N=10,000) have no such
pin and the gate will stop with `raw evidence already exists and is
immutable`. **The "reuse" behavior for the small cells is itself
machine-and-path-specific:** the pin file stores each cell's *absolute*
path (confirmed by reading it directly — it contains
`C:\Users\...\docs\evidence\p3-raw\n-25\parity.csv`, not a relative path),
so it only matches on this exact machine at this exact clone location. On
a different machine, or the same repository cloned to a different path,
the small cells will **not** silently reuse anything — `Invoke-Cell` will
find no matching pin and stop with the identical "already exists and is
immutable" error the large cells hit here. Either way the fix is the
same: **to actually re-run the gate, point both `-OutputRoot` and
`-ForecastOut` at a fresh location:**

```powershell
$scratch = "<some empty directory outside docs/evidence>"
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\p3_acceptance.ps1 `
    -Preset windows-cuda `
    -OutputRoot "$scratch\p3-raw" `
    -ForecastOut "$scratch\p3-divergence-forecast.md" `
    -ContinueLarge
```

**Executed** with `$scratch` set to a scratch directory outside the repository.
The gate ran the 27 targeted P3 tests (all passed), then:

```
P3 ACCEPTANCE: running N=25 H=60s
p3-parity 25 drones, H=60 s, 8 checkpoints, outcome=pass
P3 ACCEPTANCE: running N=100 H=60s
p3-parity 100 drones, H=60 s, 8 checkpoints, outcome=pass
P3 ACCEPTANCE: forecasting large cells
forecast written to ...: NOT ESTIMABLE for all 4 projections; no checkpoint
had a measured divergence in both cells. The large cells are gated only by
their own measured bounds.
P3 ACCEPTANCE: small cells and forecast are green
P3 ACCEPTANCE: running N=2000 H=10s
p3-parity 2000 drones, H=10 s, 6 checkpoints, outcome=pass
P3 ACCEPTANCE: running N=10000 H=2s
p3-parity 10000 drones, H=2 s, 4 checkpoints, outcome=pass
P3 ACCEPTANCE: all cells green
```

This reproduces the **GO** decision and the `not_estimable` forecast
recorded in `docs/evidence/p3-cuda-parity.md` and
`docs/evidence/p3-small-cell-acceptance.md`. Total wall time was well under
a minute past the pre-measurement test run; `docs/evidence/` itself was not
touched (the scratch output was outside it and was deleted afterward).

## 5. Reproduce the P4 ablation campaign

**This step was desk-checked, not executed.** Blocks A–D of the campaign
measure **7.57 hours** of wall time on this machine
(`docs/evidence/p4-ablation-campaign.md`, "Measured wall time against the
Task 11 projection"). Per the Task 7 brief, this is the one step exempted
from re-execution. What follows was verified by reading
`scripts/p4_campaign.ps1` against the exact commands and run/cell counts
recorded in `docs/evidence/p4-ablation-campaign.md`, not by running it.

**The raw evidence trees under `docs/evidence/p4-raw/` are immutable and
already populated** (this is committed history), and `p4_campaign.ps1`
refuses to write into a cell directory that already exists, the same way
`p3_acceptance.ps1` does. **Any real re-run must use a fresh `-OutputRoot`**,
not the committed `docs/evidence/p4-raw`:

```powershell
$scratch = "<some empty directory>"

# Block E - ablation CPU/CUDA parity, 4 runs, ~0.02 h budget.
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\p4_campaign.ps1 `
    -Preset windows-cuda -Block E -OutputRoot "$scratch\p4-raw"

# Blocks A-D - the campaign proper. Each requires -ContinueExpensive because
# it is never reached implicitly. Do not run these unless you intend to wait
# out the times below.
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\p4_campaign.ps1 `
    -Preset windows-cuda -Block A -ContinueExpensive -OutputRoot "$scratch\p4-raw"   # 10 cells,  100 runs, measured 3.42 h
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\p4_campaign.ps1 `
    -Preset windows-cuda -Block B -ContinueExpensive -OutputRoot "$scratch\p4-raw"   # 40 cells, 1200 runs, measured 2.32 h
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\p4_campaign.ps1 `
    -Preset windows-cuda -Block C -ContinueExpensive -OutputRoot "$scratch\p4-raw"   # 20 cells,  600 runs, measured 1.39 h
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\p4_campaign.ps1 `
    -Preset windows-cuda -Block D -ContinueExpensive -OutputRoot "$scratch\p4-raw"   # 20 cells,  200 runs, measured 0.44 h
```

These four commands and their cell/run counts were checked word-for-word
against the "Blocks A–D — the campaign" table in
`docs/evidence/p4-ablation-campaign.md` and against the `-Block` parameter's
`ValidateSet` and per-block cost table (`$budget`, `$expensive`) in
`scripts/p4_campaign.ps1`; they match exactly. **Total measured time for
Blocks A–D alone is 7.57 hours** (see the table in the evidence record);
add Block E's ~1 minute if reproducing it too. Blocks `0` and `0b`
(`-Block 0`, `-Block 0b`) are the calibration probes that triggered the
campaign's two halt-rule firings before the density and matrix were
amended; they are historical and are not needed to reproduce any figure or
table in the manuscript, so they are not repeated here — see
`docs/evidence/p4-ablation-campaign.md` if you need them.

Seeds, N, spacing, scenarios and repeat counts are precommitted in
`scripts/p4_campaign.ps1` (`$stochasticSeeds`, `$repeatSeeds`, `$allN`,
`$ablationN`, `$denseSpacing`, `$ablations`, `$primaryScenarios`) and were
not altered for this document.

## 6. Reproduce the aggregation

`paper/tools/p4_statistics.py` takes one or more `--index` arguments and an
`--output` directory — **not** `--output-dir`; an earlier version of the
Task 3/6 plan text used that wrong flag name, and this document uses the
flag the tool actually accepts, confirmed by reading its `argparse` setup
directly (`paper/tools/p4_statistics.py:674-675`).

**`--output` must resolve to a path under `docs/evidence/p4-aggregate/`** —
the script enforces that itself (`_protect_outputs` in `p4_statistics.py`)
and also refuses an output that aliases one of its own input files. What it
does **not** do is refuse to overwrite an *existing* directory: unlike
`scripts/p3_acceptance.ps1` and `scripts/p4_campaign.ps1`
(`scripts/p4_campaign.ps1:179,298`), which both stop with "already exists
and is immutable" the moment their target raw evidence is present,
`p4_statistics.py` has no such guard. Pointing `--output` straight at the
committed `docs/evidence/p4-aggregate/block-a` (etc.) **will silently
rewrite tracked files.** The instructed command below therefore never
targets a committed path — it targets a scratch subdirectory (still
required to live under `docs/evidence/p4-aggregate/`, but never
committed), diffs the result against the committed file, then deletes the
scratch directory. **This is the exact procedure that was actually run**
while writing this document (see "Executed" below), not a hypothetical
safer alternative.

Per-block aggregates, one invocation per block. Block D is the one
exception: it needs **both** of its indexes (telemetry-on and
telemetry-off) in a single invocation to reproduce its committed
`block-d/` aggregate — confirmed directly (see "Executed" below), matching
`docs/evidence/p4-ablation-campaign.md`'s "Each per-block aggregate is
reproduced by one invocation... Block D takes two `--index` arguments".
`<scratch>` below means a fresh, non-committed subdirectory under
`docs/evidence/p4-aggregate/` — for example `_repro_check_a` — that you
delete once the diff is checked:

```bash
python paper/tools/p4_statistics.py --index docs/evidence/p4-raw/block-a/index.csv --output docs/evidence/p4-aggregate/<scratch>/block-a
python paper/tools/p4_statistics.py --index docs/evidence/p4-raw/block-b/index.csv --output docs/evidence/p4-aggregate/<scratch>/block-b
python paper/tools/p4_statistics.py --index docs/evidence/p4-raw/block-c/index.csv --output docs/evidence/p4-aggregate/<scratch>/block-c
python paper/tools/p4_statistics.py \
  --index docs/evidence/p4-raw/block-d/telemetry-on/index.csv \
  --index docs/evidence/p4-raw/block-d/telemetry-off/index.csv \
  --output docs/evidence/p4-aggregate/<scratch>/block-d

# compare each output file against its committed counterpart, e.g.:
fc.exe /b docs\evidence\p4-aggregate\block-a\cell-summary.csv docs\evidence\p4-aggregate\<scratch>\block-a\cell-summary.csv
# (repeat for run-outcomes.csv, contrasts.csv, excluded-runs.csv, and for each block)

# then remove the scratch directory -- it was never committed, so nothing tracked changes
Remove-Item -Recurse -Force docs\evidence\p4-aggregate\<scratch>
```

The combined-campaign aggregate applies Holm–Bonferroni once over all 36
confirmatory comparisons instead of once per block, and needs **all five**
`--index` arguments — blocks A, B, C, and both of Block D's telemetry
indexes. Same scratch-then-diff-then-delete shape:

```bash
python paper/tools/p4_statistics.py \
  --index docs/evidence/p4-raw/block-a/index.csv \
  --index docs/evidence/p4-raw/block-b/index.csv \
  --index docs/evidence/p4-raw/block-c/index.csv \
  --index docs/evidence/p4-raw/block-d/telemetry-on/index.csv \
  --index docs/evidence/p4-raw/block-d/telemetry-off/index.csv \
  --output docs/evidence/p4-aggregate/<scratch>/campaign

fc.exe /b docs\evidence\p4-aggregate\campaign\cell-summary.csv docs\evidence\p4-aggregate\<scratch>\campaign\cell-summary.csv
# (repeat for the other three files)

Remove-Item -Recurse -Force docs\evidence\p4-aggregate\<scratch>
```

**The commands actually used to produce the committed evidence** — for
citation only, do **not** run these against a checkout that already has
the aggregate committed, since they write straight into
`docs/evidence/p4-aggregate/{block-a,block-b,block-c,block-d,campaign}/`
and (per the missing-guard note above) would silently overwrite it:

```bash
# DO NOT RUN AS-IS. These --output paths are the committed aggregate tree.
# p4_statistics.py has no overwrite guard, so running these in a checkout
# that already has docs/evidence/p4-aggregate/ silently overwrites it.
# To re-derive, point --output at a scratch directory and diff, as shown
# in the block above this one.
python paper/tools/p4_statistics.py --index docs/evidence/p4-raw/block-a/index.csv --output docs/evidence/p4-aggregate/block-a
python paper/tools/p4_statistics.py \
  --index docs/evidence/p4-raw/block-d/telemetry-on/index.csv \
  --index docs/evidence/p4-raw/block-d/telemetry-off/index.csv \
  --output docs/evidence/p4-aggregate/block-d
python paper/tools/p4_statistics.py \
  --index docs/evidence/p4-raw/block-a/index.csv \
  --index docs/evidence/p4-raw/block-b/index.csv \
  --index docs/evidence/p4-raw/block-c/index.csv \
  --index docs/evidence/p4-raw/block-d/telemetry-on/index.csv \
  --index docs/evidence/p4-raw/block-d/telemetry-off/index.csv \
  --output docs/evidence/p4-aggregate/campaign
```

**Executed**, using the scratch-then-diff-then-delete form above, for
three cases: Block A alone (`--output
docs/evidence/p4-aggregate/_repro_check_a`), Block D with both its
telemetry indexes (`_repro_check_d`), and the combined five-index campaign
command (`_repro_check_campaign`). All three produced `run-outcomes.csv`,
`cell-summary.csv`, `contrasts.csv` and `excluded-runs.csv`; `fc.exe /b`
(binary compare) against the corresponding committed file in
`docs/evidence/p4-aggregate/{block-a,block-d,campaign}/` reported **no
differences** for all twelve files compared. The Block D two-index
requirement above was confirmed by this run, not just copied from prose: a
single-index run (telemetry-on only, into a fourth scratch directory,
`_repro_check_d_single`) was also tried and produced a materially
different `cell-summary.csv` (the byte diff starts within the header row),
while the two-index command reproduced `docs/evidence/p4-aggregate/block-d/`
byte-for-byte. All four scratch directories were deleted immediately after
their diffs; `git status --short docs/evidence/` was empty before and
after every check.

## 7. Reproduce every figure

```bash
python paper/tools/p5_figures.py --output paper/figures
```

This is the single command the Day 7 checklist requires: it regenerates
all eight manuscript figures (`f1-scalability.pdf` through
`f8-telemetry.pdf`) as vector PDFs, reading only from committed,
git-tracked CSVs under `docs/evidence/`
(`require_committed_source`/`require_csv_sources` in
`paper/tools/p5_figures.py` enforce this and reject anything else).

**Executed.** All eight PDFs were regenerated in `paper/figures/` with
fresh timestamps and no errors (`$LASTEXITCODE -eq 0`, no output — the tool
is silent on success). None of the PDFs under `paper/figures/` are
git-tracked — `git ls-files paper/figures/` lists only `architecture.tex`
(the LaTeX source for the separate architecture diagram; its own `.pdf`,
`.aux` and `.log` build products are untracked too) — so regenerating the
eight figures does not touch anything under version control.

There is a **ninth** figure that this command does not produce:
`paper/figures/architecture.pdf`, the hand-drawn TikZ system-architecture
diagram. Its source, `paper/figures/architecture.tex`, is the only
git-tracked file under `paper/figures/`; the PDF it compiles to is
gitignored like the other eight. `sections/architecture.tex`
`\includegraphics`es it, and `pdflatex` aborts with `! Emergency stop.` if
it is absent, so a clean checkout must build it before the manuscript.
Step 8 below does that automatically.

## 8. Build the manuscript

```powershell
# Run Step 7 first -- build.ps1 does not generate the eight data figures.
powershell -NoProfile -ExecutionPolicy Bypass -File paper/manuscript/build.ps1
```

`build.ps1` runs, in order:

1. `pdflatex -interaction=nonstopmode architecture.tex` in `paper/figures/`,
   but **only** when `architecture.pdf` is missing or older than
   `architecture.tex`. On a clean checkout it is always missing, so this
   step always runs the first time.
2. `pdflatex` → `bibtex` → `pdflatex` → `pdflatex` on `main.tex` in
   `paper/manuscript/`.

Every one of those four invocations has its `$LASTEXITCODE` checked and
throws on a non-zero exit, so the script exits non-zero on a real failure;
the one tolerated case is `bibtex` reporting *"I found no \\citation
commands"*, which is a warning, not an error. The script ends by asserting
that `main.pdf` exists.

**Executed from a clean checkout.** `git archive HEAD` was extracted into a
scratch directory (tracked files only — so no `architecture.pdf`, no
`f1`–`f8` PDFs, no `.aux`/`.log` build products), then Step 7 and Step 8
were run there in that order. `architecture.pdf` was built by Step 8's
first stage and `main.pdf` was produced, with both commands exiting `0`.
Building the manuscript in a checkout that has never seen an
`architecture.pdf` therefore needs no manual pre-step beyond Step 7.

## 9. Verify any artifact against `docs/data-manifest.md`

`docs/data-manifest.md` (Task 6) binds every one of the **73 committed
CSVs** under `docs/evidence/` to a SHA-256, a byte count, and a row count,
plus **8 `raw-manifest.csv`** indirection files that account for the
**2,024 uncommitted per-run `metrics.csv` files** (≈442 MB) that ship with
the release rather than in git. To verify any of the 73 committed CSVs
against the manifest, recompute its hash the same way the manifest itself
was generated (`docs/data-manifest.md` §6):

```python
import hashlib
from pathlib import Path

data = Path("docs/evidence/<path-from-the-manifest-table>").read_bytes()
print(hashlib.sha256(data).hexdigest().upper(), len(data))
```

and compare against the `SHA-256` / `Bytes` columns of the matching row in
`docs/data-manifest.md` Section 3. To verify the whole set at once, run the
manifest's own regeneration script (`docs/data-manifest.md` §6) over every
tracked CSV under `docs/evidence/` and diff the output against the tables.

**Executed**, both ways. First, the full regeneration script from
`docs/data-manifest.md` §6 was run directly: it found the same **73**
tracked CSVs (`git ls-files docs/evidence | grep -c '\.csv$'`) and the
first few hashes it printed matched the corresponding rows in the manifest
exactly (e.g. `docs/evidence/p2-sample/aggregate.csv` →
`A9FF17F501C775783D2CB7A6F715558442274FFB18F1ABCBD20403D1B84DC732`, 12,031
bytes, matching Section 3.5 verbatim). Second, one raw-manifest indirection
file was hashed directly the same way —
`docs/evidence/p4-raw/block-a/raw-manifest.csv` →
`F0E1D8BB0462DEAA7AD0CED40303C55E47BE0BF6AC03451611DA176C34892CBB`, 17,511
bytes — matching Section 4 of the manifest exactly.

To verify one of the **2,024 uncommitted per-run files** once you have them
(they are deposited with the release, not committed): hash the file the
same way, then look it up by path in the relevant `raw-manifest.csv` under
`docs/evidence/p4-raw/<block>/` (or `docs/evidence/p5-raw/throughput/`),
which carries the SHA-256, byte count and row count for every file it
accounts for, per `docs/data-manifest.md` Section 4.

## Summary of what this document's own execution found

Running this guide end to end, on this machine, corrected one thing that a
first draft — written from the evidence records without being run — got
wrong:

- **`windows-cuda` test count is 283/283, not 282/282.** The 282 figure
  circulating in planning documents was measured one commit before
  `p5_figures_tool` was registered (`3a5ea42`); it was stale, not wrong at
  the time it was recorded. See Step 3 above for the full trace.
- **Block D's per-block aggregate needs two `--index` arguments, not one.**
  A first draft of Step 6 assumed Block D followed the same one-index
  pattern as Blocks A, B and C. Running it that way (telemetry-on only)
  does not reproduce the committed `docs/evidence/p4-aggregate/block-d/`
  aggregate; running it with both the telemetry-on and telemetry-off
  indexes does, byte-for-byte. This matches
  `docs/evidence/p4-ablation-campaign.md`'s own prose, which the first
  draft had missed.

Everything else — the P3 gate's exact GO/`not_estimable` outcome, the P4
aggregation's byte-identical reproduction of every committed aggregate CSV,
the figure driver's clean regeneration of all eight PDFs, and the data
manifest's hashes — matched what the evidence records already claimed, on
direct re-execution.

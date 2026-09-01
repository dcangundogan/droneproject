# P5 Publication Package and Writing — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Produce a submission-ready MDPI Drones manuscript and a verifiable
code/data release, in which every number is traceable to a committed CSV and
every sentence is permitted by `docs/paper-claims.md`.

**Architecture:** The evidence already exists — P0 through P4 produced eight
evidence records and four committed CSV trees. P5 adds no new capability. It
repairs one measurement defect (the benchmark's CUDA end-to-end gate), builds a
single figure driver over the existing raw data, writes the manuscript against
the claims ledger, and ships a release whose manifest pins every artifact by
SHA-256. Writing tasks come last and consume only the earlier tasks' outputs.

**Tech Stack:** C++20 / CUDA 12.9 (`windows-cuda` preset), Python 3.9 stdlib +
matplotlib for figures, MDPI LaTeX template (`Definitions/mdpi.cls`) with
BibTeX, PowerShell for measurement drivers, CTest for gates.

**Spec:** `docs/superpowers/plans/2026-08-21-mdpi-drones-2026-roadmap.md` §P5
and the Day 7 acceptance checklist; `docs/paper-claims.md` is binding on every
sentence written.

## Decisions taken before implementation

Approved 2026-09-01, before any task was written. They are recorded here so
they cannot be retrofitted.

1. **C17 stays `Unavailable`. The manuscript contains no rendered figure.**
   The eleven `REPLACE` / `DO-NOT-USE-IN-PAPER` assets are not replaced.
   Renderer results (C3, C7, C8) are reported as numbered tables with their
   source CSVs. No task in this plan acquires, relicenses, or replaces an
   asset.
2. **The benchmark's CUDA end-to-end gate is repaired and Block D's GPU arm is
   re-measured.** The cause is known and is not hardware (Task 1).
3. **The manuscript is written in the MDPI LaTeX template.** Figures are
   produced as vector PDF; the bibliography is BibTeX.

## Global Constraints

Every task's requirements implicitly include this section.

- **The claims ledger governs every sentence.** `docs/paper-claims.md` is
  authoritative. **C6, C13, C14, C16 and C17 are `Unavailable` and must not
  appear in the manuscript at all** — no high-fidelity 6-DoF flight model, no
  per-drone yaw or health telemetry, no sensor/estimation/communication
  effects, no multi-algorithm control platform, no rendered-asset figure.
- **C11 is never described as an end-to-end crossover or parity result**, even
  after Task 2 succeeds. Any crossover Task 2 reveals is a new, separately
  derived quantity with its own N grid, never a validation of N = 1,250.
- **C15: every collision number names the threshold that produced it.**
  `legacy_crash_events` (0.3 m centre-to-centre) and
  `conservative_contact_events` are not interchangeable.
- **No mission-success claim of any kind.** S1 and S4 were constant across all
  2,100 P4 runs — the completion gate is all-or-nothing and never closed. S1
  and S4 are secondary diagnostics; Results and Discussion must be framed
  around S5, S2b and S6.
- **Every table and figure lists its source CSV files.** A number with no
  committed CSV behind it does not go in the manuscript.
- **Raw data is never modified.** Cleaning and aggregation write separate
  files. The raw trees are immutable and the runners refuse to overwrite them.
- **Single-machine limitation is stated wherever a time is reported.** All
  measurements come from `docs/evidence/p0-baseline.md`.
- **Interval definitions are named.** `group_ci95` is the P2-compatibility
  normal approximation; `group_ci95_t` is the Student-t interval used for every
  P4 table. Never report one as the other.
- **No fake or placeholder DOI** in `CITATION.cff`.
- **The `paper-v1.0.0` tag is created only after the full Day 7 verification
  passes.** No task before Task 15 creates a tag.
- Baselines to hold at or above: `dev` 245/245, `windows-cuda` 280/280.

## File Structure

| Path | Responsibility |
|---|---|
| `bench/backend_benchmark.cpp` | Modify: remove the P3-era end-to-end CUDA stub |
| `tests/check_p5_benchmark_cuda.cmake` | Create: asserts the GPU end-to-end arm produces measurements |
| `docs/evidence/p5-raw/throughput/` | Create: re-measured Block D GPU + CPU sweeps, immutable |
| `paper/tools/p5_figures.py` | Create: the single figure driver over every phase's CSVs |
| `paper/tools/test_p5_figures.py` | Create: its tests |
| `paper/figures/` | Create: generated vector PDFs, git-ignored, rebuilt by one command |
| `paper/figures/architecture.tex` | Create: hand-drawn TikZ architecture and data-flow figure |
| `docs/data-manifest.md` | Create: every manuscript number → source CSV → SHA-256 |
| `docs/reproduce.md` | Create: the commands that regenerate every artifact |
| `docs/data-availability.md` | Create: draft Data Availability Statement |
| `CITATION.cff` | Modify: the abstract is stale (pre-P3 wording) |
| `paper/manuscript/` | Create: MDPI LaTeX sources, one `.tex` per section |
| `docs/evidence/p5-release.md` | Create: the release verification record |

---

## Task 1: Repair the benchmark's CUDA end-to-end gate

The P4 campaign recorded `not_available` for every GPU throughput row. The
cause is not hardware: `bench/backend_benchmark.cpp` short-circuits
`end-to-end` mode before it ever asks whether CUDA is present. The `backend`
mode path immediately below it does ask, correctly. This is a P3-era stub that
outlived its condition.

**Files:**
- Modify: `bench/backend_benchmark.cpp:108` (usage string), `:612-633` (the gate)
- Create: `tests/check_p5_benchmark_cuda.cmake`
- Modify: `CMakeLists.txt` (register the check)

**Interfaces:**
- Consumes: `drone::cuda_runtime_available()` from `swarm_core`; the
  `DRONE_HAS_CUDA` compile definition.
- Produces: a `swarm-benchmark --mode end-to-end --backend gpu` invocation that
  emits `status=ok` rows on CUDA hardware. Task 2 depends on this.

- [ ] **Step 1: Confirm the defect reproduces**

```bash
./out/build/windows-cuda/Release/swarm-benchmark.exe --mode end-to-end --backend gpu --search grid --drones 100 --samples 20 --warmup 5 --repeats 1 --seed 1001
```

Expected: stderr contains `not_available until P3`, and the emitted row has
`status=not_available` with `samples=0`. This is the failing state.

- [ ] **Step 2: Write the failing check**

Create `tests/check_p5_benchmark_cuda.cmake`:

```cmake
# P5 Task 1. The CUDA end-to-end arm must report a measurement on CUDA
# hardware. A P3-era stub in bench/backend_benchmark.cpp returned
# not_available for end-to-end mode unconditionally, which made every GPU
# throughput row in P4 Block D empty and was invisible in the CSV.
execute_process(
    COMMAND "${BENCHMARK}" --mode end-to-end --backend gpu --search grid
            --drones 100 --samples 20 --warmup 5 --repeats 1 --seed 1001
            --csv "${OUTPUT}"
    RESULT_VARIABLE status
    OUTPUT_VARIABLE stdout_text
    ERROR_VARIABLE stderr_text
)
if(NOT status EQUAL 0)
    message(FATAL_ERROR "swarm-benchmark failed: ${status}\n${stderr_text}")
endif()
file(READ "${OUTPUT}" csv_text)
if(csv_text MATCHES "not_available")
    message(FATAL_ERROR "CUDA end-to-end reported not_available:\n${csv_text}")
endif()
if(NOT csv_text MATCHES "end-to-end,gpu,grid,100,")
    message(FATAL_ERROR "no gpu end-to-end row emitted:\n${csv_text}")
endif()
```

Register it in `CMakeLists.txt` beside the existing P3 CUDA checks, guarded so
it runs only where CUDA is enabled:

```cmake
    add_test(
        NAME p5_benchmark_cuda_end_to_end
        COMMAND "${CMAKE_COMMAND}"
            -DBENCHMARK=$<TARGET_FILE:swarm-benchmark>
            -DOUTPUT=${CMAKE_CURRENT_BINARY_DIR}/p5-cuda-end-to-end.csv
            -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/check_p5_benchmark_cuda.cmake"
    )
    set_tests_properties(
        p5_benchmark_cuda_end_to_end PROPERTIES LABELS "p5;benchmark;cuda"
    )
```

- [ ] **Step 3: Run it and confirm it fails**

```bash
cmake --preset windows-cuda && cmake --build --preset windows-cuda
ctest --preset windows-cuda -R p5_benchmark_cuda_end_to_end --output-on-failure
```

Expected: FAIL with `CUDA end-to-end reported not_available`.

- [ ] **Step 4: Delete the stub**

In `bench/backend_benchmark.cpp`, replace the whole `if (options.backend !=
BackendSelection::cpu)` body so that `end-to-end` takes the same path
`backend` mode already takes. The `if (options.mode == Mode::end_to_end)`
branch and its `else` disappear entirely:

```cpp
                if (options.backend != BackendSelection::cpu) {
#ifdef DRONE_HAS_CUDA
                    if (drone::cuda_runtime_available()) {
                        add_measurements(rows, options, count, "gpu", search);
                    } else {
                        std::cerr << "CUDA backend " << search_name(search)
                                  << " N=" << count
                                  << ": not_available (no runtime device)\n";
                        add_unavailable(rows, options, count, search);
                    }
#else
                    std::cerr << "CUDA backend " << search_name(search)
                              << " N=" << count
                              << ": not_available (CPU-only build)\n";
                    add_unavailable(rows, options, count, search);
#endif
                }
```

Then correct the usage string at line 108, which still advertises the removed
restriction:

```cpp
        "  --backend cpu|gpu|all       backend to measure\n"
```

- [ ] **Step 5: Run the check and the full matrices**

```bash
cmake --build --preset windows-cuda
ctest --preset windows-cuda --output-on-failure
ctest --preset dev --output-on-failure
```

Expected: `p5_benchmark_cuda_end_to_end` passes; `windows-cuda` at 281/281
(280 baseline + this check) and `dev` at 245/245. A CPU-only `dev` build must
still compile and pass — the `#else` branch covers it.

- [ ] **Step 6: Commit**

```bash
git add bench/backend_benchmark.cpp tests/check_p5_benchmark_cuda.cmake CMakeLists.txt
git commit -m "fix(p5): let the CUDA end-to-end benchmark ask whether CUDA exists"
```

---

## Task 2: Re-measure end-to-end throughput on both backends

**Files:**
- Create: `docs/evidence/p5-raw/throughput/end-to-end-grid.csv` (+ `.metadata.json`)
- Create: `docs/evidence/p5-raw/throughput/end-to-end-all-pairs.csv` (+ `.metadata.json`)
- Create: `docs/evidence/p5-raw/throughput/raw-manifest.csv`
- Create: `docs/evidence/p5-throughput.md`

**Interfaces:**
- Consumes: the repaired `swarm-benchmark` from Task 1.
- Produces: `docs/evidence/p5-raw/throughput/*.csv` in schema `p1-v1`, the
  source for Task 4's RTF figure and the Results throughput table.

- [ ] **Step 1: Confirm the working tree is clean before measuring**

```bash
git status --short
```

Expected: empty. The P4 Block D benchmark sidecar recorded
`dirty_working_tree = true`, which is a provenance weakness this record must
not repeat. Do not proceed until this is clean.

- [ ] **Step 2: Run the grid sweep**

```bash
./out/build/windows-cuda/Release/swarm-benchmark.exe --mode end-to-end --backend all --search grid --drones 100,500,1000,2000,10000 --samples 200 --warmup 20 --repeats 10 --seed 1001 --csv docs/evidence/p5-raw/throughput/end-to-end-grid.csv --metadata docs/evidence/p5-raw/throughput/end-to-end-grid.csv.metadata.json
```

The parameters are identical to P4 Block D so the CPU arm is directly
comparable; only the GPU arm is new.

- [ ] **Step 3: Run the all-pairs sweep**

```bash
./out/build/windows-cuda/Release/swarm-benchmark.exe --mode end-to-end --backend all --search all-pairs --drones 100,500,1000,2000 --samples 200 --warmup 20 --repeats 10 --seed 1001 --csv docs/evidence/p5-raw/throughput/end-to-end-all-pairs.csv --metadata docs/evidence/p5-raw/throughput/end-to-end-all-pairs.csv.metadata.json
```

N = 10,000 is deliberately absent: all-pairs was not swept there in P4 either,
and its N² work makes the cell uninformative at that size. Record the absence
rather than the excuse.

- [ ] **Step 4: Verify no row is `not_available`**

```bash
grep -c "not_available" docs/evidence/p5-raw/throughput/end-to-end-grid.csv docs/evidence/p5-raw/throughput/end-to-end-all-pairs.csv
```

Expected: `0` for both. **If any row is still `not_available`, stop.** Task 1
did not fix the defect and the cause is something else; do not write a record
around an empty arm a second time.

- [ ] **Step 5: Write the manifest**

```bash
python - <<'PY'
import csv, hashlib
from pathlib import Path
root = Path('docs/evidence/p5-raw/throughput')
rows = []
for path in sorted(root.glob('*.csv')):
    if path.name == 'raw-manifest.csv':
        continue
    data = path.read_bytes()
    with open(path, encoding='utf-8', newline='') as stream:
        count = sum(1 for _ in csv.reader(stream)) - 1
    rows.append({'path': path.name, 'sha256': hashlib.sha256(data).hexdigest().upper(),
                 'bytes': len(data), 'rows': count})
with open(root/'raw-manifest.csv', 'w', encoding='utf-8', newline='\n') as stream:
    writer = csv.DictWriter(stream, fieldnames=('path', 'sha256', 'bytes', 'rows'),
                            quoting=csv.QUOTE_ALL, lineterminator='\n')
    writer.writeheader()
    writer.writerows(rows)
print('\n'.join('{path}  {sha256}  {rows} rows'.format(**r) for r in rows))
PY
```

- [ ] **Step 6: Write `docs/evidence/p5-throughput.md`**

It must contain, at minimum:

- the §6.4 methodology statement verbatim — `steady_clock`, CUDA samples closed
  by `cudaDeviceSynchronize` so every figure is wall time, warmups excluded,
  repeats reconstructing the whole `Simulation`, R-7 interpolated percentiles,
  `n−1` standard deviation, RTF as `(n · 0.02) / (Σxᵢ / 1000)`;
- the hardware manifest reference and the single-machine limitation;
- both source CSVs with their SHA-256, byte and row counts;
- mean ms/step and RTF per backend, search and N, with the repeat count;
- **an explicit statement that this supersedes the empty GPU arm of P4 Block D,
  naming the cause as the removed stub rather than the hardware**;
- **an explicit statement that this does not validate C11's N = 1,250
  threshold.** If a crossover appears, it is reported as a new quantity with
  its own N grid and is never called a validation.

- [ ] **Step 7: Update `docs/paper-claims.md`**

Amend the C11 and C12 rows: C11 gains the note that P5 re-measured the GPU arm
after repairing the stub, and that the legacy threshold remains unvalidated by
it. C12 gains the P5 throughput source in place of "CPU-only". Add a P5 change
log entry. **C16 and C17 stay `Unavailable`.**

- [ ] **Step 8: Commit**

```bash
git add docs/evidence/p5-raw/throughput docs/evidence/p5-throughput.md docs/paper-claims.md
git commit -m "evidence(p5): end-to-end throughput on both backends"
```

---

## Task 3: One command that generates every figure from raw CSVs

The Day 7 checklist requires "one command generates all figures from raw CSVs".
Today that is false: `p4_figures.py` reads aggregates only, and P1/P2/P3
evidence has no figure generator at all.

**Files:**
- Create: `paper/tools/p5_figures.py`
- Create: `paper/tools/test_p5_figures.py`
- Modify: `CMakeLists.txt` (register the test)
- Modify: `.gitignore` (ignore `paper/figures/`)

**Interfaces:**
- Consumes: `p4_figures.read_rows`, `scalability`, `distributions`, `forest`,
  `dilution`, and the `Figure` dataclass — import them, do not re-implement.
- Produces: `build_all(sources, output) -> list[Path]` and a CLI
  `python paper/tools/p5_figures.py --output paper/figures`, plus
  `paper/figures/captions.md`. Task 4 adds figures to its `FIGURES` tuple;
  Task 11 cites the produced filenames.

- [ ] **Step 1: Write the failing test**

Create `paper/tools/test_p5_figures.py`:

```python
"""Hand-derived fixtures; all synthetic artifacts live in a temporary tree."""

import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import p5_figures as figures


class Contract(unittest.TestCase):
    def test_every_figure_declares_a_committed_csv_source(self):
        for spec in figures.FIGURES:
            self.assertTrue(spec.sources, spec.name)
            for source in spec.sources:
                self.assertTrue(source.endswith('.csv'), source)
                self.assertNotIn('assets', source)
                self.assertNotIn('..', source)

    def test_figure_names_are_unique(self):
        names = [spec.name for spec in figures.FIGURES]
        self.assertEqual(len(names), len(set(names)))

    def test_output_format_is_vector(self):
        # MDPI submission takes vector figures; PNG is not acceptable here.
        self.assertEqual(figures.FORMAT, 'pdf')

    def test_every_declared_source_exists_in_the_repository(self):
        root = Path(__file__).resolve().parents[2]
        for spec in figures.FIGURES:
            for source in spec.sources:
                self.assertTrue((root/source).is_file(), source)


if __name__ == '__main__':
    unittest.main()
```

- [ ] **Step 2: Run it and confirm it fails**

```bash
python paper/tools/test_p5_figures.py
```

Expected: FAIL with `ModuleNotFoundError: No module named 'p5_figures'`.

- [ ] **Step 3: Write `paper/tools/p5_figures.py`**

Structure it exactly as `p4_figures.py` does — a `FIGURES` tuple of `Figure`
specs, a `RENDERERS` dispatch dict, pure stdlib reductions, matplotlib imported
lazily inside `build_all`. Differences from `p4_figures.py`:

- `FORMAT = 'pdf'` and every `savefig` call passes `format='pdf'`.
- Sources are repository-relative paths (e.g.
  `docs/evidence/p4-aggregate/block-a/cell-summary.csv`), because this driver
  spans phases rather than living inside one aggregate tree.
- Replace `require_aggregate` with `require_committed_source(path)`, which
  raises `ValueError` unless the path is under `docs/evidence/` and is tracked
  by git. Keep `require_csv_sources` unchanged — C17 still forbids asset
  sources, and no renderer figure exists to tempt it.
- Re-export the five P4 figures by importing their spec objects and renderers
  from `p4_figures`, so the ablation and scalability figures are not
  duplicated.

- [ ] **Step 4: Run the test and the driver**

```bash
python paper/tools/test_p5_figures.py
python paper/tools/p5_figures.py --output paper/figures
ls paper/figures
```

Expected: tests pass; the five P4 figures appear as PDFs alongside
`captions.md`.

- [ ] **Step 5: Register the test and ignore the output directory**

Add to `CMakeLists.txt` beside `p4_figures_tool`:

```cmake
        add_test(
            NAME p5_figures_tool
            COMMAND "${Python3_EXECUTABLE}"
                "${CMAKE_CURRENT_SOURCE_DIR}/paper/tools/test_p5_figures.py"
        )
        set_tests_properties(
            p5_figures_tool PROPERTIES LABELS "p5;experiment;tools"
        )
```

Add to `.gitignore`:

```
# Figures are regenerated from committed CSVs by paper/tools/p5_figures.py.
/paper/figures/
```

- [ ] **Step 6: Commit**

```bash
git add paper/tools/p5_figures.py paper/tools/test_p5_figures.py CMakeLists.txt .gitignore
git commit -m "feat(p5): single figure driver over every phase's committed CSVs"
```

---

## Task 4: The throughput, RTF and telemetry figures

**Files:**
- Modify: `paper/tools/p5_figures.py` (extend `FIGURES` and `RENDERERS`)
- Modify: `paper/tools/test_p5_figures.py`

**Interfaces:**
- Consumes: `docs/evidence/p5-raw/throughput/*.csv` from Task 2;
  `docs/evidence/r10-telemetry-cuda-2000.csv`;
  `docs/evidence/p4-aggregate/block-d/cell-summary.csv`.
- Produces: `f6-throughput.pdf`, `f7-rtf.pdf`, `f8-telemetry.pdf`.

- [ ] **Step 1: Extend the test first**

Add to `paper/tools/test_p5_figures.py`:

```python
    def test_the_three_new_figures_are_declared(self):
        names = {spec.name for spec in figures.FIGURES}
        self.assertIn('f6-throughput', names)
        self.assertIn('f7-rtf', names)
        self.assertIn('f8-telemetry', names)

    def test_throughput_figures_read_the_p5_sweeps_not_block_d(self):
        # P4 Block D's GPU arm is empty; superseded by docs/evidence/p5-raw.
        for name in ('f6-throughput', 'f7-rtf'):
            spec = next(s for s in figures.FIGURES if s.name == name)
            self.assertTrue(any('p5-raw/throughput' in s for s in spec.sources))
            self.assertFalse(any('block-d/benchmark' in s for s in spec.sources))
```

- [ ] **Step 2: Run it and confirm it fails**

```bash
python paper/tools/test_p5_figures.py
```

Expected: FAIL — the three names are absent from `FIGURES`.

- [ ] **Step 3: Add the three figures**

- `f6-throughput`: mean ms/step against N, log-log, one line per
  (backend, search), from both P5 sweeps. Error bars are the across-repeat
  Student-t interval, not the within-run stddev.
- `f7-rtf`: RTF against N, log-x, one line per (backend, search), with a
  horizontal line at RTF = 1. The caption states, in the figure caption file,
  that this is not a validation of C11's N = 1,250 threshold.
- `f8-telemetry`: telemetry on/off cost. Box plots per (backend, N) over the
  ten per-seed wall times from
  `docs/evidence/p4-aggregate/block-d/run-outcomes.csv`, **not** a bar chart of
  the ten means. If per-run wall times are not present in that CSV, source the
  figure from the block index instead and say so in the caption.

- [ ] **Step 4: Run the tests and regenerate**

```bash
python paper/tools/test_p5_figures.py
python paper/tools/p5_figures.py --output paper/figures
```

Expected: tests pass; eight PDFs exist; `captions.md` names a source CSV for
each.

- [ ] **Step 5: Commit**

```bash
git add paper/tools/p5_figures.py paper/tools/test_p5_figures.py
git commit -m "feat(p5): throughput, RTF and telemetry figures"
```

---

## Task 5: The architecture and data-flow figure

The roadmap requires a vector architecture and data-flow figure. It is drawn,
not measured, so it has no CSV source — and it must contain no asset content.

**Files:**
- Create: `paper/figures/architecture.tex` (TikZ, committed — not generated)
- Modify: `.gitignore` (do not ignore this one file)

- [ ] **Step 1: Draw the figure in TikZ**

One standalone TikZ picture showing: `drone-sim` / `drone-view` / `swarm-benchmark`
entry points; `swarm_core` with the CPU and CUDA execution paths side by side;
the neighbour search, controller, integration and collision stages; the
CUDA–OpenGL interop path that packs instances and indirect draw commands
without device-to-host readback (claim C3); and the telemetry and metrics
sinks that produce the `p2-v1` CSVs the campaign consumes.

Draw only boxes, arrows and labels. **No screenshot, no rendered geometry, no
`assets/` content** — C17 forbids it and this figure must not be the exception
that reopens the question.

- [ ] **Step 2: Keep it out of the generated-figures ignore rule**

In `.gitignore`, replace the Task 3 rule with:

```
# Figures are regenerated from committed CSVs by paper/tools/p5_figures.py.
# architecture.tex is hand-drawn and is versioned.
/paper/figures/*
!/paper/figures/architecture.tex
```

- [ ] **Step 3: Verify it compiles standalone**

```bash
cd paper/figures && pdflatex -interaction=nonstopmode architecture.tex
```

Expected: `architecture.pdf` is produced with no error.

- [ ] **Step 4: Commit**

```bash
git add paper/figures/architecture.tex .gitignore
git commit -m "docs(p5): architecture and data-flow figure"
```

---

## Task 6: The data manifest

**Files:**
- Create: `docs/data-manifest.md`

- [ ] **Step 1: Enumerate every committed evidence CSV with its hash**

```bash
python - <<'PY'
import hashlib, subprocess
from pathlib import Path
paths = subprocess.run(['git', 'ls-files', 'docs/evidence/**/*.csv', 'docs/evidence/*.csv'],
                       capture_output=True, text=True, check=True).stdout.split()
for path in sorted(set(paths)):
    data = Path(path).read_bytes()
    print('| `{}` | `{}` | {} |'.format(
        path, hashlib.sha256(data).hexdigest().upper()[:16], len(data)))
PY
```

- [ ] **Step 2: Write the manifest**

`docs/data-manifest.md` must contain:

- one row per committed evidence CSV: path, SHA-256, byte count, and **which
  manuscript table or figure consumes it**;
- the four raw manifests (P4 blocks A–C, P5 throughput) as the indirection for
  the ~490 MB of uncommitted per-run CSVs, with the statement that those are
  deposited with the release;
- a section naming every number that appears in the manuscript but has **no**
  committed CSV behind it. That list should be empty. **If it is not, the
  number comes out of the manuscript** — not the other way round.

- [ ] **Step 3: Commit**

```bash
git add docs/data-manifest.md
git commit -m "docs(p5): data manifest binding every number to a hashed CSV"
```

---

## Task 7: `docs/reproduce.md`

**Files:**
- Create: `docs/reproduce.md`

- [ ] **Step 1: Write it as a runnable sequence**

Sections, each with exact commands copied from the evidence records, not
paraphrased:

1. Prerequisites — the `p0-baseline.md` hardware, CUDA 12.9, the toolchain.
2. Configure and build both presets.
3. Run both test matrices, with the expected counts.
4. Reproduce the P3 parity gate.
5. Reproduce the P4 campaign — with a prominent warning that this is **7.57
   hours** of measurement and that the raw tree is immutable, so it must be run
   into a fresh output root.
6. Reproduce the aggregation, including the combined-campaign invocation with
   all five `--index` arguments.
7. Reproduce every figure with the single Task 3 command.
8. Verify — how to check any artifact against `docs/data-manifest.md`.

- [ ] **Step 2: Execute the document from a clean checkout, end to end**

Follow it literally, in order, on the machine. Every command must run as
written. **Fix the document wherever reality disagrees with it** — this step
is the test, and a reproduce guide that has never been executed is not
evidence.

Exempt from re-execution: step 5's 7.57-hour campaign. Verify its commands
against `docs/evidence/p4-ablation-campaign.md` textually instead, and say in
the document that this was how step 5 was checked.

- [ ] **Step 3: Commit**

```bash
git add docs/reproduce.md
git commit -m "docs(p5): reproduction guide, executed end to end"
```

---

## Task 8: Citation metadata and the Data Availability Statement

`CITATION.cff` is stale. Its abstract still says the CUDA path lacks obstacle
avoidance, formations, missions and collision detection — P3 delivered parity
and P4 ran 1,200 CUDA ablation runs (Block B) through exactly those code paths.

**Files:**
- Modify: `CITATION.cff`
- Create: `docs/data-availability.md`

- [ ] **Step 1: Correct the `CITATION.cff` abstract**

Replace the sentence beginning "The CPU and CUDA paths are currently
separate:" with wording that matches the P3 evidence record. State what parity
was established on and what it rests on — semantic fixtures, not scale cells
(C15's P3 limitation). **Do not add a DOI.** No placeholder, no fake.

- [ ] **Step 2: Verify the CFF still parses**

```bash
python -c "import yaml, pathlib; yaml.safe_load(pathlib.Path('CITATION.cff').read_text(encoding='utf-8')); print('CITATION.cff parses')"
```

- [ ] **Step 3: Write `docs/data-availability.md`**

A draft Data Availability Statement naming: the repository and its commit; the
evidence records; that derived aggregates and manifests are committed while the
~490 MB of raw per-run CSVs are deposited with the release; the SHA-256
indirection through the raw manifests; and the licence under which the data is
released. If no DOI exists yet, say a DOI will be minted at deposit — do not
invent one.

- [ ] **Step 4: Commit**

```bash
git add CITATION.cff docs/data-availability.md
git commit -m "docs(p5): correct the stale citation abstract, draft the DAS"
```

---

## Task 9: The MDPI LaTeX skeleton

**Files:**
- Create: `paper/manuscript/main.tex`, `Definitions/` (MDPI class files),
  `paper/manuscript/references.bib`
- Create: `paper/manuscript/sections/*.tex` (one per manuscript section)
- Create: `paper/manuscript/build.ps1`

- [ ] **Step 1: Lay out the eight sections as empty includes**

`main.tex` uses the MDPI class and `\input`s eight files matching the roadmap's
structure exactly: `introduction`, `related-work`, `architecture`,
`methodology`, `results`, `discussion`, `limitations`, `conclusions`.

- [ ] **Step 2: Write `build.ps1`**

```powershell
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
```

- [ ] **Step 3: Verify the empty skeleton compiles**

```bash
python paper/tools/p5_figures.py --output paper/figures
powershell -NoProfile -ExecutionPolicy Bypass -File paper/manuscript/build.ps1
```

Expected: `main.pdf` is produced. Build the skeleton before writing prose, so
that a later LaTeX failure is never confused with a content problem.

- [ ] **Step 4: Commit**

```bash
git add paper/manuscript
git commit -m "docs(p5): MDPI manuscript skeleton that compiles empty"
```

---

## Task 10: Methods — Architecture and Experimental Methodology

Sections 3 and 4 of the manuscript. Written before Results, because Results may
only report what Methods has defined.

**Files:**
- Modify: `paper/manuscript/sections/architecture.tex`,
  `paper/manuscript/sections/methodology.tex`

- [ ] **Step 1: Write Architecture (section 3)**

Sources: `docs/cuda-parity-architecture.md`, `docs/evidence/p3-cuda-parity.md`,
the Task 5 figure. Describe the reduced-order translational model in the exact
words C6 permits — "a reduced-order translational model with motor lag,
quadratic drag, and a thrust-tilt approximation". **The phrase "6-DoF" must not
appear.**

- [ ] **Step 2: Write Experimental Methodology (section 4)**

Sources: `docs/evidence/p1-measurement-integrity.md`,
`docs/evidence/p2-experiment-infrastructure.md`,
`docs/evidence/p4-ablation-campaign.md` §"Statistical method",
`docs/evidence/p5-throughput.md`.

It must state: the hardware manifest and the single-machine limitation; the
ablation definitions and how each was proved inert on both backends; the seed
policy (1001–1030 stochastic, 1001–1010 for ten repeats, 42 reserved for the
parity gate); both interval definitions by name, and that every P4/P5 table
uses `group_ci95_t`; Welch with the Mann–Whitney cross-check; Wilson and
Newcombe for binomials; **the pre-registered family of exactly 36 comparisons
under Holm–Bonferroni at α = 0.05, registered before measurement**; the failure
taxonomy; and the throughput methodology statement from Task 2.

- [ ] **Step 3: Check every claim against the ledger**

Read `docs/paper-claims.md` top to bottom against the two sections just
written. Every capability sentence must map to an `Available` row. Delete or
rewrite anything that does not.

- [ ] **Step 4: Commit**

```bash
git add paper/manuscript/sections/architecture.tex paper/manuscript/sections/methodology.tex
git commit -m "docs(p5): manuscript architecture and methodology sections"
```

---

## Task 11: Results

**Files:**
- Modify: `paper/manuscript/sections/results.tex`

- [ ] **Step 1: Write the results, framed by what actually varied**

Sources: `docs/evidence/p4-ablation-campaign.md`,
`docs/evidence/p5-throughput.md`, the eight figures, `docs/data-manifest.md`.

Required content, in this order:

1. **Scale and coverage** — 2,100 runs, 90 cells, zero failures, zero
   exclusions; repeats attempted and included per block.
2. **Backend agreement** (figure `f1`) — CPU and CUDA intervals overlap in
   every cell of every outcome. State this as agreement of outcome
   distributions, **not** numerical identity.
3. **The confirmatory family** (figure `f4`) — 15 of 36 cleared Holm. Report
   the table of 15 with differences, intervals and ranks. State plainly that
   **every significant result is on S2b or S5, and no S6 separation-floor
   comparison cleared**, naming the two that came closest.
4. **Direction matters** — `apf-no-lookahead` reduces contacts while increasing
   path length; `apf-naive` reverses sign between patrol and survey. Do not
   summarise ablation as "degradation".
5. **The density contrast** (figure `f3`) — P-3 falsified; sparse effects are
   non-zero and close to dense values.
6. **Dilution** (figure `f5`) — P-1 not supported; obstacle-term effects grow
   with N.
7. **Throughput** (figures `f6`, `f7`) — from Task 2, both backends.
8. **Telemetry cost** (figure `f8`).
9. **Renderer results as tables** — C3, C7, C8 numbers from
   `docs/evidence/r11-acceptance.md` and `r10-telemetry-cuda-2000.csv`, with
   their source CSVs named. **No figure**, per the C17 decision.

- [ ] **Step 2: State the mission-success constraint explicitly**

Add a short subsection recording that S1 and S4 were constant across all 2,100
runs because the completion gate is all-or-nothing, and that **the manuscript
therefore makes no mission-success claim**. This belongs in Results, where a
reader will look for it, not only in Limitations.

- [ ] **Step 3: Verify every number against the manifest**

For each numeral in `results.tex`, find its row in `docs/data-manifest.md`.
Any number without one is removed. Record the count checked.

- [ ] **Step 4: Commit**

```bash
git add paper/manuscript/sections/results.tex
git commit -m "docs(p5): manuscript results section"
```

---

## Task 12: Discussion, Limitations and Threats to Validity

**Files:**
- Modify: `paper/manuscript/sections/discussion.tex`,
  `paper/manuscript/sections/limitations.tex`

- [ ] **Step 1: Write Limitations from the thirteen already recorded**

`docs/evidence/p4-ablation-campaign.md` §Limitations carries eight from the
design record plus five added by measurement. Carry all thirteen, unabridged,
and add the P5-specific ones: no rendered figure exists because asset
provenance is uncleared (C17); the throughput re-measurement supersedes an
earlier empty arm and is still single-machine.

- [ ] **Step 2: Write Discussion**

Interpret, do not re-report. The three findings worth arguing: the density axis
did not decouple the swarm (P-3); obstacle-term effects grow rather than dilute
(P-1), with the mechanism uncheckable under the `p2-v1` schema; and the
completion gate is a scale defect rather than a controller result. Say what
each would take to resolve.

- [ ] **Step 3: Verify no `Unavailable` claim leaked in**

```bash
grep -niE "6-dof|six degree|multi-algorithm|baseline algorithm|crossover|yaw telemetry|sensor noise" paper/manuscript/sections/*.tex
```

Expected: no hit that asserts the capability. A hit inside an explicit
limitation sentence is correct and stays.

- [ ] **Step 4: Commit**

```bash
git add paper/manuscript/sections/discussion.tex paper/manuscript/sections/limitations.tex
git commit -m "docs(p5): manuscript discussion and limitations"
```

---

## Task 13: Introduction, Related Work and Conclusions

Written after Results, so that the contributions claimed are the ones actually
delivered.

**Files:**
- Modify: `paper/manuscript/sections/introduction.tex`,
  `related-work.tex`, `conclusions.tex`
- Modify: `paper/manuscript/references.bib`

- [ ] **Step 1: Write Related Work**

Cover the seminal APF and large-scale swarm-simulation methods and the current
direct comparators completely. **Do not use a citation quota.** Every entry
goes in `references.bib` with a DOI where one exists.

- [ ] **Step 2: Write Introduction and Contributions**

The contribution list must be checkable against the evidence records. Since C16
is `Unavailable`, the contribution is a **CPU/CUDA-parity simulation
infrastructure with a pre-registered ablation campaign of one APF family** — not
a control-algorithm comparison.

- [ ] **Step 3: Write Conclusions**

No claim that is not in Results. No future work presented as achieved.

- [ ] **Step 4: Build and commit**

```bash
powershell -NoProfile -ExecutionPolicy Bypass -File paper/manuscript/build.ps1
git add paper/manuscript
git commit -m "docs(p5): manuscript introduction, related work and conclusions"
```

---

## Task 14: The conference abstract

**Files:**
- Create: `docs/abstract.md`

- [ ] **Step 1: Write it, 150–300 words**

It must match completed results only. No mission-success claim, no crossover,
no multi-algorithm framing.

- [ ] **Step 2: Verify the word count mechanically**

```bash
python -c "import pathlib,re; text=pathlib.Path('docs/abstract.md').read_text(encoding='utf-8'); words=len(re.findall(r'\b[\w-]+\b', text)); print(words); assert 150 <= words <= 300, 'out of range: %d' % words"
```

Expected: a number between 150 and 300, and no assertion error.

- [ ] **Step 3: Commit**

```bash
git add docs/abstract.md
git commit -m "docs(p5): conference abstract"
```

---

## Task 15: Release candidate verification and the tag

**Do not start until Tasks 1–14 are complete and committed.**

**Files:**
- Create: `docs/evidence/p5-release.md`

- [ ] **Step 1: Run the full Day 7 acceptance checklist**

```bash
ctest --preset dev --output-on-failure
ctest --preset windows-cuda --output-on-failure
powershell -NoProfile -ExecutionPolicy Bypass -File scripts/p3_acceptance.ps1 -Preset windows-cuda -OutputRoot docs/evidence/p3-raw
python paper/tools/p5_figures.py --output paper/figures
powershell -NoProfile -ExecutionPolicy Bypass -File paper/manuscript/build.ps1
git status --short
```

Expected: `dev` at or above 245, `windows-cuda` at or above 281, the P3 gate
green on its pinned cells, eight figures regenerated, `main.pdf` built, and a
clean working tree.

- [ ] **Step 2: Record the checklist in `docs/evidence/p5-release.md`**

One row per Day 7 checklist item, each with the command that discharged it and
its observed result. **An item that cannot be discharged is recorded as not
discharged**, with the reason. Do not mark an item complete because it is
nearly complete.

- [ ] **Step 3: Confirm licensing and asset details with the user**

The Day 7 checklist requires user confirmation of licensing, copyright and
asset details. **This is a checkpoint, not a task to self-approve.** Present
the state — Apache-2.0 for source, the `NOTICE` scope, C17 still `Unavailable`
with eleven uncleared assets, and no DOI in the CFF — and wait.

- [ ] **Step 4: Commit the release record**

```bash
git add docs/evidence/p5-release.md
git commit -m "evidence(p5): Day 7 acceptance record"
```

- [ ] **Step 5: Create the tag, only now**

```bash
git tag -a paper-v1.0.0 -m "Paper release candidate: MDPI Drones 2026 submission"
```

**Only if Step 1 was fully green and Step 3 was confirmed by the user.** If any
checklist item is not discharged, stop and report — the roadmap forbids tagging
before full verification.

- [ ] **Step 6: Zenodo deposit**

The deposit must reference the same commit and the same data manifest. Mint the
DOI at deposit and only then write it into `CITATION.cff`, as a final commit.
**Never leave a placeholder DOI.**

---

## Self-review against the spec

Checked after writing, against the roadmap §P5 and the Day 7 checklist.

| Spec requirement | Task |
|---|---|
| 150–300-word conference abstract | 14 |
| Complete English manuscript draft | 9–13 |
| Vector architecture and data-flow figure | 5 |
| Scalability figure | 3 (P4 `f1`) |
| RTF figure | 2, 4 |
| Ablation figures | 3 (P4 `f2`, `f4`, `f5`) |
| Zero-copy figure | **Not produced** — C3's 2,100-frame capture has numbers in `docs/cpp-port-notes.md` but no committed CSV, and the "every figure lists its source CSV" rule forbids a figure without one. Reported as a table in Task 11 §9 instead. |
| Telemetry figure | 4 (`f8`) |
| `LICENSE`, `CITATION.cff`, asset-license inventory | 8 (LICENSE and the inventory already exist) |
| Draft Data Availability Statement | 8 |
| `docs/reproduce.md` and a data manifest | 6, 7 |
| Code/data release candidate | 15 |
| One command generates all figures from raw CSVs | 3 |
| Every manuscript number in the evidence manifest | 6, 11 Step 3 |
| Tag only after full Day 7 verification | 15 |

Two spec items are deliberately not satisfied, both recorded above rather than
quietly dropped: the **zero-copy figure** (no committed CSV) and any
**rendered-asset figure** (C17 decision). Both are reported as tables.

One roadmap requirement is discharged outside this plan: the **grid/all-pairs
outcome-equivalence check** of design record §5.3 was never performed in P4 and
is not added here — P5 adds no mission runs. It stays in Limitations as an
untested claim, per P4 limitation 13.

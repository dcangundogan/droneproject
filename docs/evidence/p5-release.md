# P5 Day 7 release verification

Status: **verification run; release candidate NOT tagged.** This record
executes Task 15 Steps 1, 2 and 4 of the P5 implementation plan
(`.superpowers/sdd/p5-implementation-plan/task-15-brief.md`) against the Day
7 acceptance checklist in
`docs/superpowers/plans/2026-08-21-mdpi-drones-2026-roadmap.md`. Step 3
(licensing/copyright/asset confirmation) is a human checkpoint and is
recorded below as **not discharged**, pending the user's decision. Steps 5
(tag) and 6 (Zenodo deposit) are explicitly out of scope for this record and
were not performed.

- **Date:** 2026-09-02
- **Commit verified:** `0f043faa8ea3c05e3df5befc1cc40a880d8031b2` (`0f043fa`)
- **Branch:** `p5-publication`
- **Hardware/toolchain:** unchanged from `docs/evidence/p0-baseline.md` and
  `docs/evidence/p3-cuda-parity.md` — Windows 11 Pro 10.0.26200, AMD Ryzen 7
  7840HS, 31.3 GiB, NVIDIA GeForce RTX 4070 Laptop GPU, CUDA 12.9
  (`nvcc` V12.9.86), MSVC 19.44.35219.0, `windows-cuda`/`dev` CMake presets.

## Branch state relative to `main`

`git merge-base main HEAD` → `96c911f544d171399f8daad91b0f2d3732872228`
(the tip of `origin/main`). `git log --oneline main..HEAD | wc -l` → **35**
commits. The branch is **35 commits ahead of `main` and has not been merged**;
`main` still points at `96c911f` ("Merge branch 'p4-ablation-campaign'"). No
tag exists on this branch or anywhere in the repository as of this record.

## Step 1 — full checklist commands, run in order, this session

All six commands were run to completion on this machine, via the PowerShell
tool (the Bash tool's ctest children do not inherit the DLL search path the
native Catch2 binaries need, which the task brief identifies as a spurious
failure mode, not exercised here). `dev` and `windows-cuda` were freshly
rebuilt (`cmake --build --preset <preset>`) immediately before their `ctest`
runs so results reflect commit `0f043fa`, not a stale binary.

| # | Command | Observed result |
|---|---|---|
| 1 | `ctest --preset dev --output-on-failure` | **246/246 tests passed**, 0 failed. `Total Test time (real) = 123.30 sec`. Matches the expected baseline exactly. |
| 2 | `ctest --preset windows-cuda --output-on-failure` | **283/283 tests passed**, 0 failed. `Total Test time (real) = 37.19 sec`. Matches the expected baseline exactly. |
| 3 | `powershell -NoProfile -ExecutionPolicy Bypass -File scripts/p3_acceptance.ps1 -Preset windows-cuda -OutputRoot docs/evidence/p3-raw` | Rebuilt `windows-cuda`; ran the 27 pre-measurement P3/allocation tests (100% passed). `P3 ACCEPTANCE: reusing measured N=25 cell`, `P3 ACCEPTANCE: reusing measured N=100 cell` (both cells' `parity.csv` SHA-256 still matched the hashes pinned in `docs/evidence/p3-divergence-forecast.md.sources.sha256`, so the existing raw evidence was reused rather than overwritten, per the gate's immutability rule). Forecast: `NOT ESTIMABLE for all 4 projections; no checkpoint had a measured divergence in both cells` (expected — matches `docs/evidence/p3-cuda-parity.md`'s recorded forecast outcome). `P3 ACCEPTANCE: small cells and forecast are green`; `P3 ACCEPTANCE: stopping before the large cells; pass -ContinueLarge to run them`. Exit code 0. |
| 4 | `python paper/tools/p5_figures.py --output paper/figures` | Exit code 0, no stdout. Regenerated all eight figures plus `captions.md` in `paper/figures/` with fresh timestamps (`f1-scalability.pdf` … `f8-telemetry.pdf`, `captions.md`); `architecture.tex`/`architecture.pdf` are the separate hand-authored TikZ figure and are correctly untouched by this driver. |
| 5 | `powershell -NoProfile -ExecutionPolicy Bypass -File paper/manuscript/build.ps1` | Exit code 0. Three `pdflatex` passes plus `bibtex` all completed without the script's own `throw` firing. `main.pdf` (42 pages, 727,439 bytes) was written fresh (`Output written on main.pdf (42 pages, 727439 bytes).`). The log contains only cosmetic LaTeX diagnostics — overfull/underfull `\hbox` warnings from long inline code identifiers, two `hyperref` "Token not allowed in a PDF string" warnings from a math-mode section title, and a repeated MiKTeX "unsupported version of Windows" notice — none of which set a nonzero exit code or triggered the script's failure checks. |
| 6 | `git status --short` | **Empty output** — clean working tree. (`git status --short --ignored` separately confirms the only non-clean entries are gitignored raw-evidence/build/tooling directories: `docs/evidence/p4-raw/**`, `out/`, `.idea/`, `.claude/`, `.codex/`, `.superpowers/`, `cmake-build-debug/` — none of them tracked or staged.) |

**No number differs from the expected baselines** (`dev` 246/246,
`windows-cuda` 283/283, P3 gate green on N=25/N=100 with the pinned
`NOT ESTIMABLE` forecast, eight figures + `captions.md`, `main.pdf` built,
clean tree). No regression was found.

## Step 2 — Day 7 acceptance checklist, one row per item

| Checklist item | Command | Observed result | Discharged? |
|---|---|---|---|
| Developer test matrix passes | `ctest --preset dev --output-on-failure` | 246/246 passed | **Yes** |
| Windows CUDA test matrix passes | `ctest --preset windows-cuda --output-on-failure` | 283/283 passed | **Yes** |
| Relevant R11 acceptance passes again; renderer results are unchanged | `ctest --preset windows-cuda` (includes the `[r11]` cases in `tests/test_view_options.cpp` and `tests/test_visual_quality.cpp`) | The functional R11 cases passed as part of the 283/283 windows-cuda run. **Partial**: this session did not re-run `scripts/r11_acceptance.ps1`'s profiled 10-trial performance capture — that script is not one of the six commands Task 15 Step 1 specifies, and re-running it was out of scope here. The renderer-unchanged claim therefore rests on the ctest-level functional pass today plus the previously-recorded performance numbers in `docs/evidence/r11-acceptance.md` (frame p99 1.0175 ms, 13.48% over the R10 baseline, dated 2026-08-19), not on a fresh performance capture in this session. | **Functionally yes; performance re-capture not attempted, recorded honestly rather than assumed** |
| CPU-only benchmark runs | `ctest -R p1_benchmark_cpu_backend_smoke` (part of both full ctest runs, test #245/dev and #282/cuda) | Passed in both runs | **Yes** |
| End-to-end benchmark and RTF results exist | `ctest -R p5_benchmark_cuda_end_to_end`, `p5_benchmark_cuda_end_to_end_speedup` (part of the windows-cuda run, #268-269) | Both passed; results recorded in `docs/evidence/p5-throughput.md` | **Yes** |
| Batch runner reproduces an identical seed | `ctest -R p2_batch_runner` (dev #244, cuda #281) | Passed in both runs; `docs/evidence/p2-experiment-infrastructure.md` records two independent seed-42 runs producing byte-identical CSVs | **Yes** |
| CUDA parity GO/NO-GO decision is recorded with evidence | `scripts/p3_acceptance.ps1 -Preset windows-cuda -OutputRoot docs/evidence/p3-raw` (this session) | **GO**, recorded in `docs/evidence/p3-cuda-parity.md`. Today's run reused the pinned N=25/N=100 raw evidence (hash match) and reconfirmed the `NOT ESTIMABLE` forecast and green pre-measurement tests; it did not re-run the N=2,000/N=10,000 large cells (`-ContinueLarge` was correctly not passed, matching the brief). Those large cells' evidence (`docs/evidence/p3-raw/n-2000`, `n-10000`) was produced in an earlier P3/P4 session and is unchanged by this run. | **Yes** |
| One command generates all figures from raw CSVs | `python paper/tools/p5_figures.py --output paper/figures` | Regenerated all 8 figures + `captions.md` in one invocation | **Yes** |
| Every manuscript number appears in the evidence manifest | `docs/data-manifest.md` (Task 6 deliverable; not re-run, inspected) | The manifest hashes all 73 committed evidence CSVs and 8 raw-manifest indirection files, and explicitly documents its own 2 exceptions (§5.1, §5.2): claim C3's zero-copy figures and R6's post-change measurement are sourced from gitignored `out/*-profile.csv` files with no committed CSV. Verified directly in the manuscript sources: neither exception's specific millisecond figures (`0.342`, `2.397`, `0.9869`, `+3.76%`) appear anywhere in `paper/manuscript/sections/*.tex` — `grep` for those figures across the manuscript sections returns nothing; C3 and R6 are instead discussed only as pass/fail test evidence and disclosed as an explicit limitation (`paper/manuscript/sections/limitations.tex`, `introduction.tex`). | **Yes, with 2 disclosed exceptions that were kept out of the manuscript's prose rather than silently included** |
| Conference abstract is 150-300 words and matches completed results | word count of `docs/abstract.md` body | **268 words**, inside the 150-300 range | **Yes** |
| Methods, Results, Discussion, and Limitations are complete in the manuscript draft | `paper/manuscript/build.ps1` (this session) | All four sections (`methodology.tex`, `results.tex`, `discussion.tex`, `limitations.tex`) are present, committed, and compiled without error into the 42-page `main.pdf` built in Step 1 | **Yes** |
| Licensing, copyright, and asset details are confirmed by the user | none — this is Step 3, a human checkpoint | Not run. State to present to the user, verified in this session against `docs/asset-licenses.md`, `docs/data-availability.md`, `CITATION.cff`, and `docs/paper-claims.md`: source code is Apache-2.0 (`LICENSE`, restated in `CITATION.cff`); `NOTICE` narrows that grant for `assets/` (unestablished upstream licensing) and `third_party/`/CPM-fetched dependencies (each keeping its own upstream license); whether the Apache-2.0 grant also covers the deposited **measurement data** is, per `docs/data-availability.md`'s own words, "an interpretation, not an explicit grant" of `NOTICE`, and is explicitly flagged there as "pending confirmation as part of the Task 15 licensing checkpoint before deposit"; all nine binary assets under `assets/` remain `REPLACE` or `DO-NOT-USE-IN-PAPER` in `docs/asset-licenses.md` (claim C17 in `docs/paper-claims.md` is `Unavailable`), so no manuscript figure may contain rendered `assets/` content; `CITATION.cff` carries no `doi:` field, and none should be invented before Zenodo mints one. | **No — not discharged. Requires the user's decision (Step 3); not self-approved.** |
| The working tree contains only intentional release changes | `git status --short` | Empty (clean) before this record was written; the only change this task introduces is the new `docs/evidence/p5-release.md` file itself, added and committed in Step 4 | **Yes** |
| The release commit is verified before creating the tag | N/A — no tag is created by this record | Step 5 (tag creation) is explicitly withheld per the Task 15 instructions: tagging requires Step 1 fully green (true here) **and** Step 3 confirmed by the user (not yet true). The roadmap forbids tagging before full Day 7 verification, and that includes the licensing checkpoint. | **Not reached — by design, not by failure** |

## Items recorded as NOT discharged

1. **Licensing, copyright, and asset details are confirmed by the user** —
   pending the user's decision on the open question in
   `docs/data-availability.md` (whether Apache-2.0/`NOTICE` covers the
   deposited measurement data, an interpretation rather than an explicit
   grant), the nine `REPLACE`/`DO-NOT-USE-IN-PAPER` assets in
   `docs/asset-licenses.md`, and the absent DOI in `CITATION.cff`. This is a
   human checkpoint (Task 15 Step 3) and was deliberately not self-approved.
2. **The release commit is verified before creating the tag** — not reached,
   because Step 5 (tag creation) was withheld per instructions: the roadmap
   requires both a fully green Step 1 (true here) and user confirmation of
   Step 3 (not yet given) before a tag may be created. No tag exists.

Two further gaps are pre-existing and carried forward from earlier P5 tasks,
not newly found here, but are restated for completeness since they bear on
release readiness:

3. **The MDPI template is not vendored.** `paper/manuscript/main.tex` builds
   on the `article` class as an explicitly marked stand-in for `mdpi.cls`,
   which is not installable via MiKTeX's package manager and was not found
   locally (`kpsewhich mdpi.cls` returns nothing). The manuscript is not
   submission-ready until the official MDPI Drones LaTeX class is obtained
   from `https://www.mdpi.com/authors/latex` and swapped in — see the
   comment block at the top of `paper/manuscript/main.tex`.
4. **Three bibliography entries need a pre-submission verification pass**
   before submission: `ames2019control`, `koren1991potential`, and
   `vandenberg2011orca` (page ranges), plus `makoviychuk2021isaac`'s author
   list — see the note at the top of
   `paper/manuscript/sections/related-work.tex`.
5. **Two measurements are not reproducible from committed data** (restated
   from the Step 2 table above, per `docs/data-manifest.md` §5): claim C3's
   zero-copy rendering figures and `docs/evidence/r6-acceptance.md`'s
   post-change measurement are sourced only from gitignored
   `out/*-profile.csv` files. Both are correctly kept out of the
   manuscript's quantitative prose (verified above) and disclosed as
   limitations instead, so this gap does not currently corrupt any
   manuscript claim — but it means those two source CSVs cannot be handed
   to a third party for independent verification.

## What this record does not do

Per the Task 15 brief's explicit authorization boundary: this record
performs Steps 1, 2, and 4 only. Step 3 (licensing checkpoint) is presented
above for the user's decision and is not self-approved. Step 5 (`git tag -a
paper-v1.0.0 ...`) was **not executed** — no tag was created by this
session, on this branch or any other. Step 6 (Zenodo deposit) was **not
executed** — no external publication or DOI-minting action was taken.

# Data Availability Statement (draft)

**Status: draft.** This document is written for inclusion in the manuscript
produced by the P5 publication package (Tasks 9-13), which now exists under
`paper/manuscript/`. It describes what exists in the repository today and is
updated if that changes before submission.

## Repository and commit

The source code, build configuration, scripts, tests, documentation, and the
committed subset of the experimental evidence described below are available
in the Git repository at:

```
https://github.com/dcangundogan/droneproject
```

This statement was drafted against commit `e2c1eeb` on branch
`p5-publication`. The archived release accompanying the manuscript will pin
the exact commit (and, once minted, the DOI — see "Persistent identifier"
below) in its own metadata; this document does not assert that `e2c1eeb` is
that final commit.

## What is committed versus what is deposited with the release

Not all experimental data lives in Git. The project separates two tiers,
recorded precisely in `docs/data-manifest.md` (Task 6 of this plan):

- **Committed to the repository:** derived aggregates, per-run indexes,
  metadata sidecars, logs, figures, and 73 evidence CSVs that are small
  enough to version directly. `docs/data-manifest.md` hashes every one of
  these 73 CSVs individually (SHA-256, byte count, row count) and totals
  them at 4,198,073 bytes (~4.10 MiB), out of 4,280 tracked files under
  `docs/evidence/`.
- **Deposited with the release, not committed:** the raw per-run
  `metrics.csv` files written by the P4 ablation campaign (Blocks A-D and
  the two calibration blocks, Block 0 and Block 0b) and by the P5
  throughput sweep. These total **2,024 files and 441,851,755 bytes
  (~442 MB)**, per the sums in `docs/data-manifest.md` §4. They are not
  in Git history; they will accompany the archival release (e.g. as a
  Zenodo upload or GitHub release asset) rather than being committed,
  matching the P4 design record's §8.1 decision to keep the raw per-run
  bulk out of version control.

Both figures above are taken directly from `docs/data-manifest.md`, which
computed them by hashing the working tree rather than estimating; this
document does not recompute or restate them independently, and if a later
reader finds them to disagree with a fresh count, `docs/data-manifest.md` is
the document of record to reconcile against, not this one.

## Evidence records

The experimental record is organized as a set of Markdown documents under
`docs/evidence/`, each pairing a decision or measurement with the raw and
aggregate data behind it:

- `docs/evidence/p0-baseline.md` - hardware and toolchain manifest common to
  every later measurement.
- `docs/evidence/p1-measurement-integrity.md` - benchmark and RTF
  measurement methodology.
- `docs/evidence/p2-experiment-infrastructure.md` - the six-cell
  runner/aggregation smoke test.
- `docs/evidence/p3-cuda-parity.md` - the CPU/CUDA parity acceptance
  campaign (claim C5), including the crash-parity limitation carried
  forward below.
- `docs/evidence/p4-ablation-campaign.md` - the 2,100-run P4 ablation and
  experiment campaign (Blocks E, 0, 0b, A, B, C, D).
- `docs/evidence/r6-acceptance.md` through `docs/evidence/r11-acceptance.md`
  - the renderer acceptance chain (claims C4, C7, C8).
- `docs/evidence/p5-throughput.md` - the P5 both-backend end-to-end
  throughput sweep.
- `docs/paper-claims.md` - the claims ledger tying every quantitative or
  capability statement to its supporting evidence and status.
- `docs/data-manifest.md` - the authoritative hash-and-byte-count trace
  for every committed evidence CSV and every raw-manifest indirection file
  (Task 6 of this plan; the source for the figures quoted above).

## Verifying the deposited raw data: the SHA-256 indirection

Because the ~442 MB of raw per-run CSVs are not committed, the repository
does not simply assert their contents; it fixes them by hash before they
ever leave disk. For each raw evidence tree, a committed `raw-manifest.csv`
lists every uncommitted file that tree produced, together with that file's
SHA-256, byte count, and row count:

| Manifest | Files listed | Bytes referenced (uncommitted) |
|---|---:|---:|
| `docs/evidence/p4-raw/block-0/raw-manifest.csv` | 12 | 2,729,423 |
| `docs/evidence/p4-raw/block-0b/raw-manifest.csv` | 10 | 2,291,512 |
| `docs/evidence/p4-raw/block-a/raw-manifest.csv` | 100 | 22,909,339 |
| `docs/evidence/p4-raw/block-b/raw-manifest.csv` | 1,200 | 274,542,541 |
| `docs/evidence/p4-raw/block-c/raw-manifest.csv` | 600 | 137,254,377 |
| `docs/evidence/p4-raw/block-d/telemetry-on/raw-manifest.csv` | 100 | 2,092,252 |
| `docs/evidence/p4-raw/block-d/telemetry-off/raw-manifest.csv` | 0 | 0 |
| `docs/evidence/p5-raw/throughput/raw-manifest.csv` | 2 | 32,311 |
| **Total** | **2,024** | **441,851,755 (~442 MB)** |

(The telemetry-off manifest correctly lists zero files: with telemetry
disabled the simulator writes no `metrics.csv` at all, so those 100 runs are
evidenced only by their `stderr.log` and index row, not by a hashed CSV. The
P5 throughput manifest's two listed files are, unusually, already committed
directly — see `docs/data-manifest.md` §4 for that distinction.)

The manifest files themselves are committed and hashed in
`docs/data-manifest.md` §3-4, so the chain of trust does not depend on
trusting the release upload: a verifier can (1) confirm each
`raw-manifest.csv` in the repository matches its recorded hash, then (2)
once the deposited release files are in hand, hash each raw `metrics.csv`
against the row the manifest lists for it. Nothing needed for step (1) sits
outside the Git repository.

## Known gaps: measurements that are not currently reproducible from the deposited data

Two specific published numbers are sourced from files that exist only as
local, gitignored build output (`out/*-profile.csv`, excluded by `/out/` in
`.gitignore`) and are not committed to the repository or included in the
raw-manifest indirection described above. `docs/data-manifest.md` §5
records both; they are restated here because a Data Availability Statement
that omitted them would misrepresent what a reader can actually verify:

1. **Claim C3's zero-copy rendering figures** (CUDA-GL pack CPU p99
   `0.342` ms, total frame CPU + present p99 `2.397` ms, and the other
   numbers from the Phase R3 checkpoint in `docs/cpp-port-notes.md`) are
   sourced from `out/r3-profile.csv`, which has never been tracked by Git.
   **These specific figures are not reproducible from the deposited data.**
   The underlying capability (live CUDA-OpenGL rendering at 10,000 agents
   without device-to-host state readback) remains supported by committed
   test evidence independent of this CSV.
2. **`docs/evidence/r6-acceptance.md`'s post-change measurement**
   (frame CPU p99 `0.9869` ms and the derived `+3.76%` change against the
   pre-R6 baseline) is sourced from `out/r6-profile.csv`, under the same
   gitignored `/out/` tree. **This specific figure is also not reproducible
   from the deposited data.** The pre-R6 baseline row it is compared
   against, by contrast, is backed by the committed
   `docs/evidence/r6-baseline-cuda-2000.csv` and is reproducible.

No other evidence citation in the repository shares this gap; `docs/data-
manifest.md` §5.3 checked the remaining `out/`-path citations across
`docs/cpp-port-notes.md` and `docs/evidence/*.md` and found them either
self-disclaimed as non-evidentiary smoke output or not currently cited by
any claim or figure.

## Licence

The repository is released under the Apache License, Version 2.0 (see
`LICENSE`), as also stated in `CITATION.cff`. `NOTICE` narrows that grant
for two specific trees only: binary assets under `assets/` (imported from a
retired browser viewer with unestablished upstream licensing, explicitly
not cleared for publication) and third-party dependencies vendored under
`third_party/` or fetched via CPM, each of which keeps its own upstream
licence. Neither carve-out applies to the experimental evidence described
in this statement: the committed evidence documents and CSVs under
`docs/evidence/`, the committed derived aggregates, and the raw per-run
data to be deposited with the release are all data and documentation
authored in this repository, and fall under the Apache-2.0 grant along with
the rest of the source and documentation tree. **This reading is an
interpretation, not an explicit grant** — measurement data is not verbatim
"documentation" in the sense `NOTICE` most naturally means, and the point
is pending confirmation as part of the Task 15 licensing checkpoint before
deposit.

## Persistent identifier

No DOI has been minted for this repository or its data as of this draft.
`CITATION.cff` accordingly carries no DOI field, and none is invented here.
A DOI is expected to be minted at deposit (e.g. via a Zenodo-GitHub
release integration) and will be added to `CITATION.cff` and this statement
at that time.

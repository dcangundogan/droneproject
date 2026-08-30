# P3 CPU/CUDA parity acceptance — GO

Date: 2026-08-30
Branch: `p3-cuda-parity`
Decision: **GO**
Spec: `docs/cuda-parity-architecture.md` (bounds and guards fixed before any
parity result was observed; one authorised post-hoc amendment, recorded below)

Every numeric limit in this record was committed before the measurements were
taken. No tolerance, guard margin, scenario, or seed was changed at any point
in response to a result.

## Hardware and toolchain

The manifest in `docs/evidence/p0-baseline.md` applies unchanged: Windows 11
Pro 10.0.26200, AMD Ryzen 7 7840HS, 31.3 GiB, NVIDIA GeForce RTX 4070 Laptop
GPU (8188 MiB, driver 610.74), CUDA 12.9 (`nvcc` V12.9.86). All P3 numbers come
from this one machine, so hardware generalizability remains a stated
limitation.

| Item | Value |
|---|---|
| Preset | `windows-cuda`, Release |
| Compiler | MSVC 19.44.35219.0 |
| CPU reference FP flags | `/fp:strict` (on `p3_parity_core` only) |
| CUDA kernel FP flags | `--fmad=false --prec-div=true --prec-sqrt=true` |
| Seed | 42 |
| Scenario | `patrol`, two spherical obstacles |

`/fp:strict` is applied to a dedicated `p3_parity_core` target. The production
`swarm_core` objects that P1 measured keep their original flags, so
`out/p1-cpu-end-to-end-release.csv` remains reproducible from its recorded
command line.

## Commands

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\p3_acceptance.ps1 `
    -Preset windows-cuda -OutputRoot docs\evidence\p3-raw
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\p3_acceptance.ps1 `
    -Preset windows-cuda -OutputRoot docs\evidence\p3-raw -ContinueLarge
```

The gate builds `windows-cuda`, runs the targeted P3 semantic, parity-gate,
end-to-end and allocation tests, then runs the cells smallest first. It refuses
to overwrite existing raw evidence, and reuses a small cell only when its
SHA-256 still matches the hash the forecast was pinned to.

## Raw evidence

Immutable. Each cell carries a `p3-parity-v1` CSV and a
`p3-parity-metadata-v1` manifest recording the exact command, commit, git
status, toolchain, and both sides' floating-point flags.

| Cell | Path | SHA-256 of `parity.csv` |
|---|---|---|
| N=25, H=60 s | `docs/evidence/p3-raw/n-25/` | `95852fa2d4cdaa6eda05689ef9570bb61213f71acc6d43cdbee5ae65a07ad46b` |
| N=100, H=60 s | `docs/evidence/p3-raw/n-100/` | `92c0a57bf807dc0af88560115aea1281f15b18ca75b12a80dc26eabcc764ba6f` |
| N=2,000, H=10 s | `docs/evidence/p3-raw/n-2000/` | `614a90308c3cd89acf2a7028bbee9069d2aa75ca5d5d7b5f625a20ace1be7611` |
| N=10,000, H=2 s | `docs/evidence/p3-raw/n-10000/` | `989d0e0bdf2ecc52c2fd636a19a71a09f9f39cc64ab027c0d75cf9c6d99b87fe` |

No cell failed, and none was skipped. Every cell is `outcome=pass` with zero
discrete mismatches and no guard band entered at any checkpoint.

## Measured against the precommitted gates

`B_rms(H) = min(0.050, 0.001 + 0.0008 H)`, `B_inf(H) = min(0.050, 2 B_rms(H))`.
Ratio is measured divided by bound.

### N=25, H=60 s

Bit-identical to the strict CPU reference at every checkpoint: RMS and maximum
error are exactly `0` at H = 0.02, 0.10, 1, 2, 5, 10, 30 and 60 s, so every
ratio is 0.

### N=100, H=60 s

| H (s) | RMS | B_rms | ratio | max | B_inf | ratio |
|---:|---:|---:|---:|---:|---:|---:|
| 0.02 | 0 | 0.001016 | 0 | 0 | 0.002032 | 0 |
| 0.10 | 0 | 0.00108 | 0 | 0 | 0.00216 | 0 |
| 1 | 5.96046e-09 | 0.0018 | 3.3e-06 | 5.96046e-08 | 0.0036 | 1.7e-05 |
| 2 | 1.19224e-08 | 0.0026 | 4.6e-06 | 1.19209e-07 | 0.0052 | 2.3e-05 |
| 5 | 5.84051e-08 | 0.005 | 1.2e-05 | 5.33120e-07 | 0.01 | 5.3e-05 |
| 10 | 1.21898e-07 | 0.009 | 1.4e-05 | 9.83025e-07 | 0.018 | 5.5e-05 |
| 30 | 6.30184e-07 | 0.025 | 2.5e-05 | 4.76837e-06 | 0.05 | 9.5e-05 |
| 60 | 4.88889e-07 | 0.049 | 1.0e-05 | 3.43852e-06 | 0.05 | 6.9e-05 |

### N=2,000, H=10 s

| H (s) | RMS | B_rms | max | B_inf |
|---:|---:|---:|---:|---:|
| 0.02 | 0 | 0.001016 | 0 | 0.002032 |
| 0.10 | 0 | 0.00108 | 0 | 0.00216 |
| 1 | 1.206e-07 | 0.0018 | 3.815e-06 | 0.0036 |
| 2 | 1.209e-07 | 0.0026 | 3.817e-06 | 0.0052 |
| 5 | 9.265e-08 | 0.005 | 4.074e-06 | 0.01 |
| 10 | 7.012e-08 | 0.009 | 1.966e-06 | 0.018 |

### N=10,000, H=2 s

| H (s) | RMS | B_rms | max | B_inf |
|---:|---:|---:|---:|---:|
| 0.02 | 0 | 0.001016 | 0 | 0.002032 |
| 0.10 | 0 | 0.00108 | 0 | 0.00216 |
| 1 | 5.96e-10 | 0.0018 | 5.96e-08 | 0.0036 |
| 2 | 3.817e-08 | 0.0026 | 3.815e-06 | 0.0052 |

The worst measured divergence anywhere in the campaign is `4.77e-06` m, at
N=100 and H=30 s, against a `0.05` m bound. The largest cell, N=10,000, is
`3.82e-06` m against `0.0052` m — a factor of about 1,400 inside its gate.
These magnitudes are at the float32 rounding floor, which is the expected
result when both paths evaluate the same expressions in the same order with
FMA contraction disabled.

Velocity, target, attitude, motor, battery and telemetry divergences were all
within their fixed gates at every checkpoint, and `armed`, `crashed`,
transition phase, scenario step and telemetry counts matched exactly.

## Threshold coverage and ambiguity

No checkpoint in any cell entered a guard band, so every checkpoint is
admissible and none is `threshold_ambiguous`:

| Cell | Checkpoints | Admissible | Crash band | SDF band | Warning band | Exactness band |
|---|---:|---:|---:|---:|---:|---:|
| N=25 | 8 | 8 | 0 | 0 | 0 | 0 |
| N=100 | 8 | 8 | 0 | 0 | 0 | 0 |
| N=2,000 | 6 | 6 | 0 | 0 | 0 | 0 |
| N=10,000 | 4 | 4 | 0 | 0 | 0 | 0 |

A first N=2,000 run reported `threshold_ambiguous` at H=10 s. That was a defect
in the guard measurement, not in the model: it flagged the
`minimum_separation_exact` guard whenever **any** pair sat near the 8 m search
limit, while the architecture specifies — and `OperationsMonitor` implements —
a flag that depends only on **the closest** pair. The measurement was corrected
to match the committed rule, the shared implementation now lives in
`src/sim/parity_geometry.cpp` with `tests/test_parity_geometry.cpp` pinning
both semantics, and the affected raw output was discarded and re-measured. The
guard was not loosened: the per-pair crash and warning guards are unchanged.

## Forecast versus actual

The pre-large forecast is recorded in `docs/evidence/p3-divergence-forecast.md`
and was `not_estimable` for all four projections. The N=25 cell was
bit-identical, so `error_25` was exactly zero at every checkpoint and the
growth exponent would have described only the `1e-9` epsilon guard. This is
recorded as an authorised post-hoc amendment to a precommitted rule in
`docs/cuda-parity-architecture.md` (*"Amendment, 2026-08-30"*) and in
`docs/evidence/p3-small-cell-acceptance.md`. No substitute exponent was
invented and no bound was widened.

**Consequence, which must appear in the manuscript's Limitations:** the
early-stop protection the schedule assumed did not apply. The large cells were
gated only by their own measured bounds, mitigated by running them smallest
first (`-MaximumN`), so a real divergence would still have surfaced at the
cheap N=2,000 cell before N=10,000 was attempted.

## Execution cost

Wall time inside the acceptance run, not a benchmark: it includes obstacle,
command, comparison and artifact work, and both models run in one process.

| Cell | CPU reference | Planning estimate | Allowance | CUDA |
|---|---:|---:|---:|---:|
| N=25, H=60 s | 0.181 s | 0.09 s | 0.5 s | 1.332 s |
| N=100, H=60 s | 0.492 s | 0.41 s | 2 s | 1.412 s |
| N=2,000, H=10 s | 1.420 s | 1.74 s | 10 s | 0.257 s |
| N=10,000, H=2 s | 1.375 s | 1.99 s | 20 s | 0.104 s |

Every cell is inside its allowance. The CUDA column exceeds the CPU column at
the two small cells because it carries per-checkpoint device synchronization
and one-off device setup that dominate at small N. **These figures are not a
performance result and must not be cited as one**; P1 owns performance
measurement.

## Crash parity is fixture-based, not scale-based

A real collision necessarily passes through the crash guard band on its way to
the 0.3 m trigger, so crash parity cannot be demonstrated in a run that
contains collisions. The scale cells above are crash-free, and crash semantics
— the 0.3 m trigger, obstacle-SDF penetration, symmetric cascade masking and
wreck/live exclusion — are established by the margin-safe semantic fixtures in
`tests/test_cuda_crash_semantics.cpp`.

This cross-references claim **C15** in `docs/paper-claims.md`. Suggested
Limitations wording:

> CPU/CUDA crash-detection parity is established by dedicated semantic fixtures
> placed on both sides of the 0.3 m contact threshold and outside the
> uncertainty band derived from the position tolerance. The large-scale parity
> cells contain no collisions, because a trajectory approaching the threshold
> enters that band and its crash state becomes inadmissible as evidence.
> Collision statistics are therefore not validated at scale.

## Regressions

| Matrix | Result | Earlier baseline |
|---|---|---|
| `dev` (CPU-only, MinGW GCC) | 225/225 passed | 173/173 at P1 |
| `windows-cuda` (MSVC + CUDA 12.9) | 257/257 passed | 178/178 at P1 |

Test counts are additive. Unchanged and green: the CPU golden-trace tolerances
(`tests/test_golden_trace.cpp`, `tests/test_phase3_trajectory.cpp`, claim C1),
seed-42 initialization (`tests/test_seeded_initialization.cpp`, claim C2), the
allocation probes including a new warmed CUDA control/physics/readback probe
(`tests/test_step_allocations.cpp`, claim C9), and the renderer zero-copy path
(claim C3) — a CUDA `FrameView` still carries null host pointers and is
asserted not to alias the `DeviceSwarmView`.

## Decision

**GO.** CPU and CUDA execute the same reduced-order model, the same APF
controller at the same 0.020 s cadence with five 0.004 s substeps, the same
crash and transition semantics, and the same command lifecycle. Parity holds
against every precommitted gate at N = 25, 100, 2,000 and 10,000, with no
ambiguous checkpoint and no discrete mismatch.

Claim **C5** moves from `P3-gated` to `Available`. The permitted wording is a
GPU-accelerated closed-loop platform, stated together with the hardware
manifest and the tested horizon per agent count (60 s at N≤100, 10 s at
N=2,000, 2 s at N=10,000). It must not be generalised beyond those horizons or
to other hardware.

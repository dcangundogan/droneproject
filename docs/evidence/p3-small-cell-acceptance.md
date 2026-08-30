# P3 small-cell acceptance and forecast NO-GO

Date: 2026-08-30
Gate: `scripts/p3_acceptance.ps1`
Result: **small cells PASS, pre-large forecast NO-GO**

No tolerance, bound, margin, forecast formula, scenario, or seed was changed
in response to this result. The gate is recorded exactly as it ran.

## Command

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\p3_acceptance.ps1 `
    -Preset windows-cuda -OutputRoot docs\evidence\p3-raw
```

The gate built `windows-cuda`, ran the 24 targeted P3 semantic, parity-gate,
end-to-end and allocation tests (all passed), then ran the two small cells in
order before attempting the forecast.

## Measured small cells

Both cells are `outcome=pass` with no threshold ambiguity at any checkpoint.
Raw evidence, immutable:

- `docs/evidence/p3-raw/n-25/parity.csv` (+ `.metadata.json`)
- `docs/evidence/p3-raw/n-100/parity.csv` (+ `.metadata.json`)

Seed 42, scenario `patrol`, two spherical obstacles, eight checkpoints.

| H (s) | RMS N=25 | RMS N=100 | max N=25 | max N=100 | B_rms | B_inf |
|---:|---:|---:|---:|---:|---:|---:|
| 0.02 | 0 | 0 | 0 | 0 | 0.001016 | 0.002032 |
| 0.10 | 0 | 0 | 0 | 0 | 0.00108 | 0.00216 |
| 1 | 0 | 5.96046e-09 | 0 | 5.96046e-08 | 0.0018 | 0.0036 |
| 2 | 0 | 1.19224e-08 | 0 | 1.19209e-07 | 0.0026 | 0.0052 |
| 5 | 0 | 5.84051e-08 | 0 | 5.33120e-07 | 0.005 | 0.01 |
| 10 | 0 | 1.21898e-07 | 0 | 9.83025e-07 | 0.009 | 0.018 |
| 30 | 0 | 6.30184e-07 | 0 | 4.76837e-06 | 0.025 | 0.05 |
| 60 | 0 | 4.88889e-07 | 0 | 3.43852e-06 | 0.049 | 0.05 |

At N=25 the strict CPU reference and CUDA agree **bit for bit at every
checkpoint through 60 simulated seconds**. At N=100 the worst divergence is
4.77e-06 m, about four orders of magnitude inside its bound.

## Why the forecast is NO-GO

The precommitted growth forecast is

```text
q = max over checkpoints of max(0, ln((e100 + eps) / (e25 + eps)) / ln 4)
forecast(N, H) = (e100(H) + eps) * (N / 100) ** q,   eps = 1e-9 m
```

Because `e25` is exactly zero at every checkpoint, the denominator is the
epsilon guard alone. The ratio therefore measures `e100` against `1e-9` rather
than against a measured N=25 divergence, and the fitted exponent is a property
of the guard constant, not of how divergence scales with agent count:

| Metric | q | Driven by |
|---|---:|---|
| position_rms | 4.6510 | H=30 s |
| position_max | 6.1098 | H=30 s |

Projecting those exponents gives:

| Metric | Target N | Source H | Forecast | Bound | Verdict |
|---|---:|---:|---:|---:|---|
| position_rms | 2,000 | 10 s | 0.138224 m | 0.009 m | exceeds |
| position_rms | 10,000 | 2 s | 25.8976 m | 0.0026 m | exceeds |
| position_max | 2,000 | 10 s | 87.5041 m | 0.018 m | exceeds |
| position_max | 10,000 | 2 s | 199307 m | 0.0052 m | exceeds |

A 199 km position disagreement is not a physical prediction. It is what a power
law fitted through an exactly-zero point extrapolates to over a 100x agent
ratio.

## Status

Per the architecture record's early-stop rule the gate stopped here and did not
run N=2,000 or N=10,000. Two facts must not be conflated when this is written
up:

1. The measured small-cell parity is clean, and clean by a very wide margin.
2. The pre-large forecast could not be evaluated meaningfully, because its
   estimator is undefined when the smaller cell measures exactly zero.

Reporting only (2) would tell a reader that CUDA parity degrades with scale.
The measurements say the opposite. Reporting only (1) would hide that the
early-stop protection the schedule relied on did not function.

**A decision is required before P3 continues.** The architecture record
explicitly forbids altering a tolerance or rerunning with changed scenarios
after a red result, so neither was done. The open question is whether the
forecast's domain assumption — that both small cells produce a measurable
divergence — should be addressed in the architecture record before the large
cells run, and if so, how. That change would be made after seeing data and must
therefore be authorised and recorded as such, or explicitly declined.

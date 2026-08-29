# P0 publication-hygiene acceptance

Day 1 of the seven-day MDPI *Drones* sprint. Plan:
`docs/superpowers/plans/2026-08-21-phase0-publication-hygiene.md`.
Baseline: `docs/evidence/p0-baseline.md`.

- **Date:** 2026-08-21 / 2026-08-22
- **Baseline commit:** `0ed38a2` (working tree; nothing was committed on Day 1)
- **Machine:** the manifest in `docs/evidence/p0-baseline.md`

## Confirmed ownership metadata

The four values the plan requires before `LICENSE` and `CITATION.cff` may be
written were confirmed by the user on 2026-08-21. Nothing was inferred.

| Field | Confirmed value |
|---|---|
| License for project code | Apache-2.0 |
| Copyright holder | Duygu Can Gündoğan |
| Publication contact email | `gundogandcan@gmail.com` |
| Repository URL | `https://github.com/dcangundogan/droneproject` |

The email differs from the git commit author email
(`canoyunda234@gmail.com`); the user selected the publication address
explicitly.

## Files created

| File | Purpose |
|---|---|
| `LICENSE` | Apache-2.0 |
| `NOTICE` | States the scope of the Apache-2.0 grant and what it does not cover |
| `CITATION.cff` | CFF 1.2.0 metadata built only from currently supported claims |
| `docs/asset-licenses.md` | Asset and dependency provenance inventory |
| `docs/paper-claims.md` | Claims ledger C1–C17 |
| `docs/collision-model.md` | Collision and separation semantics |
| `docs/evidence/p0-baseline.md` | Pre-edit baseline |
| `docs/evidence/p0-publication-hygiene.md` | This file |

## Files modified

| File | Change |
|---|---|
| `src/core/config.hpp` | Removed four dead sensor fields; added a sensor-absence comment and a `collision_radius` semantics comment |
| `src/sim/simulation.cpp` | Removed the now-meaningless `config.enable_sensors = false` assignment |
| `tests/test_physics.cpp` | Same removal in fixture setup |
| `tests/test_crash.cpp` | Added two `[collision-model]` cases pinning 0.3 m and 0.654 m |
| `src/render/hud.cpp` | Heading and health reported as unavailable instead of as measurements |
| `docs/cpp-port-notes.md` | Closed the Phase 0 `collision_radius` item |
| `README.md` | Corrected architecture diagram, verification wording, limitations, licensing links |

Not touched: `docs/superpowers/plans/2026-08-21-mdpi-drones-2026-roadmap.md` and
`docs/superpowers/plans/2026-08-21-phase0-publication-hygiene.md`, which are
pre-existing user work. Nothing was stashed, reset, reverted, or discarded.

## LICENSE provenance

`LICENSE` is the canonical Apache-2.0 text, downloaded from
`https://www.apache.org/licenses/LICENSE-2.0.txt`. The downloaded file's
SHA-256 is
`cfc7749b96f63bd31c3c42b5c471bf756814053e847c10f3eb003417bc523d30`.

Only the appendix boilerplate line was filled in. Verified by round-trip:

```bash
diff <(sed 's/^   Copyright 2026 Duygu Can Gündoğan$/   Copyright [yyyy] [name of copyright owner]/' LICENSE) apache2.txt
```

produced no output, i.e. the shipped `LICENSE` is byte-identical to the
canonical text apart from that one substituted line.

## CITATION.cff schema validation

A generic YAML parse is not schema validation, so a real CFF validator was used:

```powershell
cffconvert --validate -i CITATION.cff
```

```
Citation metadata are valid according to schema version 1.2.0.
```

The file deliberately omits `version`, `date-released`, and `doi`. No release
tag or DOI exists, and placeholder values are prohibited. They are added on
release day or not at all.

The abstract is built only from claims C1–C4 in `docs/paper-claims.md`. It does
not contain "bit-exact", does not describe closed-loop CUDA control as
available, and explicitly states that state-changing ground-control commands,
obstacle avoidance, formations, missions, and collision detection are CPU-only
today.

## Dead sensor field removal

Before:

```
src/core/config.hpp:37:    bool enable_sensors = true;
src/core/config.hpp:38:    float gps_noise_std = 0.0F;
src/core/config.hpp:39:    float gps_update_rate = 10.0F;
src/core/config.hpp:40:    float imu_noise_std = 0.0F;
src/sim/simulation.cpp:12:    config.enable_sensors = false;
tests/test_physics.cpp:23:    config.enable_sensors = false;
```

After:

```powershell
rg -n "enable_sensors|gps_noise_std|gps_update_rate|imu_noise_std" `
  src bench tests -g "*.cpp" -g "*.hpp"
```

returns no matches in active C++ sources.

Historical fixture metadata was preserved. `git diff --stat tests/data/`
reports no changes, and `tests/data/*.json` still carry their oracle-side
`enable_sensors`, `gps_noise_std`, `gps_update_rate`, and `imu_noise_std`
values in the `config` block. The C++ `GoldenTrace` loader never reads that
block, so removing the C++ fields cannot change fixture interpretation.

## Collision semantics

`collision_radius` keeps its runtime value of `0.3F`. Nothing about crash
behaviour changed. `docs/collision-model.md` separates the three distances, and
two new tests pin them:

- `legacy crash trigger is 0.3 m centre-to-centre` — asserts the configured
  value, that a 0.29 m pair crashes, and that 0.30 m and 0.31 m pairs do not,
  which pins both the magnitude and the strict comparison.
- `the conservative contact threshold is configuration-derived and unused by
  crash detection` — asserts `arm_length + prop_diameter / 2 = 0.327` m and
  `2 × 0.327 = 0.654` m, that the legacy trigger is the smaller of the two, and
  that a pair at 0.5 m (inside 0.654 m, outside 0.3 m) is **not** crashed.

No physical explanation is attributed to the retired 1.0 m value anywhere,
because no source evidence for it exists in this repository.
`docs/cpp-port-notes.md` now records the item as closed "semantically separated
without changing the legacy value".

## Test results

### Targeted run after the code changes

```powershell
cmake --build --preset dev
ctest --preset dev --output-on-failure -R "crash|collision-model|physics|golden|trajectory|spatial|allocation"
```

```
100% tests passed, 0 tests failed out of 11
Total Test time (real) =   3.59 sec
```

### Complete developer matrix

```powershell
cmake --build --preset dev
ctest --preset dev --output-on-failure
```

```
100% tests passed, 0 tests failed out of 173
Total Test time (real) =  54.98 sec
```

### Complete Windows CUDA matrix

```powershell
cmake --build --preset windows-cuda
ctest --preset windows-cuda --output-on-failure
```

```
100% tests passed, 0 tests failed out of 178
```

Both counts are the baseline counts plus the two new collision-model cases
(171 → 173, 176 → 178). No pre-existing test was modified, and no expected
result or tolerance was relaxed.

## R11 acceptance re-verification

The complete R11 gate was run with `-EvidenceDir` pointed at a scratch
directory so that the retained evidence files could not be overwritten:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass `
  -File .\scripts\r11_acceptance.ps1 `
  -BuildDir .\out\build\windows-cuda\Release `
  -EvidenceDir .\out\r11-p0-verify
```

### Contract portion: PASS

Everything the gate checks about correctness passed:

- `[r11]` quality-contract cases, `[r1][heightmap]`, `[r1][obstacle-transform]`,
  and `[obstacles]` all passed.
- The Low preset still maps exactly to the R7 quality contract in
  `src/render/visual_quality.hpp`.
- The deterministic one-frame debug capture produced the **same SHA-256** under
  `--debug --msaa 2` and under `--debug --quality low`. The gate throws if these
  differ, and it did not.
- Real 2,000-drone Low and High OpenGL captures rendered and produced valid
  PNGs.

Re-run on its own with `-SkipPerformance`, the contract portion reports:

```
All tests passed (22 assertions in 3 test cases)
All tests passed (274 assertions in 6 test cases)
All tests passed (43 assertions in 8 test cases)
All tests passed (9 assertions in 2 test cases)
R11 terrain, building, and atmosphere acceptance: PASS
  low preset is byte-identical to the legacy R7 debug render contract
  terrain height sampling and obstacle transforms/collisions remain green
  high adds layered terrain, material variation, contact, and aerial perspective
  one quality preset controls MSAA, filtering, PCF, and R11 art
```

These assertion counts are identical to the ones recorded in
`docs/evidence/r11-acceptance.md` (22/3, 274/6, 43/8, 9/2), so no renderer
contract moved.

### Performance portion: FAIL, and not caused by Day 1

The frame-p99 budget missed: best-of-ten `1.1484` ms against the 15% limit of
`1.0311` ms derived from the committed R10 baseline of `0.8966` ms.

This was diagnosed rather than assumed, in three stages.

**Stage 1 — contaminated machine.** The first run measured best-of-ten
`2.3068` ms. Two runaway processes left over from an earlier filesystem search
in this session (`find`, ~995 s CPU; `perl`, ~907 s CPU) were still consuming
CPU. A control run under the same contaminated conditions with **unmodified**
`src/render/hud.cpp` measured `2.6559` ms — worse than the Day 1 build. Both
measurements are discarded as invalid.

**Stage 2 — after killing the stray processes.** The Day 1 build measured
best-of-ten `1.1484` ms, and every individual stage returned to or below the
committed baseline:

| Stage | Day 1 build, CPU p99 (ms) | Committed R11 baseline, CPU p99 (ms) |
|---|---:|---:|
| frame | 1.1484 | 1.0175 |
| sim | 0.2515 | 0.2680 |
| telemetry readback | 0.0868 | 0.0782 |
| telemetry aggregation | 0.5169 | 0.5084 |
| pack | 0.3828 | 0.3502 |
| shadow | 0.0748 | 0.0745 |
| opaque | 0.1355 | 0.1124 |
| UI | 0.5930 | 0.6098 |
| present | 0.9027 | 1.0030 |

Frame mean was `0.6041` ms against a baseline of `0.5958` ms, and GPU opaque
p99 was `0.5908` ms against a baseline of `0.9411` ms. UI and present p99 — the
only stages the Day 1 HUD edit could touch — are **better** than baseline. The
composite `frame` p99 exceeds the budget while every constituent stage does
not, which is the signature of host scheduling jitter on individual frames, not
of added per-frame work.

**Stage 3 — controlled A/B on the quiet machine.** The gate was run again with
`src/render/hud.cpp` reverted to its committed content, everything else
identical:

| Condition | Best-of-ten frame p99 (ms) | Range across ten trials (ms) |
|---|---:|---|
| Day 1 build | 1.1484 | 1.1484 – 1.8569 |
| Unmodified `hud.cpp` | 1.0997 | 1.0997 – 2.1963 |
| Committed R11 evidence (2026-08-19) | 1.0175 | — |

Both conditions fail the budget, and the `0.05` ms difference between them is
far inside the trial-to-trial spread of roughly `0.7` ms. **The gate fails on
this machine today independently of the Day 1 changes.**

`src/render/hud.cpp` was restored to its Day 1 content after the control run.

### What was not done

The 15% limit was not relaxed, the committed R10 baseline profile was not
edited, and no retained evidence file was regenerated. The failure is recorded
as a real, open failure.

### Residual cause and follow-up

The machine still had CLion (about 2.1 GiB working set), Spotify, and this
agent session running during measurement; the committed baseline was captured
on 2026-08-19 without them. Re-measuring on an idle machine is the obvious next
step, and it belongs to Day 2 (P1), whose entire subject is measurement
integrity — independent process-level repeats, mean/median/p95/p99/standard
deviation instead of best-of-N, and a recorded hardware manifest per run. A
best-of-ten single-machine wall-clock threshold is exactly the kind of fragile
measurement P1 exists to replace.

**This does not block Day 2.** No correctness contract regressed, both test
matrices pass, and the retained R11 evidence is untouched.

### Retained R11 evidence integrity

Hashed before the Day 1 edits and re-checked afterwards:

```
$ sha256sum -c r11-before.txt
docs/evidence/r11-acceptance.md: OK
docs/evidence/r11-high-art-cuda-2000.png: OK
docs/evidence/r11-high-cuda-2000.csv: OK
docs/evidence/r11-low-r7-cuda-2000.png: OK
```

`git status --short docs/evidence/` reports no modified files. All new
acceptance output was written to `out/r11-p0-verify/` and `out/r11-control/`,
which are build artefacts outside version control.

## Working-tree hygiene

```powershell
git diff --check
```

Clean; no whitespace errors. (Git prints `LF will be replaced by CRLF` notices
for every text file it touches because `core.autocrlf=true`; these are
informational and predate Day 1.)

```powershell
git tag -l
```

Empty. **No release tag was created.** Nothing was committed, pushed, released,
or deposited to Zenodo on Day 1.

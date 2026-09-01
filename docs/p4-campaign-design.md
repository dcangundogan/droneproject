# P4 Ablation and Experiment Campaign — Design Record

Status: **approved 2026-08-30.** Every decision in Section 11 was approved as
proposed. This record is now binding: no threshold, seed set, repeat count,
comparison, or statistical method below may be changed in response to a
measurement.

Companion to the P4 section of
`docs/superpowers/plans/2026-08-21-mdpi-drones-2026-roadmap.md`, which wins any
conflict with this document, and to `docs/p4-ablation-campaign-prompt.md`.
This record stands in the same relation to P4 as
`docs/cuda-parity-architecture.md` does to P3: every threshold, seed, repeat
count, comparison, and statistical decision below is fixed **before** any
measurement is taken, so that no number in the manuscript can have been chosen
after seeing a result.

The one thing this record deliberately leaves open is the *wall-time* model,
and only in the direction of stopping early. Section 9 estimates cost from P1
and P3 evidence and defines a calibration probe. The probe may **stage or halt**
the campaign; it may never change a success criterion, a bound, a seed set, or
a statistical method.


---

## Amendment, 2026-08-31: corrected criteria, density level, and matrix

Authorised by the user after the Block 0 calibration probe. Recorded here in
full, in the same manner as the authorised amendment in
`docs/cuda-parity-architecture.md`, so that the change and its cause are part
of the record rather than a silent edit.

The probe is reported in `docs/evidence/p4-ablation-campaign.md`. Its raw data
(`docs/evidence/p4-raw/block-0/`) is immutable and is retained as the evidence
for this amendment. No campaign block had run.

### A1. S1 and S4 were defect corrections, not threshold changes

The probe showed that two of the three primary outcomes did not measure the
property §4.2 names for them. Neither threshold moved; the measurement did.

**S1.** `ScenarioRunner` advances a step when its gate is reached *or* when its
timeout expires, and marks the run `completed` once the last step is consumed
either way. All twelve cells recorded an identical `completion_time` of
217.74969482421875 s and every step lasted exactly its own timeout plus settle
and dwell, so no step in any cell reached its gate. `completion_status` was
therefore satisfied by survival, not by success.

S1 now reads: **the run is `completed`, every step reached its completion gate,
and `completion_time` is at most 220 s.** The 220 s bound is unchanged.

**S4.** The deadlock detector required `average_formation_error` to exceed the
current step's `completion_tolerance`, as a proxy for "not yet at the target".
That proxy is wrong whenever the step's gate is not a formation gate: during
takeoff the gate is an altitude gate, while the formation error is measured
against formation slots, so a stationary hover at the correct altitude reads as
a deadlock. The flag was raised at t = 9.5 s during takeoff in every cell.

S4 now reads: **the swarm is below the speed and centre-motion thresholds for
at least 5.0 s while the current step's own completion gate is not satisfied.**
The 0.10 m/s, 0.25 m and 5.0 s constants are unchanged; the gate replaces the
formation-error proxy.

Both corrections are carried by one mechanism: `ScenarioRunner` already
evaluates the step's gate through `ISwarmControl::completion`, and that
evaluation is now exposed to the recorder instead of being recomputed from a
different quantity. The raw schema gains `scenario_steps_gated` and moves from
`p2-v1` to `p4-v1`; aggregation continues to accept `p2-v1`, so recorded P2
evidence is unaffected.

S2a, S2b, S3, S5 and S6 are unchanged. So are every seed set, repeat count,
statistical method, multiplicity family, and the failure taxonomy.

### A2. The density level moves from 6.0 m to 10.8 m

6.0 m was chosen in §3.1 as "equal to `avoidance_radius`". That places the
nominal lattice spacing exactly **on** the APF engagement boundary, which is a
degenerate choice independent of any result: every neighbour sits at the point
where repulsion switches on. The probe found the consequence — the swarm cannot
fly the mission at that spacing, with crashes in every cell and exact minimum
separation reaching 0.42 m.

The level becomes **10.8 m**, which is not a tuned value: it is the spacing the
shipped configuration itself computes at its default N = 25,
`round((avoidance_radius * 1.5) * 120) / 100`. It is an existing constant, it
sits a clear margin outside the engagement boundary, and holding it constant
across N keeps the scale-invariance argument of §3.1 intact.

The `sparse` level is unchanged: the shipped automatic spacing, which grows
linearly with N.

**This is a change of factor level, not of a criterion or a bound**, and it is
recorded before any campaign block has run. The 6.0 m result stands as reported
and must be cited in the manuscript as the behaviour at the engagement
boundary; it is not discarded.

### A3. The matrix is reduced, below the roadmap minimum, with authorisation

Projected from measured cost, the core matrix was 16.65 h against a budgeted
8.43 h. N = 5 000 is removed, leaving **N ∈ {100, 500, 1 000, 2 000, 10 000}**,
which keeps both ends of the scale and the headline 10 000-agent cell.

The roadmap's N list is a stated minimum, so this reduction is below it and was
explicitly authorised. It must appear in the manuscript's Limitations.

Seed counts are **unchanged** at 30 stochastic and 10 repeats. Statistical
power is the campaign's purpose, so seeds are cut only if a fresh calibration
still exceeds the budget after A2 and the N reduction, and that decision is
taken on the new measurement rather than in advance.

### A4. The cost model is refitted after recalibration

The §9.1 model was fitted at the shipped automatic spacing and under-predicted
the pinned-spacing cost by up to 4.11×. It is refitted from a fresh calibration
block at the corrected density. The 1.5× halt rule of §9.4 is unchanged and
applies to the refitted model.

Block 0 is immutable and already recorded, so the fresh probe is recorded
separately as block `0b`.


## Amendment, 2026-08-31 (second): primary outcomes and a factored matrix

Authorised after the Block 0b recalibration, which is reported in
`docs/evidence/p4-ablation-campaign.md`. Blocks A–D still had not run.

### A5. S1 and S4 are demoted; the primary outcomes become measurable ones

The recalibration showed that no step reaches its completion gate at any agent
count or spacing, because `completion_reached` is all-or-nothing while APF
repulsion holds neighbours apart. S1 and S4 are therefore constant by
construction rather than by anything this campaign varies, and an ablation
contrast on a constant has no variance to test.

The confirmatory family's three **primary outcomes become S5 mean path length,
S2b conservative contacts, and S6 separation floor** — all continuous, all
measured to vary across cells, and all directly expressing what the ablated
terms are for. S1 and S4 are retained and reported as **secondary
diagnostics**, and the fact that they are constant is itself a reported result
with its cause named.

No threshold was invented to achieve this. The alternative considered was a
fractional S1 ("some percentage of drones within tolerance"), which was
rejected because any percentage would have been chosen after seeing that 100%
fails — the exact pattern §4.2 exists to prevent.

The confirmatory family stays at 4 ablations × 3 primary outcomes ×
3 scenario-configurations = 36 comparisons under Holm–Bonferroni at
family-wise α = 0.05. Every threshold, seed set and statistical method is
otherwise unchanged.

### A6. The matrix is factored instead of thinned

Measurement showed the GPU cost of the six-N sweep is 93% N = 10 000 alone, and
that this is a single host-side O(N^3) formation assignment rather than
per-tick work. Cutting seeds would have spent statistical power to buy nothing.

The axes are factored by what each block actually needs:

- **Scalability (Block A)** needs N = 10 000 but only `apf-full`. It keeps the
  full N list on both backends at 10 repeats. Block B previously supplied the
  GPU arm; capped at N = 2 000 it no longer reaches the headline cell, so
  Block A carries both arms on one seed set and stands alone as the
  scalability data set.
- **Ablation (Block B) and density (Block C)** need all five controllers and 30
  seeds but not the largest cell. They run at
  **N ∈ {100, 500, 1 000, 2 000}**.

Projected from measured cost: A 3.34 h, B 1.88 h, C 0.94 h, D 0.35 h,
**6.51 h total against the 8.43 h budget**. Thirty seeds, all five ablations
and the 10 000-agent cell are all retained.

One consequence must be stated: §4.1's density/stress configuration is
`patrol` dense at N ≥ 2 000, which under the capped ablation list is now the
single level N = 2 000. It remains the densest cell the ablation block runs and
it keeps its place in the confirmatory family, but it is one agent count rather
than three, and its intervals are correspondingly wider.

A3's removal of N = 5 000 stands. That the ablation blocks stop at N = 2 000 is
a further reduction below the roadmap minimum, is authorised, and must appear
in Limitations together with the reason: the cost at N = 10 000 is dominated by
an assignment defect, not by the controller under test.

### A7. The cost model is replaced by the measured table

§9.1's per-tick linear model is wrong in kind, not only in its coefficients:
the dominant cost is a one-off O(N^3) formation assignment, which no per-tick
fit can represent. It is replaced by the Block 0b measured wall time per
backend and agent count at H = 220 s, interpolated between measured points and
scaled by horizon. The 1.5× halt rule applies to that table for Blocks A–D.

Because the table is fitted to Block 0b, Block 0b cannot re-validate it. The
calibration checkpoint is therefore closed on the measured projection fitting
the budget, and the remaining guards for Blocks A–D are the per-run timeout and
the block-level cost check.

### A8. The O(N^3) assignment is recorded, not fixed

`Simulation::install_transition` solves a dense N × N optimal assignment on
every `set_formation`: O(N^3) time, O(N^2) memory, host-side, no large-N guard.
It is a real defect for large-N use and is reported as one. It is **not** fixed
here: it would change formation slot assignment, which the golden-trace
fixtures pin, and that is a separate decision. Under the factored matrix it no
longer blocks the campaign.

---

## 1. What P4 measures, and what it must never claim

P4 produces the manuscript's Section 5 data. It measures three separable
things, and the design keeps them separable because they carry different
evidentiary weight:

| Question | Instrument | Schema | Nature |
|---|---|---|---|
| Does the mission succeed, and how well? | `drone-sim --metrics` | `p2-v1` | Mission outcome, stochastic over seeds |
| How much does each controller term matter? | `drone-sim --metrics` with `--controller` | `p2-v1` | Ablation contrast |
| How fast does it run? | `swarm-benchmark --mode end-to-end`, and process wall time | `p1-v1` | Throughput |

### Standing prohibitions, restated so they bind this document

1. **Ablations are not baselines.** Claim C16 in `docs/paper-claims.md` is
   `Unavailable` and stays `Unavailable`. Every ablation below varies a term
   *inside one APF controller family*. No table, figure, caption, or axis label
   produced by this campaign may read "multi-algorithm", "baseline method",
   ORCA, CBF, or MPC. The permitted phrasing is "ablations of a single APF
   controller family".
2. **Raw data is immutable.** Section 8 fixes a raw tree that is written once.
   Cleaning and aggregation write to a *different* tree. The runner refuses to
   overwrite an existing raw file, exactly as `scripts/p3_acceptance.ps1` does.
3. **Every table and figure lists its source CSV files.**
4. **Failures are reported.** Section 7 defines the failure taxonomy. A cell
   that fails, times out, or is skipped appears in the record with its reason.
5. **Single machine.** Everything comes from the manifest in
   `docs/evidence/p0-baseline.md`. Hardware generalizability is a stated
   limitation. Section 10 records the second-GPU crossover as unavailable
   unless a second GPU is genuinely used.
6. **Asset provenance blocks figures.** C17 is `Unavailable`. No figure
   containing `assets/` content may enter the manuscript. Every P4 figure is a
   plot of CSV data and contains no rendered asset.
7. **Performance claims are new evidence, not a retroactive validation.** C11
   permits only "legacy simplified backend dispatch threshold at N=1,250". The
   end-to-end CPU/CUDA timing in Block D is new evidence with its own
   methodology statement (Section 6.4) and does **not** validate the N=1,250
   threshold.

### Prerequisite already discharged

The P3 gate is green on this tree and reuses both pinned small cells without
re-measuring:

```
scripts/p3_acceptance.ps1 -Preset windows-cuda -OutputRoot docs/evidence/p3-raw
  -> exit 0, 27/27 pre-measurement tests, N=25 and N=100 reused
```

It was red before P4 began, for a reason outside P3: `core.autocrlf=true`
expanded the LF line endings of every recorded CSV at checkout, so no pinned
SHA-256 could ever match. Fixed in commit `5b9834d`; all 49 affected files were
verified byte-identical after LF normalisation before anything was touched, and
no measurement was redone. Baselines confirmed on the repaired tree: `dev`
225/225, `windows-cuda` 257/257.

---

## 2. The ablations

The ablations are configuration variants of `SimulationConfig`
(`src/core/config.hpp`). They introduce no new controller code.

| Ablation | Change from default | Term removed |
|---|---|---|
| `apf-full` | none | — (baseline) |
| `apf-no-tangent` | `obstacle_tangent_gain = 0` (default 8.0) | Tangential obstacle steering |
| `apf-no-lookahead` | `obstacle_lookahead_time = 0` (default 0.4) | Predictive obstacle SDF sampling |
| `apf-no-closing-rate` | `drone_approach_boost = 0` (default 1.5) **and** `obstacle_approach_boost = 0` (default 3.5) | Closing-rate gain on both repulsions |
| `apf-naive` | all four knobs at 0 | All three above |

### 2.1 Why this reaches both backends by construction

`Simulation` builds one `SimulationConfig` in its constructor
(`src/sim/simulation.cpp:47`) and passes the *same* object to `ControllerCpu`
and to the CUDA facade (`src/sim/simulation.cpp:80`). The CUDA control kernel
already reads all four knobs from `launch.config`
(`src/cuda/simulation_kernels.cu:715,729-731`) and already branches on
`obstacle_lookahead_time > 0` (`:277`), mirroring `src/sim/controller.cpp:145`.

The ablation is therefore injected at exactly one place — the config the
`Simulation` constructor builds — and both backends inherit it. **No kernel
change is required, and none will be made.** This is asserted here as a design
claim, and it is falsified or confirmed by the parity cells in Section 2.3.

### 2.2 How each ablation is proved inert

A test that merely asserts "the knob is 0" proves nothing. Each ablation gets a
test with **two obligations**, and both must hold:

- **(a) Inert:** the ablated command is bit-identical to a command computed by
  an independent reference expression that omits the term entirely.
- **(b) Live:** the ablated command **differs** from the default-config command
  on the same fixture, by more than a stated margin.

Obligation (b) is what makes the test evidence rather than a tautology: without
it, a fixture that never exercises the term would pass (a) trivially.

| Ablation | Fixture | (a) reference | (b) margin |
|---|---|---|---|
| `apf-no-tangent` | One drone at 3 m SDF from a box obstacle, target directly beyond it, velocity toward it | Command recomputed with `tangent_magnitude` forced to 0 | ≥ 0.10 m/s difference from default |
| `apf-no-lookahead` | Drone at 5.5 m SDF (outside the 5.0 m margin) closing at 5 m/s, so `position + v·0.4` is inside the margin | Command using `sample_sdf(obstacle, position)` only | Default engages the obstacle term; ablation produces zero obstacle contribution |
| `apf-no-closing-rate` | Two drones 2 m apart closing at 4 m/s, plus one drone with velocity into an obstacle at 2 m SDF | Repulsion magnitudes without the `1 + boost·…` factor | ≥ 0.10 m/s difference from default |
| `apf-naive` | Both fixtures above | Composition of the three ablated references | Differs from default and from each single ablation |

Each test runs on **both backends**: on CPU directly against `ControllerCpu`,
and in the `windows-cuda` matrix against the device controller through the
existing P3 comparison harness. Tests are additive; no existing test changes.

### 2.3 Ablation parity cells

P3's parity gates ran with default configuration only. An ablation that
silently applied on CPU but not on CUDA would make every CUDA ablation cell in
Blocks B and C wrong, undetectably.

Before any campaign block runs, the P3 parity harness is run once per
non-default ablation:

- N = 100, H = 60 s, seed 42, scenario `patrol`, the same two spherical
  obstacles P3 used.
- Against the **existing precommitted P3 bounds, unchanged**:
  `B_rms(H) = min(0.050, 0.001 + 0.0008·H)`, `B_inf(H) = min(0.050, 2·B_rms(H))`.
- All four non-default ablations, not just one. `apf-naive` alone would let a
  plumbing failure in one knob be masked by another; the four single-knob cells
  localise it.

**No new tolerance is introduced and no P3 tolerance is touched.** A cell that
fails is a NO-GO for the whole campaign, reported as such, not adjusted.

Cost: four cells at the P3 N=100 measured cost (CPU 0.492 s + CUDA 1.412 s per
cell) ≈ 60 s total including harness overhead.

---

## 3. Density is a property of the formation, not of N

This is the most consequential finding of the pre-design reading, and it
determines the shape of the matrix.

`formation_grid` (`src/sim/formations.cpp:10`) computes its default spacing as

```
extra   = max(0, N - 25) * 0.06
spacing = round((avoidance_radius * 1.5 + extra) * 120) / 100      [metres]
```

with `avoidance_radius = 6.0`. That is **linear in N**:

| N | Default spacing | Grid extent | Nearest-neighbour distance vs. the 6.0 m APF radius |
|---:|---:|---:|---|
| 100 | 16.2 m | 146 m | 2.7× outside |
| 500 | 45.4 m | 1.0 km | 7.6× outside |
| 1,000 | 81.0 m | 2.5 km | 13.5× outside |
| 2,000 | 153 m | 6.8 km | 25× outside |
| 5,000 | 369 m | 26 km | 61× outside |
| 10,000 | 729 m | 73 km | 121× outside |

`formation_circle` behaves the same way: it expands its radius to
`max(requested, N·6/2π, 10)`, holding arc spacing at 6 m.

Consequently **raising N does not raise density — it lowers interaction.** With
default spacing, at N ≥ 1,000 essentially no drone has a neighbour inside the
6 m avoidance radius, so every APF ablation would produce a null result at
every large-N cell. A campaign built on the default spacing would spend most of
its wall-time budget measuring nothing.

`set_waypoint` (`src/sim/subset_control.cpp:68`) does not rescue this: it is a
**rigid translation** of the swarm's current shape to a new centre, preserving
each drone's offset from the centroid. It never collapses the swarm to a point.

### 3.1 The density axis

Density is therefore controlled by pinning the formation spacing, via one new
option (`--formation-spacing`, Section 5.1) that overrides the automatic value:

| Level | Spacing | Meaning |
|---|---|---|
| `sparse` | automatic (as shipped) | The shipped configuration. Interaction decays with N. |
| `dense` | 6.0 m, pinned | Equal to `avoidance_radius`, so every interior drone has 8 neighbours continuously inside the APF repulsion radius, at every N. |

`dense` is scale-invariant by construction: constant nearest-neighbour distance
means the per-drone interaction structure is identical at N=100 and N=10,000,
so an ablation effect measured at one N is comparable to the same ablation at
another N. That is what makes the scalability axis and the ablation axis
combinable.

### 3.2 Pre-registered predictions (falsifiable, recorded before running)

The obstacle field is fixed: 36 obstacles spanning x ∈ [−60, 50] m,
y ∈ [−60, 60] m, with tops to 20.8 m, against a cruise altitude of 8 m. At
`dense` spacing the swarm extent runs from 54 m (N=100) to 594 m (N=10,000).
The fraction of agents that ever enter the obstacle field therefore **falls** as
N rises.

We predict, before measuring:

- **P-1.** The obstacle-term ablations (`apf-no-tangent`, `apf-no-lookahead`,
  and the obstacle half of `apf-no-closing-rate`) show their largest effect at
  N = 100 and N = 500 and dilute monotonically with N.
- **P-2.** The inter-drone half of `apf-no-closing-rate` does **not** dilute
  with N under `dense` spacing, because per-drone neighbour count is held
  constant.
- **P-3.** Under `sparse` spacing, all ablation effects are indistinguishable
  from zero at N ≥ 1,000.

These are recorded here so that confirming them is a result and contradicting
them is a finding — neither can be retrofitted.

The `p2-v1` schema carries swarm-wide aggregates only; there is no per-agent
column, so an analysis restricted to the agents that actually enter the
obstacle field is **not possible** without a schema change, which P4 will not
make. This is a stated limitation, and it is why N=100 and N=500 are retained
in every ablation block even though they are the cheapest cells.

---

## 4. Scenarios and success criteria

`demo`, `patrol`, `survey`, `orbit`, `showcase` and `arrow_dance` are
demonstration sequences with no success criteria. The criteria below are
defined here, and every threshold is an **existing constant in the code base**,
not a value invented for this campaign. That is the strongest available
justification, and it is the reason each threshold can be defended after the
fact.

### 4.1 The three campaign scenarios

| Role | Configuration | Structure | Horizon H |
|---|---|---|---:|
| **Primary 1** | `patrol`, `dense` | takeoff(8 m) → grid → 5 waypoints (±45 m box, then origin) | 220 s |
| **Primary 2** | `survey`, `dense` | takeoff(8 m) → arrow → 5 waypoints (±40 m box, then origin) | 220 s |
| **Density / stress** | `patrol`, `dense`, **N ≥ 2,000** | as Primary 1, at the congested end of the N axis | 220 s |

**Horizon.** `patrol` and `survey` each have 7 steps whose own timeouts sum to
20 + 35 + 5×30 = 205 s, plus `min_settle` (0.5 s × 7) and `dwell`
(1.5 + 2 + 5×1) = 12 s, for a worst case of 217 s. H = 220 s rounds this up to
exactly 11,000 ticks of 0.020 s, which `tick_count_for_duration` requires.
A run that has not completed by 220 s is a **recorded failure outcome**, not a
discarded run.

**On the density/stress scenario.** The roadmap asks for "one density/stress
scenario". In this code base density is not a property of the scenario script —
Section 3 shows all six scripts hold inter-drone spacing constant and grow the
arena instead. The density/stress case is therefore defined as a distinct
*named configuration*, `patrol-dense-stress`, rather than a new scenario
script; the roadmap explicitly forbids new application scenarios from delaying
the core matrix. **This is a deviation from a literal reading of the roadmap; it was
flagged in Section 11 and approved on 2026-08-30.**

### 4.2 Success criteria

Every criterion is computed per run from that run's `metrics.csv`. S1–S5 apply
to all three configurations; S6 is added for the density/stress case.

| ID | Criterion | Source column | Threshold | Provenance of the threshold |
|---|---|---|---|---|
| **S1** | Mission completed | `completion_status`, `completion_time` | completed, and `completion_time ≤ 220 s` | Sum of the scenario's own step timeouts, settles and dwells (217 s), rounded to a whole tick count |
| **S2a** | No collision | `cumulative_crashes` | `= 0` over the run | `collision_radius = 0.3` m, the pinned legacy trigger (`src/sim/crash.cpp`) |
| **S2b** | Conservative contacts | `cumulative_conservative_contacts` | reported, **no gate** | `MetricsRecorder::conservative_contact_distance = 0.654` m = `2·(arm_length + prop_diameter/2)` |
| **S3** | Formation quality at completion | `average_formation_error`, final sample | `≤ 3.0` m | The scenario's own waypoint `position_tolerance` (`src/app/scenario.cpp`) |
| **S4** | No deadlock | `deadlock` | `false` at every sample | Recorder definition: ≥ 5.0 s with mean speed < 0.10 m/s and centre motion < 0.25 m |
| **S5** | Path efficiency | `mean_path_length` | reported, **no gate** | Comparative metric for the ablation contrast |
| **S6** | Separation floor (stress case) | `minimum_separation` where `minimum_separation_status` is exact | run minimum `≥ 0.654` m | The conservative contact threshold above |

**S2a and S2b are never interchanged** (claim C15). Any collision number in the
manuscript names which threshold produced it.

**S6 uses exact values only.** `minimum_separation` carries an exactness flag;
rows where it is not exact are excluded from the S6 aggregate and their count is
reported per cell. A cell in which fewer than 50% of samples are exact is
reported as `separation_not_assessable` rather than given a value.

### 4.3 Primary and secondary outcomes

To keep the multiplicity correction (Section 6.3) honest, the outcomes are
ranked now:

- **Primary outcomes** (3): S1 success rate, S4 deadlock rate, S5 mean path
  length.
- **Secondary outcomes** (3): S2b contact count, S3 formation error, S6
  separation floor.

Secondary outcomes are reported with confidence intervals but are not used to
support a claim on their own.

---

## 5. The matrix

The full cross-product of every axis is not runnable and would not be
interpretable. The matrix is instead a **reference configuration with
one-factor-at-a-time blocks**. That keeps every contrast a clean two-group
comparison, and it keeps each block independently completable — so a halt after
any block still leaves usable statistics.

**Reference configuration R:** `scenario=patrol`, `controller=apf-full`,
`backend=gpu`, `neighbor=grid`, `density=dense`, `telemetry=on`, H = 220 s.

### 5.1 Axes and levels

| Axis | Levels | Reaches the binary via |
|---|---|---|
| N | 100, 500, 1 000, 2 000, 5 000, 10 000 | `--drones` (exists) |
| Controller | apf-full, apf-no-tangent, apf-no-lookahead, apf-no-closing-rate, apf-naive | `--controller` (**new**) |
| Backend | cpu, gpu | `--backend` (exists) |
| Neighbour search | grid, all-pairs | `--all-pairs` (exists) |
| Density | sparse, dense | `--formation-spacing` (**new**) |
| Telemetry | on, off | presence of `--metrics` (exists) |
| Scenario | patrol, survey | `--scenario` + `--scenario-no-loop` (exists) |

Two new options only. `--scenario-no-loop` is **mandatory** for every campaign
run: `ScenarioRunner` sets `completion_time` only when it is not looping
(`src/app/scenario.cpp:83-90`), so without it S1 can never be satisfied.
`scripts/run_experiments.ps1` does not currently pass it, and must.

### 5.2 Seeds

`Simulation` uses **two different initialization laws**
(`src/sim/simulation.cpp:186`): seed 42 installs the pinned deterministic
layout with no jitter; every other seed permutes the spawn slots *and* applies
±0.2 m jitter. Seed 42 is therefore **not exchangeable** with any other seed and
is excluded from every stochastic sample — including it would contaminate the
distribution with a point drawn from a different law.

- **Stochastic blocks: 30 seeds, `1001 … 1030`.**
- **10-repeat blocks: seeds `1001 … 1010`** — a prefix of the 30, so any
  CPU/GPU or cross-block comparison is *paired on identical seeds*.
- Seed 42 is used only where P3 already uses it: the parity cells (Section 2.3).

Every repeat is a **separate process**. Sequential samples within one process
are not independent and are never counted as repeats — P1's distinction, which
this campaign inherits.

### 5.3 Blocks

| Block | Purpose | Axes | Cells | Runs |
|---|---|---|---:|---:|
| **E** | Ablation parity | 4 ablations × {N=100, H=60 s, seed 42} | 4 | 4 |
| **0** | Calibration probe | apf-full × 6 N × 2 backends × 1 seed, patrol/dense | 12 | 12 |
| **A** | Scalability, CPU arm | apf-full × 6 N × cpu × 10 seeds, patrol/dense | 6 | 60 |
| **B** | Ablation, primary scenarios | 5 controllers × 6 N × {patrol, survey} × gpu × 30 seeds, dense | 60 | 1 800 |
| **C** | Density contrast | 5 controllers × 6 N × sparse × gpu × 30 seeds, patrol | 30 | 900 |
| **D** | Throughput | grid/all-pairs and telemetry on/off, both backends | 44 | 320 |

Total: **3 096 runs across 156 cells.**

Notes on the block design:

- **Block A reuses Block B.** The GPU arm of the scalability comparison is the
  `apf-full`/`patrol` slice of Block B restricted to seeds 1001–1010. It is not
  re-run. Block A measures only the CPU arm.
- **Block C is the density contrast**, `sparse` against Block B's `dense` at the
  same controller, N and seed. Together with Block B it is what tests
  prediction P-3.
- **The density/stress scenario is Block B's `patrol`/`dense` slice at
  N ≥ 2 000**, analysed with S6 added. It needs no separate runs.
- **All-pairs is a throughput axis only** (Block D), not a mission axis. The
  spatial grid is an exact neighbour enumeration whenever the cell size is at
  least the avoidance radius, so grid and all-pairs are not expected to differ
  in *outcome*. Block D includes a numerical equivalence check at N = 100 and
  N = 1 000 to confirm that, and reports the result either way. Running
  all-pairs as a full mission axis would cost more than the entire rest of the
  campaign (Section 9.3).
- **Telemetry on/off is measured with `--scenario none` at H = 20 s**, because
  it is a per-tick cost question, not a mission question.

---

## 6. Statistical method

Fixed here, in full, before any data exists.

### 6.1 Aggregation levels

Three levels, never mixed:

1. **Sample** — one row of `metrics.csv`, every 0.25 s. Samples within a run
   are autocorrelated and are **never** treated as replicates.
2. **Run** — one process. Each run is reduced to a single value per outcome:
   S1 is 0/1, S5 is the final `mean_path_length`, S6 is the run minimum over
   exact samples, and so on.
3. **Cell** — the set of runs sharing every axis value except seed. Statistics
   are computed **across runs within a cell**; `n` is the repeat count.

Every reported cell carries its `n` explicitly.

### 6.2 Point and interval estimates

For a continuous outcome with run-level values `x_1 … x_n`:

- mean `x̄ = Σx_i / n`
- sample standard deviation `s = sqrt(Σ(x_i − x̄)² / (n − 1))`, undefined and
  reported as such for `n = 1`
- **95% CI on the mean: `x̄ ± t_{0.975, n−1} · s / √n`** (Student's t,
  two-sided). The interval is on the *mean* and relies on the central limit
  theorem at n = 30; it is not a claim that the underlying distribution is
  normal. The distribution itself is shown by a box plot, per the roadmap.

For a binary outcome (S1 success, S4 deadlock) with `k` of `n`:

- proportion `p̂ = k/n`
- **95% CI: Wilson score interval**, chosen because it is well-behaved at
  `p̂ = 0` and `p̂ = 1`, which is exactly where the success rates are expected to
  sit. The normal-approximation interval is not used.

### 6.3 Comparisons

Every ablation is compared against `apf-full` **at the same N, scenario,
density, backend and seed set**.

- **Primary test, continuous outcomes: Welch's t-test** on the difference of
  means (equal variances not assumed), reported as a difference with a 95% CI,
  not as a bare p-value.
- **Primary test, binary outcomes: Newcombe's method** for the difference of
  two proportions.
- **Supporting, distribution-free: Mann–Whitney U**, reported alongside. Where
  Welch and Mann–Whitney disagree, both are reported and the disagreement is
  stated; neither is dropped.
- **Paired analysis where available.** Runs at the same seed differ only in the
  factor under test, so the ablation contrasts are paired by seed. The paired
  difference is the primary effect size; the unpaired Welch interval is
  reported as a conservative check.

**Multiplicity, fixed in advance.** The confirmatory family is
4 ablations × 3 primary outcomes × 3 scenario-configurations = **36
comparisons**. **Holm–Bonferroni** at family-wise α = 0.05 is applied within
this family. Every other comparison in the campaign — all six secondary
outcomes, all N-wise breakdowns, Block C, Block D — is **exploratory** and is
reported with intervals and without a significance claim. This split is
recorded now precisely so that it cannot be redrawn after the results are seen.

### 6.4 Throughput methodology statement (Block D)

This is new evidence and carries its own statement, per prohibition 7.

- End-to-end throughput is measured by `swarm-benchmark --mode end-to-end`,
  which constructs the real `Simulation`, calls `takeoff(10.0)`, warms up, and
  times `Simulation::step()`. Each sample advances 0.020 simulated seconds
  through one control tick and five 0.004 s physics substeps.
- Both backends are timed with `steady_clock`. A CUDA sample ends only after
  `cudaDeviceSynchronize`, so it is wall time including submission and
  completion, not CUDA-event kernel time. RTF denominators are therefore
  unambiguously wall time.
- Warmups are never included. Repeats reconstruct the whole `Simulation`.
- Statistics follow the `p1-v1` definitions already fixed in
  `docs/evidence/p1-measurement-integrity.md`: R-7 interpolated percentiles,
  `n−1` standard deviation, RTF as `(n · 0.02) / (Σx_i / 1000)`.
- **This measurement does not validate the N=1,250 dispatch threshold** and is
  not described as a crossover. If a crossover appears in the data it is
  reported as a new, separately-derived quantity with its own N grid.

---

## 7. Failure taxonomy

Every run is assigned exactly one status, recorded in the block `index.csv`
alongside the process exit code, the manifest `failure_reason`, and the stderr
path. **No status is silently dropped from the record.**

| Status | Meaning | Effect on statistics |
|---|---|---|
| `success` | exit 0, metrics present, manifest valid, duration reached | Included |
| `mission_incomplete` | ran to H but `completion_status` not reached | **Included**, counts as an S1 failure |
| `deadlock` | ran to H with `deadlock` true | **Included**, counts as an S4 failure |
| `crashed` | `cumulative_crashes > 0` | **Included**, counts as an S2a failure |
| `timeout` | wall-clock limit exceeded (Section 9.4), process killed | Excluded, **reported with its cell and reason** |
| `process_failed` | non-zero exit, or `failure_reason` non-empty | Excluded, **reported** |
| `skipped` | staged out by a budget flag, never attempted | **Reported** as not attempted |

The first four are *outcomes*, not errors: a mission that fails is data.
Excluding them would produce exactly the biased campaign prohibition 4 forbids.

The aggregator emits `excluded-runs.csv` listing every `timeout`,
`process_failed` and `skipped` cell with its reason, and every cell's reported
`n` is the count of *included* runs, stated next to the count attempted.

---

## 8. Data layout and immutability

```
docs/evidence/p4-raw/<block>/<cell-id>/metrics.csv                 (immutable)
docs/evidence/p4-raw/<block>/<cell-id>/metrics.csv.metadata.json   (immutable)
docs/evidence/p4-raw/<block>/<cell-id>/stdout.log, stderr.log      (immutable)
docs/evidence/p4-raw/<block>/index.csv                             (immutable)
docs/evidence/p4-raw/<block>/raw-manifest.csv                      (SHA-256, bytes, rows)

docs/evidence/p4-aggregate/...                                     (derived, regenerable)
```

- The raw tree is **written once**. The runner refuses to write a raw path that
  already exists, and refuses any output path that aliases a raw path — the two
  guards `scripts/p3_acceptance.ps1` already implements.
- Aggregation reads the raw tree and writes only under `p4-aggregate/`. It never
  opens a raw file for writing.
- `.gitattributes` already marks `docs/evidence/**` as `-text` (commit
  `5b9834d`), so raw bytes and their pinned hashes survive a checkout on any
  platform.

### 8.1 Volume, and what is committed

At 0.25 s cadence a 220 s run yields 881 rows ≈ 176 KB. 3 096 runs ≈ **490 MB**.
That does not belong in the git history.

Committed to git:

- every `index.csv` and `raw-manifest.csv` (SHA-256 of every raw file),
- every `metrics.csv.metadata.json` — small, and carrying the commit, command
  line, toolchain and hardware manifest,
- the per-run summary CSV (one row per run) produced by the aggregator,
- the aggregate CSVs and the evidence record.

The full raw set stays on disk, hashed by `raw-manifest.csv`, and is deposited
with the Zenodo release referenced by the Data Availability Statement. Every
manuscript number remains traceable to a named raw CSV and its hash.
This was flagged in Section 11 and approved on 2026-08-30; the alternative,
Git LFS, was declined.

---

## 9. Wall-time budget

Written down **before** the campaign runs, as the roadmap requires.

### 9.1 Cost model and its provenance

Fitted to recorded evidence only:

- **CPU**, from the P1 end-to-end Release aggregates (N=100 → 0.1364 ms/tick,
  N=1000 → 1.6452 ms/tick, `out/p1-cpu-end-to-end-release.csv`) and the P3
  acceptance wall times (N=2000 → 2.84 ms/tick, N=10000 → 13.75 ms/tick):

  **`t_cpu(N) = 0.30 + 1.35e-3 · N` ms per 0.020 s tick**

- **CUDA**, from the P3 acceptance wall times (N=2000 → 0.514 ms/tick,
  N=10000 → 1.04 ms/tick):

  **`t_gpu(N) = 0.38 + 6.6e-5 · N` ms per 0.020 s tick**

The P3 record states explicitly that its wall times are not a performance
result. They are used here **only to size a schedule** and are never quoted as
performance. The fit is deliberately conservative at small N, where it
over-estimates the N=100 CPU cost by about 3× and the absolute cost is
negligible.

Overheads applied: **+15% on GPU** for the per-sample `synchronized_state()`
readback that `--metrics` forces, **+5% on CPU**, and **+2.0 s per process** for
startup and environment-pack load. All three are checked by Block 0.

### 9.2 Per-run cost (H = 220 s → 11 000 ticks)

| N | GPU t/tick | GPU per run | CPU t/tick | CPU per run |
|---:|---:|---:|---:|---:|
| 100 | 0.387 ms | 6.9 s | 0.435 ms | 7.0 s |
| 500 | 0.413 ms | 7.2 s | 0.975 ms | 13.3 s |
| 1 000 | 0.446 ms | 7.6 s | 1.650 ms | 21.1 s |
| 2 000 | 0.512 ms | 8.5 s | 3.000 ms | 36.7 s |
| 5 000 | 0.710 ms | 11.0 s | 7.050 ms | 83.4 s |
| 10 000 | 1.040 ms | 15.2 s | 13.800 ms | 161.0 s |
| **Σ over all six N** | | **56.4 s** | | **322.5 s** |

### 9.3 Budget per block

| Block | Runs | Arithmetic | Estimate |
|---|---:|---|---:|
| **E** parity | 4 | 4 × ~15 s | **0.02 h** |
| **0** calibration | 12 | 56.4 + 322.5 s | **0.11 h** |
| **A** CPU scalability | 60 | 10 seeds × 322.5 s | **0.90 h** |
| **B** ablation | 1 800 | 2 scenarios × 5 controllers × 30 seeds × 56.4 s | **4.70 h** |
| **C** density (sparse) | 900 | 5 × 30 × 56.4 s | **2.35 h** |
| **D** throughput | 320 | benchmark 0.05 h + telemetry 0.30 h | **0.35 h** |
| | | **Subtotal** | **8.43 h** |
| | | **× 1.5 contingency** | **12.6 h** |

**Total budget: ≈ 12.6 h of wall time on the primary machine**, in six
independently completable blocks.

The contingency covers three things: the `dense` configuration raising per-tick
neighbour work above the model — which is fitted at default spacing and is the
largest single risk — readback overhead above +15%, and refit error at N = 500
and N = 5 000, where there is no anchor point.

**Why all-pairs is not a mission axis.** All-pairs control is O(N²).
Extrapolating from the grid cost at roughly 2 ns per pair, a single N = 2 000
all-pairs mission run costs ≈ 36 min and a 10-repeat cell ≈ 6 h — more than the
whole rest of the campaign, for one cell. Block D measures it at benchmark
horizons instead, where the same question is answered in minutes.

### 9.4 Staging and the halt rule

Blocks run in the order **E → 0 → A → B → C → D**, each committing its raw data
before the next starts, exactly as `scripts/p3_acceptance.ps1` stages its large
cells behind `-ContinueLarge` and `-MaximumN`.

- **Block E is a gate.** Any parity failure halts the campaign and is reported.
- **Block 0 is a budget check.** If measured per-run wall time exceeds this
  model by more than **1.5×** on any cell, the campaign **stops** and is
  re-planned with the user. It may never adjust a criterion, a bound, a seed
  set, or a statistical method.
- **Per-run wall-clock limit: 8 × the modelled per-run cost, minimum 60 s.**
  Exceeding it kills the process and records `timeout` (Section 7).
- Each block is completable on its own. A halt after any block leaves a
  self-contained, fully analysable data set rather than a half-finished matrix.

---

## 10. Definition of done, mapped to evidence

| Requirement | Where it is discharged |
|---|---|
| `--controller` reaches `drone-sim`, with a test per ablation proving inertness, on both backends | §2.2; tests added by the implementation plan |
| At least one non-default ablation passes CPU/CUDA parity | §2.3 — all four do, against unchanged P3 bounds |
| `run_experiments.ps1` carries the controller axis and refuses to overwrite raw evidence | §5.1, §8 |
| Success criteria for two primary scenarios and one density/stress scenario | §4.1, §4.2 |
| Core matrix run with ≥10 repeats, 30 seeds where stochastic; budget written first | §5.2, §5.3, §9 |
| Aggregation writes separate files, with confidence intervals and repeat counts | §6, §8 |
| Every failed, timed-out or skipped cell in the record | §7 |
| Evidence record naming source CSVs, manifest, statistical method, limitations | To be written as `docs/evidence/p4-ablation-campaign.md` |
| `dev` and `windows-cuda` pass; no tag; only intentional changes | Baselines confirmed at 225/225 and 257/257 |

### Limitations to carry into the manuscript

1. **Single machine.** Everything is from `docs/evidence/p0-baseline.md`. The
   second-GPU crossover subset is **not available** and is stated as such
   unless a second GPU is genuinely used.
2. **C16.** These are ablations of one APF family, not baseline algorithms.
3. **C17.** No figure may contain `assets/` content; all P4 figures plot CSV
   data.
4. **C15.** Collision statistics name their threshold, and P3's scale
   limitation carries over: CPU/CUDA crash parity rests on semantic fixtures,
   not on the scale cells.
5. **Density is a configuration, not a scenario** (§3), and the default shipped
   spacing makes large-N swarms non-interacting. Any claim about behaviour at
   N = 10 000 must state which spacing produced it.
6. **Obstacle coverage falls with N** (§3.2). Obstacle-term ablation effects at
   large N are diluted, and the `p2-v1` schema cannot support a per-agent
   restricted analysis.
7. **No sensor or estimation layer.** The controller consumes exact state; no
   measurement noise, quantization, or estimation delay is modelled.
8. **Throughput is new evidence** (§6.4) and does not validate C11's N=1,250.

---

## 11. Decisions taken before implementation

All five were approved as proposed on 2026-08-30.

1. **Density/stress scenario as a configuration.** §4.1 defines it as `patrol`
   at pinned 6.0 m spacing with N ≥ 2 000, not as a new scenario script,
   because §3 shows no existing script varies density and the roadmap forbids
   new scenarios from delaying the core matrix. The alternative is `orbit`,
   which costs 2.2× the horizon (480 s) and whose `circle` step auto-expands
   its radius with N, so it would need the same spacing override anyway.
2. **All-pairs as a throughput axis only** (§5.3, §9.3), not a mission axis.
   This is narrower than a literal reading of "grid vs all-pairs" in the
   roadmap's axis list, and the roadmap requires asking before reducing the
   matrix. The alternative costs ≈ 6 h per cell.
3. **Zero-copy vs host readback.** In a headless run there is no renderer, so
   the CUDA→OpenGL zero-copy path (claim C3, evidenced by R3/R11) cannot be
   exercised. The measurable headless equivalent is the readback the metrics
   sampler forces, which is identical to the telemetry on/off axis. P4 measures
   that and cites the existing R3/R11 evidence for renderer zero-copy rather
   than re-running the renderer. Quality presets are likewise renderer-only and
   are cited from the existing `docs/evidence/r7-msaa-*.csv` and
   `docs/evidence/r11-high-cuda-2000.csv`.
4. **Raw data volume** (§8.1): ≈ 490 MB. The proposal is to commit manifests,
   metadata, summaries and aggregates, and to deposit the full raw set with the
   release. The alternative is Git LFS.
5. **Two new CLI options** — `--controller` and `--formation-spacing`. No other
   production code change is proposed: no renderer change, no kernel change, no
   tolerance change, and no change to the seed-42 layout.

# Collision and separation semantics

**Status:** Day 1 (P0) · **Baseline commit:** `0ed38a2`

This document exists because the repository has carried an open Phase 0 item
about `collision_radius` since 2026-08-01. That item is now **closed by
separating the concepts, not by changing the runtime value.** The configured
value is unchanged: `collision_radius = 0.3F` in `src/core/config.hpp`.

Three distinct quantities are used in this project. They are not
interchangeable, and no reported number may be quoted without naming which one
produced it.

## 1. Legacy crash trigger — 0.3 m, centre to centre

**Definition.** In `src/sim/crash.cpp`, two drones that are both un-crashed at
the start of a tick are both marked crashed when

```
dx² + dy² + dz² < collision_radius²      with collision_radius = 0.3 m
```

The comparison is strict (`<`), the distance is **centre to centre**, and the
radius is **not** doubled: the value 0.3 m is the whole pair threshold, not a
per-vehicle radius.

**Provenance.** 0.3 m is the value configured by the retired Python oracle. The
native port preserves it so that the golden-trace fixtures keep one unambiguous
reference. `docs/cpp-port-notes.md` records that the source test suite contained
tests that described a 1.0 m crash sphere while placing pairs 0.5 m apart, and
that the induced cascade trace uses 0.1 m separation.

**Terminology.** Call this the **less-sensitive legacy trigger**. Because 0.3 m
is smaller than the geometry-derived contact threshold in section 2, it will
**undercount** geometry-derived contacts: pairs that are closer than their
combined vehicle extent but farther apart than 0.3 m are not counted. Do not
call it "permissive", "lenient", or "conservative" — those words are ambiguous
about direction. It is less sensitive, and it undercounts.

**About the retired 1.0 m value.** No source evidence for its origin exists in
this repository. Do not attribute it to rotor wash, downwash, a safety bubble,
or any other physical mechanism. The only defensible statement is that the
retired tests used 1.0 m and that the configuration used 0.3 m.

## 2. Conservative contact threshold — 0.654 m, configuration-derived

**Definition.** From `src/core/config.hpp`:

```
arm_length     = 0.2   m
prop_diameter  = 0.254 m

circumscribed vehicle radius ≈ arm_length + prop_diameter / 2
                             = 0.2 + 0.127 = 0.327 m

pair contact threshold       ≈ 2 × 0.327 = 0.654 m
```

**What this is.** A conservative, configuration-derived approximation of the
centre-to-centre distance at which two vehicles' circumscribed discs would
touch.

**What this is not.** It is **not** an exact physical contact distance. Deriving
one would require validating vehicle orientation and the real mesh geometry
against the configuration, which has not been done. Two specific gaps:

- The simulation state carries `roll` and `pitch` as a cosmetic first-order
  filter output and never assigns `yaw`, so the vehicle's actual swept extent
  as a function of attitude is not modelled.
- The rendered `quadcopter.glb` mesh has not been measured against
  `arm_length` and `prop_diameter`; the manifest applies a `0.003` display
  scale that is a rendering concern, not a physical one.

Because the disc is circumscribed rather than fitted, the threshold is
conservative in the sense that it fires at or before true geometric contact for
a level vehicle. Do not upgrade it to "the physical contact distance".

## 3. Separation warning — 2.0 m, operational

`OperationsMonitor` (`src/control/operations_monitor.hpp`) uses
`separation_warning_distance = 2.0F` to count `separation_warning_pairs` and to
emit bounded `separation_warning` events. This is an **operator-facing advisory
threshold** with no relationship to either quantity above. It never marks a
drone crashed and never affects simulation state.

## 4. Summary

| Concept | Value | Compared against | Effect on simulation state | Where |
|---|---:|---|---|---|
| Legacy crash trigger | 0.3 m | centre-to-centre distance, strict `<` | Marks both drones crashed, disarms, zeroes velocity and motors | `src/sim/crash.cpp` |
| Conservative contact threshold | 0.654 m | centre-to-centre distance | None — analysis only | Derived from `src/core/config.hpp` |
| Separation warning | 2.0 m | centre-to-centre distance | None — telemetry and events only | `src/control/operations_monitor.hpp` |

## 5. Consequences for the manuscript

- Any collision figure must state which threshold produced it.
- From P2 onward the metrics export reports **two separate counters**:
  - `legacy_crash_events` — events produced by the 0.3 m trigger; this is the
    only counter that corresponds to state actually changing in the simulation;
  - `conservative_contact_events` — events produced by evaluating the 0.654 m
    threshold on the same trajectories; this is an offline analysis counter and
    does not disarm or crash anything.
- Reporting only one of the two, or summing them, is not permitted.
- The gap between the two counters is itself a reportable quantity: it measures
  how much the legacy trigger undercounts relative to vehicle geometry.

## 6. What was deliberately not changed

`collision_radius` keeps its runtime value of 0.3 m. Changing it would
invalidate every committed golden-trace fixture and every crash statistic
recorded in the R0–R11 evidence set. The Phase 0 conflict is therefore closed
as **semantically separated without changing the legacy value**, and the
correction, if one is ever wanted, belongs to a future phase with a fixture
regeneration plan.

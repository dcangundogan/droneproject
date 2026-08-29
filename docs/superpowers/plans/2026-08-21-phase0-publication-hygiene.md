# Day 1 — Publication Accuracy and Clean Baseline Implementation Plan

> This is the first day of the seven-day MDPI sprint. The only intended
> source-level behavior change is removing dead sensor configuration fields
> from active C++ code. Do not modify Renderer R11.

**Goal:** Before Day 2 measurement work begins, close repository identity,
licensing, provenance, claim wording, collision semantics, and clean-baseline
issues.

**Roadmap:**
`docs/superpowers/plans/2026-08-21-mdpi-drones-2026-roadmap.md`

---

## Global rules

- Never automatically stash, commit, revert, or overwrite existing user changes.
- Do not write a definitive copyright owner, publication email, GitHub URL, or
  MIT license selection until the user confirms it.
- Do not modify golden fixtures or their historical JSON metadata.
- Do not use the phrase “bit-exact simulation/golden traces.”
- Do not claim unified CPU/CUDA control before the CUDA-parity gate passes.
- Use PowerShell commands for Windows execution steps.
- Do not create a release tag on Day 1. Tag only after Day 7 verification.

---

## Task 0 — Baseline and ownership check

- [ ] Run `git status --short` and `git diff --stat`.
- [ ] Inventory existing user changes and keep them out of unrelated task commits.
- [ ] Inspect commit authors with:

```powershell
git log --format="%an <%ae>" | Sort-Object -Unique
```

- [ ] Inspect the publication repository URL with `git remote -v`.
- [ ] Obtain four confirmed values from the user: license selection, copyright
  holder, publication email, and repository URL.
- [ ] Run the developer and Windows CUDA baseline test matrices. Record the
  commands, commit, and test counts in `docs/evidence/p0-baseline.md`.

**Stop condition:** If code or asset rights are uncertain, a root `LICENSE` may
cover confirmed project-owned code only, but its scope must be explicit. Do not
silently place unknown assets under MIT.

---

## Task 1 — LICENSE and asset provenance

### LICENSE

- [ ] If the user confirms MIT, add the standard, unmodified MIT text as `LICENSE`.
- [ ] Use the confirmed copyright name and year.
- [ ] Distinguish the project code license from asset and third-party licenses in README.

### Asset inventory

Create the inventory with PowerShell:

```powershell
Get-ChildItem assets -Recurse -File |
  Where-Object { $_.Extension -in '.glb','.gltf','.hdr','.jpg','.png' } |
  Select-Object FullName,Length

git log --oneline --diff-filter=A -- assets
```

- [ ] Create `docs/asset-licenses.md`.
- [ ] Record source, creator, license, attribution requirement, and status for every asset.
- [ ] Do not publish an unverifiable asset as `UNKNOWN`. Mark it `REPLACE` or
  `DO-NOT-USE-IN-PAPER`.
- [ ] Do not guess third-party dependency licenses. Verify each one from the
  pinned dependency's LICENSE file or official repository.

**Acceptance:** Every asset visible in a paper figure has confirmed
redistribution and publication rights.

---

## Task 2 — CITATION.cff and claims ledger

### `docs/paper-claims.md`

Create a claims ledger with the following columns and initial rows:

| ID | Claim | Status | Evidence | Allowed manuscript wording |
|---|---|---|---|---|
| C1 | Python reference agreement | Available | golden tests + tolerances | numerically verified |
| C2 | PCG64 workload initialization | Available | workload unit test | byte-for-byte for workload only |
| C3 | 10k CUDA–GL live rendering | Available | R3 evidence | limited to measured hardware |
| C4 | 2k operational telemetry | Available | R10/R11 evidence | inspection/telemetry |
| C5 | 10k closed-loop CUDA GCS | P3-gated | P3 evidence | prohibited until the gate passes |
| C6 | High-fidelity flight model | Unavailable | — | do not use |

### CITATION.cff

- [ ] Use the CFF 1.2.0 schema.
- [ ] Base the title and abstract only on currently available C1–C4 claims.
- [ ] Use this provisional title:
  `Paralleldrone Native: a native CPU/CUDA infrastructure for large-scale UAV multi-agent simulation and visualization`.
- [ ] Do not write `bit-exact golden-trace determinism` in the abstract.
- [ ] Do not describe closed-loop CUDA control as complete before the parity gate.
- [ ] Use confirmed real values for `repository-code`, author, email, and license.
- [ ] Until the release tag exists, omit `version`, `date-released`, and `doi`,
  or add them only on release day. Never use fake values.
- [ ] Validate the file with a CFF validator. A generic YAML parse checks syntax
  only and is not CFF schema validation.

---

## Task 3 — Document collision semantics accurately

### Locked facts

- `collision_radius = 0.3 m` is the current center-to-center legacy crash trigger.
- `arm_length + prop_diameter/2 = 0.327 m` is a configuration-derived
  circumscribed vehicle-radius approximation.
- `2 × 0.327 = 0.654 m` is not an exact physical contact distance unless vehicle
  orientation and the real mesh/config geometry are validated. Treat it as a
  conservative geometry-derived contact threshold.
- Do not invent rotor-wash or other physical justification for the retired
  tests' 1.0 m value without source evidence.

### Tasks

- [ ] Create `docs/collision-model.md` and distinguish three concepts: legacy
  crash trigger, conservative contact threshold, and separation warning.
- [ ] Add a short comment above `collision_radius` in `src/core/config.hpp`; do
  not change its value.
- [ ] Add a test to `tests/test_crash.cpp` pinning the existing 0.3 semantics and
  the configuration-derived 0.654 approximation.
- [ ] State that P2 exports two separate metrics:
  `legacy_crash_events` and `conservative_contact_events`.
- [ ] Close the open item in `docs/cpp-port-notes.md` as “semantically separated
  without changing the legacy value.”

**Terminology:** Because the 0.3 m trigger is smaller, it may undercount
geometry-derived contacts. Avoid ambiguous words such as “permissive”; call it
a “less-sensitive legacy trigger.”

---

## Task 4 — Remove dead sensor configuration from active C++ code

First inspect the real references:

```powershell
rg -n "enable_sensors|gps_noise_std|gps_update_rate|imu_noise_std" `
  src bench tests -g "*.cpp" -g "*.hpp"
```

Do not expect only `config.hpp`. At minimum, assignments may exist in
`simulation.cpp` and test setup code.

- [ ] Remove the four fields from `SimulationConfig`.
- [ ] Remove now-meaningless C++ assignments such as `config.enable_sensors = false`.
- [ ] Preserve historical oracle metadata in golden-fixture JSON files.
- [ ] Add a short, accurate config comment: the controller consumes exact state;
  no sensor or estimation layer is modelled.
- [ ] Confirm that the names are absent from active C++ sources:

```powershell
rg -n "enable_sensors|gps_noise_std|gps_update_rate|imu_noise_std" `
  src bench tests -g "*.cpp" -g "*.hpp"
```

- [ ] Run developer and CUDA test matrices.

---

## Task 5 — Correct README claims

- [ ] Preserve the current README rewrite as an existing user change and review
  it deliberately.
- [ ] Correct the architecture diagram to show the two current paths: the CPU
  authoritative `Simulation` and the CUDA `ISwarmBackend` path.
- [ ] Preserve the current statement that state-changing GCS commands are
  unavailable on CUDA.
- [ ] State that R11 is complete and link the correct evidence.
- [ ] Replace “bit-exact golden trace” wording with numerical parity/tolerance wording.
- [ ] Do not hide yaw and health limitations.
- [ ] Add links for licensing, citation, data/evidence, and limitations.
- [ ] If the P3 GO gate passes, update the architecture and CUDA command
  limitation separately on Day 5. Do not write future functionality as if it
  already exists on Day 1.

---

## Task 6 — Day 1 acceptance

- [ ] `LICENSE` and `CITATION.cff` contain confirmed information.
- [ ] Every asset intended for a paper figure has completed provenance.
- [ ] `docs/paper-claims.md` connects every primary claim to evidence.
- [ ] The collision document contains no speculative physics claim.
- [ ] No dead sensor fields remain in active C++ sources; fixture metadata remains intact.
- [ ] README accurately shows the current CPU/CUDA split.
- [ ] Developer test matrix passes.
- [ ] Windows CUDA test matrix passes.
- [ ] R11 evidence files are unchanged.
- [ ] `docs/evidence/p0-publication-hygiene.md` records commands, test counts,
  and known open issues.
- [ ] No release tag has been created.

## Transition to Day 2

After P0 acceptance passes, execute P1 from the roadmap: separate the backend
microbenchmark from the real end-to-end simulation benchmark and add RTF
measurement infrastructure.

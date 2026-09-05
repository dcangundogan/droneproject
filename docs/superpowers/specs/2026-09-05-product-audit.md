# Product audit — Paralleldrone Native

**Date:** 2026-09-05 · **Audited commit:** `da62c6f` (`main`, working tree dirty:
`paper/proceedings/*`, untracked `docs/*poster*`, `docs/product-audit-*.md`, `tmp/`)
· **Machine:** Windows 11 Pro 10.0.26200, Ryzen 7 7840HS, 31.3 GiB, RTX 4070
Laptop (driver 616.56), CUDA 12.9, MSVC 19.44, CMake 3.29.2
· **Role:** external technical due diligence. Read-only on production code.

Evidence produced by this audit lives in the untracked `tmp/audit/`. Screenshot
paths below are relative to the repository root.

---

## 1. Verdict

The single most damaging finding is that **the README describes an architecture
this product no longer has, in the direction that destroys the sale.** It states
that selecting CUDA "never constructs a `Simulation`", that the CUDA path has "no
obstacle SDF avoidance, formations, missions, crash detection, or state-changing
commands", and that CPU control and CUDA scale "are separate experiments and must
not be reported as one run." At `da62c6f` the first is false in source and the
rest collapse with it: `src/render/live/source.cpp:20-24` builds one `Simulation`
for both backends, and I landed a 300-drone swarm through the GCS on
`--backend gpu` (`tmp/audit/28-gpu-after-land.png`), with crash detection
visibly running on that path. Persona A — who is explicitly looking for an
overstatement — will instead find the product's flagship capability disclaimed by
its own front page, conclude the documentation is not maintained, and stop
trusting the evidence tree behind it. That tree is the best thing here.

Underneath that, the operator product is not ready for Persona B. There is no
abort, no cancel and no confirmation anywhere in the command pipeline
(`src/control/command_center.hpp` has no cancel API); commands execute strictly
one at a time behind 30–60 s completion gates, so "stop" queues behind the
mistake. A subset of the swarm can only be selected one drone per click
(`src/render/gcs_panel.cpp:429-430`). At 10,000 drones the tactical map is a
solid field of dots (`tmp/audit/26-gpu-10000.png`). And the Turkish
natural-language layer that is the whole differentiation thesis cannot render a
Turkish character today: the UI loads `AddFontDefault()`
(`src/render/hud.cpp:586`), whose glyph range stops before `ğ`, `ı`, `ş`.

If a customer evaluated this next week: Persona C buys, Persona A walks away over
the documentation, Persona B never completes task 2.

---

## 2. What works

Specific, and short on purpose.

- **It builds and the tests pass, exactly as documented.** `ctest --preset dev`
  → **246/246 passed** in 116.5 s; `ctest --preset windows-cuda` → **283/283
  passed** in 41.4 s (`tmp/audit/ctest-dev.log`, `tmp/audit/ctest-cuda.log`).
  These match `docs/reproduce.md` §3 exactly, including its corrected 283 figure.
- **The renderer is genuinely fast and looks finished.** 10,000 CUDA drones with
  the High preset ran at 172 FPS, frame CPU p99 4.30 ms
  (`tmp/audit/26-gpu-10000.png`). Assets are present via LFS and render
  correctly.
- **`docs/reproduce.md` is the best artefact in the repository.** It states which
  steps were executed versus desk-checked, corrects its own earlier draft in
  place, and warns about the immutable-evidence guard before you hit it. I
  re-ran step 7 (`python paper\tools\p5_figures.py`) — eight vector PDFs
  regenerated in **5.9 s**, exit 0, from committed CSVs only
  (`tmp/audit/figures/`). I spot-verified the manifest: `docs/evidence/` has
  exactly 4,280 tracked files and 73 CSVs, and
  `p2-sample/aggregate.csv` hashes to `A9FF17F5…DC732`, 12,031 bytes — the
  values `docs/data-manifest.md` §3.5 records.
- **The limitation ledger is honest where it is current.** `docs/paper-claims.md`
  refuses to let C6, C13, C14, C16 and C17 be written at all, and the code
  matches: the drone inspector prints "Heading unavailable (yaw is not modelled)"
  and "Health unavailable (not modelled)" rather than a fabricated number
  (`src/render/hud.cpp:336-341`). This is rarer than it should be.
- **Repository hygiene is clean.** `git ls-files` reports zero tracked files
  under `out/`, `cmake-build-*/`, `logs/` or `tmp/`; the pack is 5.87 MiB.
- **The CUDA-absent path fails clearly.** The CPU-only build refuses
  `--backend gpu` with "CUDA backend requested, but this build has
  DRONE_ENABLE_CUDA=OFF" and exits 2. A missing replay file gives
  "ReplaySource: cannot read '…'". Both are actionable.

---

## 3. Findings, ranked

### F1 — There is no abort, cancel, or confirmation anywhere in the command pipeline

**Blocker · Persona B (safety), Persona A (evaluation)**

Evidence: `src/control/command_center.hpp` declares `issue`, `issue_sequence`,
`tick`, `history`, `groups` — and no cancel, abort, or clear. `CommandCenter`
holds a single `active_` command and a FIFO `pending_` deque bounded at
`maximum_pending = 64` (`command_center.hpp:73`); `tick()` promotes the next
command only after the current one reaches its gate, times out at
`timeout = 30.0` s (`command_center.hpp:105`, 60 s for formations,
`command_center.cpp:145`), or fails. `GcsPanel::issue`
(`src/render/gcs_panel.cpp:123-139`) calls `live->issue_command` directly on the
button press — no dialog, no second step. I clicked **EXECUTE MISSION** and it
dispatched immediately (`tmp/audit/20-execute-mission.png`).

Consequence, in Persona B's words: *"I told 2,000 drones to go to the wrong
coordinate. The only stop button on this screen is 'Hold', and 'Hold' gets in
line behind the order I am trying to stop. How long is that line?"* Worst case
the queue holds 64 commands ahead of it.

Direction: give `CommandCenter` a pre-emptive `abort()` that clears `pending_`
and forces the active command to a terminal state, wire it to one always-visible
control that is not in a dropdown section, and require confirmation on commands
whose target resolves to more than one drone.

### F2 — The README describes a CPU/CUDA split the code no longer has

**Blocker · Persona A**

Evidence — README says (Architecture): *"selecting CUDA drives an
`ISwarmBackend` directly and never constructs a `Simulation`"*, and (Known
limitations): *"CPU/CUDA feature parity: Not unified. The CUDA path has no
obstacle SDF avoidance, formations, missions, crash detection, or state-changing
commands."* Against the code:

- `src/render/live/source.cpp:20-24` — `LiveSource` unconditionally constructs
  `Simulation(count, backend, NeighborSearch::spatial_grid)`, with the comment
  *"One authoritative full-model facade for both backends … execution no longer
  forks."*
- `LiveSource::commands_available()` returns `simulation_ != nullptr`
  (`src/render/live/source.hpp:41-43`) — i.e. always true in live mode,
  regardless of backend.
- Verified live: `drone-view --live --backend gpu --drones 300`, GCS → SWARM →
  **Land**. Telemetry then reads `Average altitude 0.01 m`
  (`tmp/audit/28-gpu-after-land.png`). State-changing commands work on CUDA.
- The README's own claim that CUDA-live "make[s] unsupported command buttons
  explicitly inactive" is also false: they are live and clickable
  (`tmp/audit/zoom-gpu-swarm.png`, `tmp/audit/zoom-07-gpu-after-takeoff.png`).
- Crash detection runs on CUDA too: the active count fell from 500 to 474 in
  13 s on `--backend gpu` (`tmp/audit/zoom-27.png`).

Formations, missions and obstacle-SDF avoidance on the CUDA path I did **not**
drive live (see §6); they follow from the same single-`Simulation` construction
and from `docs/evidence/p3-cuda-parity.md`, whose `patrol` cells include two
spherical obstacles. Two of the README's four statements are directly falsified
by observation; the architecture statement all four rest on is falsified in
source.

Consequence: *"Their front page tells me the thing I am buying doesn't exist.
Either the docs are abandoned or the claim of parity elsewhere is the lie. I
can't tell which, so I have to assume the worse one."*

Direction: rewrite the Architecture section and the parity row of Known
limitations against `LiveSource`, and delete the now-unreachable UI strings named
in F17 in the same change so code and prose stop disagreeing.

### F3 — `--websocket` binds every network interface, unauthenticated, while the README says localhost

**Blocker · Persona A (defence), data governance**

Evidence: `src/app/main.cpp:75` constructs
`drone::net::UnifiedWebSocketServer publisher("0.0.0.0", options.websocket_port, …)`.
The host is a string literal; only the port is configurable (`--ws-port`,
`src/app/options.hpp:32-33`). `grep -niE "auth|token|tls|ssl|wss" src/net/*.cpp`
returns nothing. README states: *"The server listens on `ws://localhost:8767`."*

Consequence: *"On the exercise LAN, anyone who can reach the workstation gets the
full swarm state and the scenario's obstacle geometry, with no credential. I
cannot put that on our network, and the documentation told me it was
loopback-only."*

Direction: default the bind to `127.0.0.1`, add an explicit
`--websocket-host` opt-in for anything wider, and say in the README what the
stream contains.

### F4 — A subset of the swarm can only be selected one drone at a time

**Major · Persona B (task 2 fails)**

Evidence: the tactical map's only selection path is a single pick —
`const auto picked = tactical_map.pick(normalized_x, normalized_y); if (picked.has_value()) selection.select_only(*picked);`
(`src/render/gcs_panel.cpp:429-430`). There is no marquee, lasso, radius or
"select all within" anywhere in `src/render/gcs_panel.cpp`,
`src/render/tactical_map_model.cpp` or `src/render/tactical_map_renderer.cpp`.
Verified: with the map in "Select drones" mode I dragged a box across a dense
cluster of 200 drones; the Overview then read `Selected 1`
(`tmp/audit/24-map-select-drag.png`, `tmp/audit/zoom-25.png`). The only other
route is the HUD drone list, navigated one row at a time with the arrow keys
(README, Renderer controls).

Consequence: *"Send twenty drones to the north block and keep the rest on the
perimeter" requires twenty clicks, then Create group, then Assign selection, then
Select group, then switch section, then set Target — with fire moving.*

Direction: box-select on the tactical map writing into the existing
`SelectionState`, plus a "select within radius of this point" that the future
language layer can target directly.

### F5 — Commands are strictly serial, so one order blocks every other order

**Major · Persona B, Persona A**

Evidence: `CommandCenter::tick` (`src/control/command_center.cpp:245-286`)
promotes `pending_.front()` into a single `std::optional active_` and does not
promote another until `finish()` clears it. Formation commands carry a 60 s
timeout, everything else 30 s.

Consequence: the persona task "send *part* of the swarm somewhere while the rest
keeps doing its job" is not slow, it is architecturally unavailable — group B's
move waits for group A's gate. This is also the mechanism behind F1: an
emergency "hold" is just another queue entry.

Direction: track one in-flight command per disjoint target set rather than one
globally, and give a pre-empting command class that jumps the queue.

### F6 — Out of the box the swarm silently loses 5–10% of its drones in the first 20 seconds

**Major · Persona B, Persona A**

Evidence: `LiveSource`'s constructor immediately issues `takeoff` and
`set_waypoint(80, 80, altitude)` to every drone
(`src/render/live/source.cpp:22-23`), so the whole swarm converges on one point.
Measured on a stock launch:

| Run | t | Telemetry |
|---|---|---|
| `--backend cpu --drones 200` | 51.7 s | `190 active / 200 total`, min separation 1.885 m (`tmp/audit/zoom-14.png`) |
| `--backend gpu --drones 500` | 13.4 s | `474 active / 500 total`, min separation 0.940 m (`tmp/audit/zoom-27.png`) |
| `--backend gpu --drones 300` (after Land) | 18.4 s | `270 active / 300 total`, min separation 0.364 m (`tmp/audit/zoom-28.png`) |

Nothing on screen says *why* the count dropped, and the number itself is
ambiguous: `collect_telemetry` counts a drone as inactive if it is crashed **or**
not armed (`src/control/operations_monitor.cpp:47`), so "190 active / 200 total"
does not distinguish a lost aircraft from one that never launched. I scrolled the
CPU run's event stream back to t = 5.48 s across all 50 entries it held and found
no crash or crash-cluster line anywhere in it
(`tmp/audit/zoom-15.png`, `tmp/audit/zoom-16.png`) — see F7 for why.

Consequence: *"I have lost thirty aircraft and the software's only comment is a
smaller number."* For Persona A this is worse — it is the default demo, and it
demonstrates the collision model failing at the density the product is sold at.

Direction: separate "did not arm" from "crashed" in the telemetry line, make the
delta clickable through to the responsible events, and reconsider whether a
single shared waypoint is the right first thing the product does.

### F7 — The event stream is drowned by separation warnings, so crashes and command failures are unfindable

**Major · Persona B (task 4 fails)**

Evidence: `OperationsMonitor::collect_separation_event`
(`src/control/operations_monitor.cpp:204-212`) emits a `separation_warning`
every 2 s for as long as any pair is inside 2.0 m, into the same
`BoundedEventLog` of `maximum_events = 256` that carries crashes, gate
completions, command failures and timeouts. In a stock 2,000-drone CUDA run the
panel read `Bounded stream 130 / 256` with **every visible entry** a separation
warning (`tmp/audit/zoom-10.png`); scrolling a 200-drone CPU run back to
t = 5.48 s found nothing but separation warnings
(`tmp/audit/zoom-15.png`, `tmp/audit/zoom-16.png`), even though 10 drones had
been lost in that window. Crashes above 8 in one 0.25 s tick collapse into a
single "Crash cluster" line (`operations_monitor.cpp:135-139`), which is then
evicted like any other.

Consequence: the answer to "is the swarm healthy right now?" in under five
seconds is a wall of identical red text that is true, constant, and useless.

Direction: rate-limit or fold repeated separation warnings into one live
counter rather than a stream entry, and give crashes and command failures their
own non-evictable lane.

### F8 — The tactical map is unreadable at the drone counts the product is sold at

**Major · Persona B, Persona A**

Evidence: `tmp/audit/26-gpu-10000.png` — at 10,000 drones the map fills edge to
edge with markers; the orange obstacle footprints are barely separable from the
swarm, and no structure, grouping or density is legible. Compare the same panel
at 200 drones (`tmp/audit/zoom-19.png`), which reads fine. The commercial claim
is 5,000–10,000+ UAVs.

Consequence: *"At the scale you are selling me, your situational-awareness
display is a blue rectangle."*

Direction: density binning or cluster glyphs above a threshold, with group and
alert colouring surviving the aggregation.

### F9 — The Turkish natural-language layer cannot render a Turkish character today

**Major · the stated differentiator, Persona B**

Evidence: the UI initialises fonts with `io.Fonts->AddFontDefault(&font_config)`
(`src/render/hud.cpp:584-586`) and never sets a glyph range. ImGui's default
face covers Basic Latin and Latin-1 Supplement; `ğ Ğ ı İ ş Ş` (U+011E/011F,
U+0130/0131, U+015E/015F) are Latin Extended-A and are outside it. Separately,
`grep -rniE "locale|i18n|gettext|translat" src/` finds no localisation
machinery, and the two operator-facing files alone contain **212** distinct
hard-coded English string literals passed inline to ImGui calls
(`src/render/gcs_panel.cpp`, `src/render/hud.cpp`). There is also no
geographic frame anywhere in `src/` — no latitude, longitude, CRS or landmark
vocabulary — so a Turkish sentence has no nouns to bind to except raw metres.

Consequence: this is not a translation backlog. It is three missing structures —
a font with a Turkish glyph range, a string table with stable identifiers, and a
place-name/coordinate model — before the first sentence can be parsed *or*
displayed.

Direction: ship a font with the Latin Extended-A range and route every
user-visible string through an identifier before the language work starts;
decide the coordinate frame (local metres versus georeferenced) first, because
it determines what a sentence can name.

### F10 — Switching an environment pack re-commands the whole swarm outside the queue, gate, history and recorder

**Major · Persona B (safety), Persona A (reproducibility)**

Evidence: choosing a pack in Render Settings reaches
`Renderer::set_live_source` / the swap path
(`src/render/renderer.cpp:161`, `:238`), which calls
`live_source_->set_default_altitude(...)`. That function calls
`simulation_->takeoff(default_altitude_)` directly whenever `steps_ != 0`
(`src/render/live/source.cpp:108-113`), bypassing `CommandCenter` entirely — no
`CommandRecord`, no completion gate, no entry in the command history, and
nothing written to the `--command-record` sidecar. `LiveSource::set_obstacles`
does the same on first initialisation (`source.cpp:99-103`). No test covers it:
`grep -rn "set_default_altitude" tests/` returns nothing.

Consequence: *"I changed the scenery and every drone changed altitude. Nothing
told me, and my session recording will not replay it."*

Direction: route these through `CommandCenter::issue` like every other state
change, or make them explicit operator actions with their own record — this is
also the one place a confirm-before-execute gate could be bypassed by the future
language layer (see §5, Q4).

### F11 — There is no packaging: the asset directory is a compile-time absolute path into the build machine's source tree

**Major · all three personas**

Evidence: `CMakeLists.txt:213,240,315,397,489` define
`DRONE_ASSET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/assets"`, consumed at
`src/app/main.cpp:73` and `src/app/view_main.cpp:92`. There is no runtime
override — no `--assets` flag and no environment variable
(`grep -rn "getenv" src/` finds only `PROCESSOR_IDENTIFIER` and
`DRONE_BACKEND`). `grep -c "install(\|CPack" CMakeLists.txt` returns **0**.

Consequence: *"There is no build I can hand to an operator. The binary only runs
on the machine that compiled it, from the path it was compiled at."* For Persona
C it also means the artefact cannot be deposited as a runnable release.

Direction: search a runtime asset root (executable-relative, then env var, then
the compiled default) and add `install()` rules.

### F12 — The GCS's status line is a single shared string that is ambiguous, context-free, and never cleared

**Major · Persona B**

Evidence: `GcsPanel` keeps one `message_` buffer. `issue()` writes
`"Queued command %llu"` with the **command id**, not a count
(`src/render/gcs_panel.cpp:134-135`); the same buffer is rendered at the bottom
of the swarm, mission and events sections
(`gcs_panel.cpp:217`, `:527`, `:620`) with `ImGui::TextDisabled` — the same dim
grey used for inert helper text. Observed: after one Take off, "Queued command 1"
was still showing in the EVENTS panel minutes later
(`tmp/audit/zoom-10.png`) and in MISSION (`tmp/audit/zoom-20.png`). The
rejection path — `"Command queue is full"` (`gcs_panel.cpp:137`) — uses that same
dim styling.

Consequence: the operator's only confirmation that anything happened reads like a
count, belongs to whichever panel they last used, and a genuine rejection looks
exactly like a hint.

Direction: per-section, timestamped, severity-coloured feedback that expires;
say what was ordered and to how many drones, not an id.

### F13 — Every group operation discards its failure and tells the operator nothing

**Major · Persona B (task 2 fails here too)**

Evidence: `GroupRegistry::create` returns `std::nullopt` for an empty name, a
duplicate name, or a full registry (`src/control/group_registry.cpp:14-23`), and
`GcsPanel` handles that with `if (id.has_value()) { … }` and no `else`
(`src/render/gcs_panel.cpp:244-250`). `Rename`, `Assign selection`, `Unassign`
and `Delete group` are worse — each is wrapped in `static_cast<void>(...)`, so
the boolean result is thrown away outright (`gcs_panel.cpp:253-266`). Observed:
with `Selection 0` and an empty name field I clicked **Create group**; nothing
happened, no group appeared in the combo, and no message was shown
(`tmp/audit/zoom-29.png` before, `tmp/audit/zoom-30.png` after).

Consequence: *"I pressed the button. Twice. Nothing on the screen changed and
nothing told me why."* Combined with F4 this makes the whole
select-group-command route — the only way to command a subset — fail silently at
its first step.

Direction: surface the failure reason (name empty / name taken / registry full /
selection empty) in the same feedback channel F12 asks for, and disable
`Create group` when the name field is empty so the precondition is visible.

### F14 — `drone-sim --websocket` finishes before a viewer can connect

**Major · Persona A, Persona C**

Evidence: the README presents *"Publish 10,000 CUDA drones over protocol-v1 …
`--duration 30 --websocket` … The server listens on `ws://localhost:8767`"* as a
live-streaming workflow. Headless runs are not paced to real time. Measured:
`drone-sim --backend cpu --headless --drones 200 --duration 30 --websocket`
completed in **1.28 s wall for 30 simulated seconds**
(`tmp/audit/ws2.out` and the timing in this audit's transcript). `--help` offers
no real-time or wait-for-client option (`tmp/audit/drone-view-help.txt` for the
viewer; `drone-sim --help` lists only `--websocket`, `--ws-port`, `--record`).

Consequence: *"I followed the quick start, opened the viewer, and the server was
already gone."* The documented path only works via `--record` and replay.

Direction: either pace the publisher when `--websocket` is set, or document the
record-then-replay workflow as the real one.

### F15 — Asset provenance is unresolved, and the repository's own front page renders those assets

**Major · commercial**

Evidence: `docs/asset-licenses.md` marks all nine binaries under `assets/` as
`REPLACE` or `DO-NOT-USE-IN-PAPER`, states *"no asset in this repository has
established redistribution or publication rights"*, and names
`docs/evidence/r11-high-art-cuda-2000.png` among the images that *"are not
cleared as manuscript figures."* README.md embeds exactly that image as its
hero banner. Claim C17 in `docs/paper-claims.md` remains `Unavailable` after both
P4 and P5.

Consequence: the product cannot ship, be demoed publicly, or be deposited with a
DOI in its current asset state, and the repository's most visible image is one of
the flagged renders. A customer's counsel will find this in the first hour.

Direction: this is the P0 item the ledger has carried since 2026-08-21; it needs
a decision (replace, license, or render project-authored geometry), not another
inventory.

### F16 — README's "latest validation" figures are stale by two rounds

**Minor · Persona A, Persona C**

Evidence: README's capability table says *"208/208 developer and MSVC tests;
213/213 CUDA tests passed."* Measured today: **246/246** (`dev`) and **283/283**
(`windows-cuda`) — `tmp/audit/ctest-dev.log`, `tmp/audit/ctest-cuda.log`.
`docs/reproduce.md` §3 already records 246 and 283 and explains the drift; the
README was not updated with it.

Consequence: the two documents a buyer reads first disagree about a number
either could have measured in two minutes.

Direction: make the README quote `docs/reproduce.md` rather than a second copy.

### F17 — Dead UI branches promise a restriction that no longer exists

**Minor · Persona B, maintenance**

Evidence: `src/render/gcs_panel.cpp:171-172` renders
`"Commands unavailable: run --backend cpu"`; `:513` renders `"CPU live backend
required for mission execution"`; `:792` renders `"CPU live backend required"`;
`:127-128` writes `"CPU live backend required for commands"`. All are guarded on
`!live->commands_available()`, which is unreachable in a live session (F2). No
test exercises `GcsPanel` at all — `grep -rln "GcsPanel\|gcs_panel" tests/`
returns nothing — which is why these survived the architecture change.

Concretely untested customer-visible behaviour: *which controls the GCS enables
and what it tells the operator when one is unavailable.* When that breaks, the
operator sees a control that should be blocked, or a refusal that is not true.

Direction: delete the branches with the F2 documentation fix, and add a
`GcsPanel` state test that pins enabled/disabled and the accompanying text per
backend.

### F18 — Disabled controls block without teaching

**Minor · Persona B**

Evidence: **EXECUTE MISSION** is wrapped in `BeginDisabled(!can_execute)` where
`can_execute` requires a non-empty waypoint list
(`src/render/gcs_panel.cpp:496-499`), but nothing tells the operator to add a
waypoint — the button simply greys, with no tooltip. Same shape in the DRONES
section, where `Rename`, `Assign selection`, `Unassign`, `Select group` and
`Delete group` are all dim with no stated precondition
(`tmp/audit/zoom-17.png`, `gcs_panel.cpp:253`). The waypoint editor row is an
`InputFloat4` with an empty label (`gcs_panel.cpp:464`), so the four numeric
fields I saw carried no indication of which was X, Y, altitude or speed
(`tmp/audit/zoom-20.png`).

Direction: a hover reason on every `BeginDisabled` region, and labels on the
waypoint row.

### F19 — 2,040 committed evidence sidecars embed the developer's OS username

**Minor · KVKK / defence hygiene, Persona A**

Evidence: every `*.metadata.json` under `docs/evidence/` records
`command_line` with absolute paths. Sampled the first 400 tracked sidecars —
**400 of 400** contain `C:\Users\gundo\…`, e.g.
`docs/evidence/p2-sample/backend-cpu_n-3_scenario-none_seed-42/metrics.csv.metadata.json`.
`git ls-files docs/evidence | grep -c '\.json$'` → **2,040**. Fresh runs still do
it: the sidecar this audit produced (`tmp/audit/bench-cpu-e2e.csv.metadata.json`)
carries the same path plus a `git_status_porcelain` field listing untracked
working-tree filenames. `docs/data-availability.md` plans a public Zenodo
deposit of this tree.

Consequence: a username is personal data under KVKK, and the porcelain field
leaks internal file names into a public artefact.

Direction: record the command with the repository root redacted to a placeholder,
and drop or truncate `git_status_porcelain`.

### F20 — The performance HUD shows two columns that are always zero

**Minor · Persona A**

Evidence: the Timings table renders `gpu_mean` and `gpu_p99` per stage
(`src/render/hud.cpp:77-79`), but GPU timers are only attached to the shadow,
opaque and UI stages (`src/render/renderer.cpp:377,383`,
`src/render/hud.cpp:615`) — not to `frame`, `sim`, `replay` or `pack`, the four
rows visible without scrolling. Every screenshot in this audit shows
`0.000 0.000` for all four (`tmp/audit/03-gcs-gpu-overview.png`).

Consequence: the first panel Persona A opens appears to report that the GPU does
no work, or that the instrumentation is broken.

Direction: hide the GPU columns for stages that have no timer, or show `—`.

### F21 — Dear ImGui is pinned to a moving branch

**Note · Persona C**

Evidence: `CMakeLists.txt:55` — `GIT_TAG docking`. Every other dependency is
pinned to a tag or commit. `docs/asset-licenses.md` already flags this as *"a
reproducibility defect for a published artifact"* and says to pin it before the
Day 7 release candidate; it is still a branch at `da62c6f`.

Direction: pin the commit. Listed because a reproducibility artefact is being
deposited and this is the one dependency that can silently change under it.

---

## 4. Claim vs. reality

| Public claim | Source | Actual state | Evidence |
|---|---|---|---|
| "selecting CUDA drives an `ISwarmBackend` directly and never constructs a `Simulation`" | README, Architecture | **False.** `LiveSource` always constructs `Simulation` for both backends | `src/render/live/source.cpp:20-24` |
| "The CUDA path has no obstacle SDF avoidance, formations, missions, crash detection, or state-changing commands" | README, Known limitations | **False.** GCS Land executed on `--backend gpu`; crash/telemetry live on CUDA | `tmp/audit/28-gpu-after-land.png`, `tmp/audit/zoom-27.png` |
| "CUDA-live mode … mak[es] unsupported command buttons explicitly inactive" | README, Run | **False.** All command buttons are enabled and functional on CUDA | `tmp/audit/zoom-gpu-swarm.png`, `tmp/audit/zoom-07-gpu-after-takeoff.png` |
| "CPU closed-loop control and CUDA-scale rendering are **separate experiments** and must not be reported as one run" | README, Architecture | **Stale.** They are one run; P3 already declared GO and moved C5 to `Available` | `docs/evidence/p3-cuda-parity.md` "Decision", `src/render/live/source.cpp:20` |
| "CUDA end-to-end is explicitly `not_available` until the P3 semantic-parity gate passes" | README, Benchmark | **Stale.** GPU end-to-end returns real figures: RTF 28.59 at N=10,000 | `tmp/audit/bench-gpu-e2e.csv` |
| "The server listens on `ws://localhost:8767`" | README, Run | **False.** Binds `0.0.0.0`, no auth, no TLS | `src/app/main.cpp:75` |
| "208/208 developer and MSVC tests; 213/213 CUDA tests passed" | README, capability table | **Stale.** 246/246 and 283/283 today | `tmp/audit/ctest-dev.log`, `tmp/audit/ctest-cuda.log` |
| C5 "Closed-loop CUDA/GCS control of 10,000 agents" = `Available` | `docs/paper-claims.md` | **Supported**, and stronger than the README admits — but the horizons (2 s at N=10,000) are narrow and the ledger says so | `docs/evidence/p3-cuda-parity.md`; live check `tmp/audit/28-gpu-after-land.png` |
| C4 telemetry aggregation < 1 ms at 2,000 agents | `docs/paper-claims.md`, README | **Not contradicted.** Not independently re-measured here | — |
| C13/C14 yaw, health, sensors `Unavailable` | `docs/paper-claims.md` | **Matches the code.** The inspector prints "unavailable", not a number | `src/render/hud.cpp:335-341` |
| C17 asset provenance `Unavailable`; "No asset … may appear in a published figure as-is" | `docs/paper-claims.md`, `docs/asset-licenses.md` | **Still open**, and README's hero banner is one of the flagged renders | `docs/asset-licenses.md`, README line 9 |
| C11 `gpu_crossover_n = 1250` is a legacy dispatch fact only | `docs/paper-claims.md`, README | **Matches the code**, and `pick_backend` applies it only to `--backend auto` | `src/core/backend.cpp:76-78` |
| "73 committed CSVs … 4,280 tracked files under `docs/evidence/`" | `docs/data-manifest.md` §1 | **Verified exactly**, including a spot-checked SHA-256 | `git ls-files` counts; `p2-sample/aggregate.csv` → `A9FF17F5…DC732` |
| "`python paper/tools/p5_figures.py` regenerates all eight figures from committed CSVs" | `docs/reproduce.md` §7 | **Verified.** Eight PDFs, exit 0, 5.9 s | `tmp/audit/figures/` |
| `dev` 246/246, `windows-cuda` 283/283 | `docs/reproduce.md` §3 | **Verified exactly** | `tmp/audit/ctest-*.log` |
| Business plan: "5,000–10,000+ UAVs in real time" | business plan | **Rendering yes** (172 FPS at 10,000). **CPU closed loop is marginal** — end-to-end RTF 1.16 at N=10,000 with a 38.85 ms p99 against a 20 ms tick. **CUDA closed loop has headroom** — RTF 28.59 | `tmp/audit/bench-cpu-e2e.csv`, `tmp/audit/bench-gpu-e2e.csv`, `tmp/audit/26-gpu-10000.png` |
| Business plan: "an operator who is *not* an engineer can command the swarm" | business plan | **Not met.** F1, F4, F5, F7, F9, F12 and F13 each independently block it | this report |

**Minutes from clone to a moving swarm.** Measured cold on this machine, into an
empty binary directory with the `windows-cuda` settings: **configure 100.3 s,
configure + build 630.3 s (10 min 30 s)**, zero warnings
(`tmp/audit/cb-build.txt`). That matches `docs/reproduce.md` §2's own "allow up
to 10 minutes". Add `ctest --preset windows-cuda` at 41.4 s and
`drone-view --live --backend gpu --drones 2000` reaching a window in 1.28 s and a
moving swarm within ~5 s, and the honest headline is **about twelve minutes from
a warm-LFS clone to a moving 2,000-drone swarm**, on a machine that already has
Visual Studio 2022, CUDA 12.9, CMake ≥ 3.29 and Git LFS installed. Warm-tree
figures for comparison: `cmake --preset dev` 5.3 s, build 9.6 s, `ctest --preset
dev` 116.5 s; `cmake --fresh --preset windows-cuda` 30.2 s, incremental build
7.5 s.

---

## 5. NLP-readiness assessment

**The good news first: the funnel exists, it is narrow, and it already
serialises.** A Turkish command layer has a real target here — this is further
along than most projects at this stage. The blockers are not in the command model;
they are in what the command model cannot say, and in the four places state
changes without passing through it.

**Q1 — What is the real command surface today?**
`CommandCenter::issue(CommandRequest, selection, drone_count, simulation_time)`
and `CommandCenter::issue_sequence(...)` (`src/control/command_center.hpp`) are
the funnel. Everything operator-initiated reaches them: the GCS buttons via
`GcsPanel::issue` → `LiveSource::issue_command`
(`src/render/gcs_panel.cpp:123-139`, `src/render/live/source.cpp:124-135`);
missions via `MissionPlan::execute` → `issue_sequence`
(`src/control/mission_plan.hpp:39-42`); sidecar replay via
`CommandSidecarPlayback::tick(command_center_, …)`
(`src/render/live/source.cpp:40-42`). Below it, `ISwarmControl`
(`src/sim/control_surface.hpp`) is the eight-verb interface the queue executes
against, and it is backend-agnostic — which is why F2's unification works.

**It is not the only path.** Three bypasses write swarm state without a
`CommandRecord`: `LiveSource`'s constructor (`source.cpp:22-23`),
`LiveSource::set_default_altitude` reached from an environment pack switch
(`source.cpp:108-113`, called at `src/render/renderer.cpp:161,238`), and
`LiveSource::set_obstacles` on first initialisation (`source.cpp:99-103`). The
headless scenario runner is a fourth, on `drone-sim` only
(`src/app/scenario.cpp:39,56`).

**Q2 — Is it expressive enough to be a natural-language target?**
Partly. `CommandTarget` covers `all`, a named `group`, the current `selection`
(an explicit index list) and one `single` drone; `CommandParameters` is
`{x, y, z, value}`; `CommandType` has 14 members including seven formations
(`src/control/command_center.hpp:18-53`). A sentence can therefore say *"all
drones, take off to 12 metres"*, *"group Alpha, move to 40, 90, 15"*, *"circle
formation, radius 30"*.

It cannot express, today:

- **A region.** Only a point. There is no radius, polygon, corridor or "the area
  bounded by". Persona B's language is almost entirely regional.
- **A subset by property or count.** "The twenty nearest", "everything above
  20 metres", "the ones with most battery" — `CommandTargetKind` has no
  predicate form; a parser would have to resolve to an explicit index list
  itself, outside the command model.
- **A place name or any geographic anchor.** There is no latitude, longitude,
  CRS or landmark table anywhere in `src/` (`grep -rn "latitude\|longitude\|WGS84\|utm" src/`
  hits only sky-shader spherical mapping). Every coordinate is bare local metres.
- **Duration or dwell.** "Hold there for five minutes" has no representation.
- **Priority or pre-emption.** Strict FIFO, one active (F5).
- **Cancellation.** There is no `CommandType` for stop/abort (F1) — so "iptal"
  has no target verb.
- **Compound orders.** Only `issue_sequence`'s linear list; no conditionals, no
  "if X then Y".

**Q3 — Is there an existing structured representation a parser could emit?**
Yes, and this is the strongest single asset for the feature.
`src/control/command_recording.cpp` serialises `CommandRequest` to JSONL with a
stable token vocabulary (`type_token`, `parse_type`, `command_recording.cpp:19-59`)
plus the resolved selection and group membership, and parses it back
(`load_command_sidecar`). It round-trips through the *same* queue on replay
(`--command-record` / `--command-replay`, `src/render/live/source.cpp:40-42`) and
is covered by `tests/test_command_recording.cpp`. A parser should emit exactly
this object. Nothing new needs inventing for the verbs that exist; the gaps in
Q2 are additions to the schema, not a different schema.

**Q4 — Where would confirm-before-execute attach?**
Cleanly at one point: between `GcsPanel::issue` building the `CommandRequest`
and calling `live->issue_command` (`src/render/gcs_panel.cpp:131-132`), or one
level down at the head of `LiveSource::issue_command`. Because `CommandRequest`
is a value type and `CommandCenter::resolve` can compute the affected index set
without side effects (`command_center.cpp:64-88`), a preview — *"this will move
1,847 drones to 40, 90, 15"* — is derivable before anything is queued.

**Yes, commands execute today without passing a gate:** the four bypasses in Q1.
`set_default_altitude` is the dangerous one, because a UI action a non-engineer
would consider cosmetic (changing the environment pack) re-commands the entire
swarm's altitude with no record. Any confirm-before-execute design that guards
only `issue()` will leave that hole open.

**Q5 — What makes this hard in the current architecture?**

1. **The absence of an undo/abort path (F1) is the real blocker.** The whole
   value of confirm-before-execute is that a mis-parsed sentence is caught. But
   confirmation only covers the moment of issue; once a wrong order is running
   there is still nothing to stop it, and a language layer *increases* the rate
   of wrong orders. Abort must land before, or with, the parser.
2. **Serial execution (F5)** means a natural-language layer cannot fulfil the
   compound sentences people actually speak — "Alpha to the school, Bravo holds"
   — without either blocking or being rewritten.
3. **No coordinate or place vocabulary (Q2)** is the largest missing structure.
   Deciding this is a prerequisite, not a follow-up: it determines whether the
   parser resolves "the school" at all.
4. **Rendering and input, not the CPU/CUDA split.** The split is no longer a
   problem — `ISwarmControl` is backend-agnostic and both paths run the same
   `Simulation` (F2). Threading is also not a problem: the sim advances on the
   render thread inside `LiveSource::advance` (`source.cpp:28-51`), and the only
   background threads are the metrics writer, the frame recorder, the WebSocket
   server and the async pack loader, all mutex- or future-guarded. A parser
   invoked from the UI thread will need to be asynchronous so it does not stall
   the frame, but there is no concurrency hazard to unpick first.
5. **The UI has nowhere to put it.** There is no text entry surface, no
   transcript, no font that can display the input (F9), and the only feedback
   channel is one shared dim-grey string (F12).

**Blockers, in the order they must be cleared:**

1. Abort/cancel in `CommandCenter`, plus a pre-empting command class (F1, F5).
2. A coordinate and place-name model — decide local metres versus georeferenced,
   and add region/radius targets to `CommandTarget` (Q2).
3. Close the four non-gated state-change paths, or bring them into the queue
   (Q1, F10).
4. A font with Latin Extended-A and a string table (F9).
5. Predicate and count targets in `CommandTargetKind`, or an explicit contract
   that the parser resolves them to index lists before issuing (Q2).
6. A feedback surface that can show a parse, its confirmation, and its outcome
   (F12).

---

## 6. Not verified

- **The cold build was measured from a pre-populated working tree, not from a
  fresh `git clone`.** I configured and built into an empty binary directory
  (`tmp/audit/cb`, deleted afterwards) to get the 100.3 s / 630.3 s figures, but
  the source tree, LFS objects and CPM download cache were already on disk. A
  true clone would add the fetch and `git lfs pull`, which I did not time. A
  first attempt to do this under the session scratchpad path failed with MSBuild
  `MSB6003` — a Windows path-length artefact of that directory, not a product
  defect; nothing in this report rests on that attempt.
- **The WebSocket bind address was verified by reading `src/app/main.cpp:75`, not
  by observing the socket.** Headless runs finish faster than real time (F14), so
  the listener was gone before `Get-NetTCPConnection` could sample it.
- **CUDA-specific numeric behaviour was not independently re-derived.** I did not
  re-run `scripts/p3_acceptance.ps1`, the R11 gate, or the P4 campaign. C1, C3,
  C4, C7, C8, C9, C10 and C15 are taken as documented; only C5's *operator-facing*
  consequence was checked live.
- **The GPU/CPU benchmark figures in §4 are 3 repeats × 30 samples**, not the
  100-sample methodology of `docs/evidence/p5-throughput.md`, and were taken on a
  machine also running an editor and a browser. Treat them as order-of-magnitude
  confirmation, not as a replacement for that record.
- **Persona B task 3 (reverse a command) was assessed from source, not driven to
  completion**, because there is no control to drive — the finding is the absence
  (F1), and the absence is verified by reading `command_center.hpp` in full.
- **A successful group cycle was never completed.** I observed the DRONES panel's
  disabled state (`tmp/audit/zoom-17.png`) and its silent failure on Create group
  (F13), but I did not get as far as assigning drones to a group and issuing a
  group-targeted command, so I cannot report on whether group targeting behaves
  correctly once a group exists.
- **Replay mode was only tested for its error path.** I did not record a
  protocol-v1 stream and replay it, so the replay HUD, scrubbing and the
  "no live source" panel states are unverified.
- **The environment editor was not exercised**, so its 50-step undo/redo and
  gizmo behaviour are unverified. Note the asymmetry this creates: the *editor*
  has undo, the *command layer* does not (F1).
- **Localisation was assessed structurally, not by attempting to render Turkish
  text.** F9's claim about the glyph range follows from `AddFontDefault()` with
  no `GlyphRanges` set; I did not patch a Turkish string in to watch it fail,
  because that would have meant editing production code.
- **One screenshot early in the session captured an unrelated foreground window**
  when a focus call was refused by Windows. It was deleted immediately, was never
  read as evidence, and no finding rests on it.

---

*Read-only audit. No production file was modified. Working-tree state at the end
of this audit is confirmed in the closing message.*

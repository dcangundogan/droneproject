# Design — Plan A: operator-safety and claim-honesty hardening

Date: 2026-09-05
Status: approved for implementation planning
Source: `docs/superpowers/specs/2026-09-05-product-audit.md` (findings F1–F21)

## Why this exists

The audit found the engine and the evidence tree in good shape and the operator
product not ready. Two classes of defect matter enough to fix before any
feature work:

1. **The public documentation describes an architecture the code no longer
   has**, in the direction that costs the sale. A prospective customer's
   engineer reads the README first and finds the product's flagship capability
   disclaimed by its own front page.
2. **A wrong order cannot be stopped.** There is no abort, no cancel, and no
   confirmation anywhere in the command pipeline, and commands execute strictly
   one at a time, so an emergency "hold" queues behind the mistake it is meant
   to cancel.

The second is also a hard prerequisite for the natural-language command layer:
a parser raises the rate of wrong orders, so the ability to stop one must land
first.

## Scope

**In:** A0 documentation and exposure, A1 abort and concurrent commands,
A3 closing non-gated state changes, A4 operator feedback, A2 font and string
table.

**Explicitly out**, and why:

- **Console window split and layout redesign.** Decided (second OS window via
  ImGui multi-viewport) but belongs to Plan B — redesigning the console before
  the wildfire scenario's requirements are known means doing it twice. A4 adds
  the feedback *mechanism*, not the layout.
- **Tactical map legibility at scale (F8), box-select (F4).** Both are Plan B:
  the fire scenario defines what regional selection must express, and building
  a box-select now would be superseded by region targets.
- **The default startup behaviour that loses 5–10% of the swarm (F6).** The
  constructor's "everyone to one waypoint" is a product decision the fire
  scenario replaces. A3 makes it *accountable* (recorded, replayable); it does
  not change what it does.
- **Asset provenance (F15), evidence sidecar usernames (F19), ImGui branch pin
  (F21).** Real, but publication-track work, not operator safety.

## A0 — Documentation honesty and network exposure

### Problem

`README.md` states that selecting CUDA "never constructs a `Simulation`", that
the CUDA path has no formations, missions, crash detection or state-changing
commands, and that CPU control and CUDA scale "must not be reported as one
run". All are false at `da62c6f`: `src/render/live/source.cpp:17-24` constructs
one `Simulation` for both backends. `README.md` also advertises 208/213 tests
against a real 246/283, and claims the WebSocket publisher listens on
localhost while `src/app/main.cpp:75` binds `0.0.0.0` with no authentication.
Four unreachable UI branches in `src/render/gcs_panel.cpp` (:127, :171, :513,
:792) still promise the restriction that no longer exists.

### Design

Rewrite the README Architecture section and the parity row of Known
limitations against `LiveSource` as it is. Replace the duplicated test counts
with a reference to `docs/reproduce.md §3`, which already carries the current
figures and explains the drift — one source of truth, so the two documents a
buyer reads first cannot disagree again.

Delete the four dead UI branches in the same change, so prose and code stop
diverging in one commit rather than two.

Change the publisher bind from the `"0.0.0.0"` literal to `127.0.0.1`, and add
`--websocket-host <address>` to `src/app/options.hpp` so a wider bind is an
explicit operator decision. Document what the stream contains, since it carries
full swarm state and scenario obstacle geometry unauthenticated.

### Tests

`tests/test_gcs_panel_state.cpp` (new) — pins which controls the GCS enables
per backend and the text shown beside a disabled one. No test file references
`GcsPanel` today; that absence is why the dead branches survived the
architecture change. Tag `[r8][gcs]`, matching the Catch2 convention in
`tests/test_command_center.cpp`.

`tests/test_options.cpp` — `--websocket-host` parsing, and that the default is
loopback.

### Acceptance

Every claim in the README Architecture and Known limitations sections is true
against `LiveSource` at the audited commit; `grep -n "0\.0\.0\.0" src/` returns
nothing; the four dead strings are gone.

## A1 — Abort, cancel, and concurrent commands

### Problem

`CommandCenter` (`src/control/command_center.hpp`) exposes `issue`,
`issue_sequence`, `tick`, `history`, `groups` — and no cancellation of any
kind. It holds one `std::optional<PendingCommand> active_` and a FIFO
`std::deque<PendingCommand> pending_` bounded at 64. `tick()` promotes the next
command only after the current one reaches its gate, times out (30 s, 60 s for
formations) or fails. Two consequences:

- **Nothing can be stopped.** The only "stop" an operator has is `hold`, which
  is itself a queued command behind up to 64 others.
- **One order blocks every other order.** Sending part of the swarm somewhere
  while the rest keeps working is not slow, it is unavailable — and the fire
  scenario needs several groups working different sectors at once.

### Design

**Cancellation.** Add to the public interface:

```cpp
void abort_all(ISwarmControl& simulation, double simulation_time);
bool abort(std::uint64_t id, ISwarmControl& simulation, double simulation_time);
```

Add `CommandStatus::aborted`. `abort_all` clears `pending_` and terminates
every active command; `abort(id)` targets one command, pending or active.

Aborting an active command must **neutralise, not merely dequeue**. A command
that has already executed has left the drones flying toward a waypoint, so
abort calls `simulation.hold_position(indices)` for the affected set. Aborting
a still-pending command needs no such call — it never executed. This is why
both entry points take `ISwarmControl&`; a purely bookkeeping abort would be a
false promise to the operator.

Both entry points are also surfaced on `LiveSource` (`abort_all()`,
`abort(id)`), which already owns the `Simulation` and the `CommandCenter`, so
`GcsPanel` calls them the same way it calls `issue_command` today and never
holds an `ISwarmControl&` itself.

**Priority.** Add a new enum and carry it as a field on `CommandRequest`
(defaulting to `normal`, so existing construction sites are unaffected):

```cpp
enum class CommandPriority { normal, immediate };

struct CommandRequest {
    CommandType type = CommandType::hold;
    CommandTarget target;
    CommandParameters parameters;
    CommandPriority priority = CommandPriority::normal;   // new
};
```

An `immediate` command aborts every active command whose index set overlaps its
own, jumps ahead of `pending_`, and executes on the next `tick`. `hold` and
`land` are issued as `immediate` by default from the GCS; everything else is
`normal`. The enum is carried through `command_recording.cpp` so priority
round-trips in the sidecar (see A3's replay requirement).

**Concurrency.** Replace `std::optional<PendingCommand> active_` with
`std::vector<PendingCommand> active_`, and change promotion in `tick()` from
"promote `pending_.front()` when idle" to:

> Scan `pending_` in order. Promote the first command whose index set is
> disjoint from every active command's index set **and** from every earlier
> pending command's index set.

The second clause preserves per-drone FIFO ordering: two commands aimed at the
same drone still execute in issue order, and head-of-line blocking is confined
to the overlapping target set rather than the whole queue. The invariant to
hold is **one in-flight command per drone**, not one globally.

`pending_count()` keeps its current meaning (pending + in flight) so existing
callers and the OVERVIEW panel do not change semantics.

### Tests

Extend `tests/test_command_center.cpp`, tag `[r8][commands]`:

- disjoint targets execute concurrently; overlapping targets serialise in issue
  order
- `abort_all` empties `pending_`, terminates actives as `aborted`, and calls
  `hold_position` on their union
- `abort(id)` on a pending command removes it without touching the simulation;
  on an active command it holds that command's indices only
- an `immediate` command pre-empts an overlapping active command and leaves a
  disjoint active command running
- an aborted command appears in `history()` with `CommandStatus::aborted` and a
  `finished_at`

### Acceptance

An operator can stop a running order from the GCS in one action, and two groups
can execute different commands at the same time.

## A3 — Close the non-gated state changes

### Problem

Four paths write swarm state without passing `CommandCenter`, so they produce
no `CommandRecord`, no completion gate, no history entry and nothing in the
`--command-record` sidecar:

- `LiveSource::LiveSource` — `takeoff` + `set_waypoint` on construction
  (`source.cpp:22-23`)
- `LiveSource::set_default_altitude` — calls `simulation_->takeoff(...)`
  whenever `steps_ != 0` (`source.cpp:108-113`), reached from an environment
  pack switch at `src/render/renderer.cpp:161,238`
- `LiveSource::set_obstacles` — on first initialisation (`source.cpp:99-103`)
- the headless scenario runner (`src/app/scenario.cpp:39,56`), `drone-sim` only

`set_default_altitude` is the dangerous one: changing the environment pack is a
cosmetic action to a non-engineer and it re-commands the entire swarm's
altitude silently. No test covers it — `grep -rn "set_default_altitude" tests/`
returns nothing.

### Design

Route all four through `CommandCenter::issue` / `issue_sequence`, so every
state change is recorded, gated and replayable. Startup becomes an explicit
initialisation sequence rather than two constructor calls.

Construction ordering needs care: the constructor issues before any `tick` has
run, so the initialisation sequence is queued at `simulation_time == 0.0` and
executes on the first `advance`. This is a behaviour-preserving change — the
swarm still takes off and still converges on the same waypoint — and it is
deliberately *only* an accountability change. The startup behaviour itself
(F6, which loses 5–10% of the swarm to convergence collisions) is Plan B's,
because the fire scenario replaces the default startup entirely.

After this change the invariant is stated once and can be tested: **every
mutation of swarm state originates from a `CommandRecord`.** That invariant is
what makes a confirm-before-execute gate meaningful for the future language
layer; without it, a parser-facing gate could be bypassed by a UI action
nobody thought of as a command.

### Tests

- switching an environment pack produces a command in `history()` and a line in
  the sidecar
- a recorded session replays to the same state through `--command-replay`,
  including the initialisation sequence
- `tests/test_live_source.cpp` — construction queues the initialisation
  sequence rather than mutating directly

### Acceptance

`grep -n "simulation_->takeoff\|simulation_->set_waypoint" src/render/live/source.cpp`
returns only calls made from inside command execution.

## A4 — Operator feedback and silent failures

### Problem

Three separate silences:

- **One shared status string.** `GcsPanel` keeps a single `message_` buffer
  (`gcs_panel.cpp:134-137`) rendered at the bottom of the swarm, mission and
  events sections with `ImGui::TextDisabled` — the same dim grey used for inert
  helper text. It reports `"Queued command %llu"` (an id, not a count), never
  expires, and a genuine rejection (`"Command queue is full"`) looks exactly
  like a hint.
- **Group operations discard their failures.** `create` handles
  `std::nullopt` with no `else`; `rename`, `assign`, `unassign` and `erase` are
  each wrapped in `static_cast<void>(...)`, so the boolean result is thrown
  away outright (`gcs_panel.cpp:244-266`). Pressing "Create group" with an
  empty name does nothing and says nothing — and this is the first step of the
  only route to commanding a subset of the swarm.
- **The event log is drowned.** `OperationsMonitor::collect_separation_event`
  emits a `separation_warning` every 2 s for as long as any pair is inside
  2.0 m, into the same 256-entry bounded log that carries crashes, gate
  completions and command failures. Crashes are evicted by warnings.

### Design

**Feedback channel.** Replace the single `message_` buffer with a small bounded
ring of entries:

```cpp
enum class FeedbackSeverity { info, success, warning, error };

struct FeedbackEntry {
    double at = 0.0;
    FeedbackSeverity severity = FeedbackSeverity::info;
    GcsSection section = GcsSection::overview;
    std::string text;
};
```

Entries are addressed to the section that produced them, carry a simulation
timestamp, are coloured by severity, and expire after a fixed interval. Command
feedback says what was ordered and to how many drones — "Land ordered, 1,847
drones" — not an opaque id.

**Group operations.** Each of the five surfaces its failure reason through the
same channel: name empty, name taken, registry full, selection empty, group not
found. `Create group` is additionally disabled while the name field is empty so
the precondition is visible before the click.

**Event log.** Repeated separation warnings become a live counter — "separation
< 2.0 m: 43 pairs" — updated in place rather than appended. Crashes, command
failures and timeouts get a lane that warnings cannot evict; the simplest
correct implementation is a second bounded log for alerts, drained
independently, rather than a priority field on a single log.

The colour vocabulary introduced here (`FeedbackSeverity`) is the first
semantic colour in the UI and is deliberately small, because Plan B's console
redesign will extend it rather than replace it.

### Tests

- `tests/test_gcs_panel_state.cpp` — creating a group with an empty name
  produces an `error` entry addressed to the drones section; the button is
  disabled when the name is empty
- `tests/test_operations_monitor.cpp` — 200 separation warnings do not evict a
  crash from the alert lane; repeated warnings collapse to one counter

### Acceptance

Every operator action that can fail says why, in the section where it was
attempted; a crash remains visible after sustained separation warnings.

## A2 — Font and string table

### Problem

The UI initialises with `io.Fonts->AddFontDefault(&font_config)`
(`src/render/hud.cpp:586`) and sets no glyph range. ImGui's default face covers
Basic Latin and Latin-1 Supplement, so `ğ Ğ ı İ ş Ş` (Latin Extended-A) cannot
be drawn at all. `grep -rniE "locale|i18n|gettext|translat" src/` finds no
localisation machinery, and the two operator-facing files carry 212 distinct
English string literals passed inline to ImGui calls.

### Design

Ship a font covering Latin Extended-A. **Licensing is a selection criterion,
not an afterthought** — `docs/asset-licenses.md` already records that no asset
in the repository has established redistribution rights, and adding a font of
unclear provenance would deepen an open commercial problem. DejaVu Sans (public
domain-ish, permissive) or Noto Sans (SIL OFL) both qualify; record the choice
and its licence in `docs/asset-licenses.md` in the same change.

Route user-visible strings through an identifier:

```cpp
std::string_view tr(StringId id);
```

backed by one table. Migrate `gcs_panel.cpp` and `hud.cpp` only — the operator
surfaces. Developer panels (Performance HUD, Render Settings, Environment
Editor) stay as inline English; translating them would be scope with no
customer behind it.

This is deliberately last in Plan A: nothing here is a safety or honesty
defect, and its consumer is Plan B's Turkish console.

### Tests

- every `StringId` resolves to a non-empty string (table completeness)
- a round-trip render of a string containing `ğışİĞŞ` produces non-zero glyph
  advances

### Acceptance

`ğ ı ş İ Ğ Ş` render correctly in the GCS, and no user-visible literal remains
inline in `gcs_panel.cpp` or `hud.cpp`.

## Order and rationale

**A0 → A1 → A3 → A4 → A2.**

A0 first because it is nearly free and is the finding most likely to lose a
sale on its own. A1 next because it is the safety prerequisite and the widest
interface change — everything after it is easier once `CommandCenter` is
settled. A3 depends on A1's interface being final. A4 is independent but reads
better after A3, when every state change has a record to report. A2 last
because its consumer is Plan B.

## Risks

- **A1 is the largest change and touches the most-tested class.**
  `tests/test_command_center.cpp` and the command-recording round-trip both
  constrain it, which is protection rather than obstacle. The concurrency rule
  must be landed as a separate step from cancellation so a regression is
  attributable to one of them.
- **A3 changes construction ordering.** Startup state now arrives one tick
  later than before. `tests/test_golden_trace.cpp` compares against
  `tests/data/*.bin` and may legitimately need regeneration — regenerating a
  golden trace to hide an unintended behaviour change is the failure mode to
  guard against, so any regeneration must be justified in the commit message
  against an explicit diff of the first ticks.
- **A2 touches 212 call sites.** Mechanical, but large enough to hide a typo in
  a rarely-seen string; the table-completeness test is the mitigation.

## What this design does not settle

The coordinate and place model, region and predicate command targets, tactical
map legibility, the console window split and the natural-language layer are all
Plan B. Plan A's contribution to them is the invariant established by A1 and
A3: **every swarm state change originates from a `CommandRecord`, and any
in-flight command can be stopped.** That is what makes a confirm-before-execute
gate worth building.

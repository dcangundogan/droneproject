# Plan A Hardening Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make the operator product safe and the public documentation true, so a wrong swarm order can be stopped and no README claim contradicts the code.

**Architecture:** `CommandCenter` gains cancellation and per-target concurrency, becoming the single funnel every swarm state change passes through. `GcsPanel` gains a real feedback channel and stops discarding failures. The README is rewritten against `LiveSource` as it actually is, and the WebSocket publisher stops binding every interface. A Latin Extended-A font and a string table land last, for Plan B's Turkish console.

**Tech Stack:** C++20, CMake 3.25+, Catch2 (tests in `tests/`, registered in the `swarm_tests` target), Dear ImGui (docking branch), CUDA 12.9 optional.

**Spec:** `docs/superpowers/specs/2026-09-05-plan-a-hardening-design.md` (commit `f30c184`)

## Global Constraints

- **Build and test with the `dev` preset** during development: `cmake --preset dev`, `cmake --build --preset dev`, `ctest --preset dev --output-on-failure`. Baseline at plan start: **246/246 passing**. A task is not done if that number regresses.
- **Every new test file must be added to the `swarm_tests` target** in `CMakeLists.txt` (the source list starts at line 329). A test file that compiles but is not registered runs nowhere.
- **Catch2 tag convention:** `TEST_CASE("...", "[r8][topic]")`, matching `tests/test_command_center.cpp`. Use `[a0]`…`[a4]` as the second tag for work from this plan, e.g. `"[a1][commands]"`.
- **`CommandCenter::resolve` returns a sorted, deduplicated index vector** (`src/control/command_center.cpp:64-89`). Every disjointness check in this plan depends on that ordering — do not change it.
- **Do not touch** the tactical map, box-select, console layout, the startup waypoint *behaviour*, asset provenance, evidence sidecars, or the ImGui branch pin. All are out of scope per the spec's Scope section.
- **Golden traces:** if `tests/test_golden_trace.cpp` fails after Task 8, do not regenerate the fixtures to make it pass without justifying the diff in the commit message (see Task 8, Step 6).
- **Commit after every task.** No task bundles two deliverables.

## File Structure

**Modified:**
- `src/app/options.hpp`, `src/app/options.cpp` — `--websocket-host`, loopback default
- `src/app/main.cpp:75` — bind from options instead of the `"0.0.0.0"` literal
- `README.md` — Architecture, Known limitations, Run, capability table
- `src/control/command_center.hpp`, `.cpp` — cancellation, priority, per-target concurrency
- `src/control/command_recording.cpp` — priority token round-trip
- `src/control/operations_monitor.hpp`, `.cpp` — alert lane, separation warnings out of the event log
- `src/control/group_registry.hpp` — failure reasons
- `src/render/live/source.hpp`, `.cpp` — abort pass-through, initialisation sequence, gated pack switches
- `src/render/gcs_panel.hpp`, `.cpp` — feedback channel, abort control, group failure reporting, string ids
- `src/render/hud.cpp` — font with Latin Extended-A, string ids
- `CMakeLists.txt` — new test files, font asset

**Created:**
- `src/render/gcs_feedback.hpp` — `FeedbackSeverity`, `GcsSection`, `FeedbackEntry`, `FeedbackLog`
- `src/render/strings.hpp`, `src/render/strings.cpp` — `StringId`, `tr()`
- `tests/test_gcs_panel_state.cpp` — GCS enablement, feedback, group failures
- `tests/test_gcs_feedback.cpp` — feedback ring behaviour
- `tests/test_strings.cpp` — string table completeness
- `assets/fonts/<chosen font>.ttf` — Latin Extended-A coverage

---

## Task 1: Loopback bind and `--websocket-host`

**Files:**
- Modify: `src/app/options.hpp:20-41`, `src/app/options.cpp`, `src/app/main.cpp:74-75`
- Test: `tests/test_options.cpp`

**Interfaces:**
- Consumes: nothing
- Produces: `RunnerOptions::websocket_host` (`std::string`, default `"127.0.0.1"`), parsed from `--websocket-host <address>`

- [ ] **Step 1: Write the failing test**

Append to `tests/test_options.cpp`:

```cpp
TEST_CASE("A0 the websocket publisher binds loopback by default", "[a0][options]") {
    const char* argv[] = {"drone-sim", "--websocket"};
    const auto options = drone::parse_options(2, argv);
    REQUIRE(options.websocket);
    REQUIRE(options.websocket_host == "127.0.0.1");
}

TEST_CASE("A0 a wider bind is an explicit opt-in", "[a0][options]") {
    const char* argv[] = {"drone-sim", "--websocket", "--websocket-host", "0.0.0.0"};
    const auto options = drone::parse_options(4, argv);
    REQUIRE(options.websocket_host == "0.0.0.0");
}
```

`parse_options(int argc, const char* const* argv)` is declared at `src/app/options.hpp:40`.

- [ ] **Step 2: Run test to verify it fails**

Run: `ctest --preset dev --output-on-failure -R options`
Expected: compile error — `websocket_host` is not a member of `RunnerOptions`.

- [ ] **Step 3: Write minimal implementation**

In `src/app/options.hpp`, add to `RunnerOptions` beside `websocket_port`:

```cpp
    std::string websocket_host = "127.0.0.1";
```

In `src/app/options.cpp`, parse it alongside `--ws-port`, and add a line to `runner_usage()`:

```
  --websocket-host <address>  Publisher bind address (default 127.0.0.1)
```

In `src/app/main.cpp`, replace the literal at line 75:

```cpp
        drone::net::UnifiedWebSocketServer publisher(
            options.websocket_host, options.websocket_port, 0.02, options.drones
```

- [ ] **Step 4: Run test to verify it passes**

Run: `ctest --preset dev --output-on-failure -R options`
Expected: PASS. Then `grep -n "0\.0\.0\.0" src/` — expected: no matches.

- [ ] **Step 5: Update the README Run section**

In `README.md`, under "Headless simulation and WebSocket", replace the sentence claiming the server listens on localhost with an accurate one:

```markdown
The server listens on `ws://127.0.0.1:8767`. It publishes full swarm state and
the scenario's obstacle geometry with no authentication or transport security,
so binding it beyond loopback exposes both — pass `--websocket-host <address>`
only on a network where that is acceptable.
```

- [ ] **Step 6: Commit**

```bash
git add src/app/options.hpp src/app/options.cpp src/app/main.cpp tests/test_options.cpp README.md
git commit -m "fix(net): bind the publisher to loopback and gate wider binds behind --websocket-host"
```

---

## Task 2: README truth and the dead UI branches

**Files:**
- Modify: `README.md`, `src/render/gcs_panel.cpp:127-128,171-172,513,792`
- Create: `tests/test_gcs_panel_state.cpp`
- Modify: `CMakeLists.txt` (register the new test)

**Interfaces:**
- Consumes: `LiveSource::commands_available()` (`src/render/live/source.hpp:41-43`)
- Produces: nothing consumed by later tasks; Task 9 and Task 10 extend `tests/test_gcs_panel_state.cpp`

- [ ] **Step 1: Write the failing test**

Create `tests/test_gcs_panel_state.cpp`:

```cpp
#include "render/live/source.hpp"

#include <catch2/catch_test_macros.hpp>

// LiveSource constructs one Simulation for both backends, so commands are
// available on every live backend. This test exists so the README claim and
// the GCS enablement cannot drift apart again.
TEST_CASE("A0 live commands are available on both backends", "[a0][gcs]") {
    drone::render::LiveSource cpu(64, drone::BackendKind::cpu);
    REQUIRE(cpu.commands_available());
}
```

If `BackendKind` lives in a different header, take the include from
`tests/test_live_source.cpp`, which already constructs a `LiveSource`.

- [ ] **Step 2: Register the test and run it to verify it fails**

Add to the `swarm_tests` source list in `CMakeLists.txt`, after
`tests/test_live_source.cpp`:

```cmake
        tests/test_gcs_panel_state.cpp
```

Run: `cmake --preset dev && cmake --build --preset dev && ctest --preset dev --output-on-failure -R gcs`
Expected: the test binary builds and the case runs. If it already passes, that is correct — it is a regression pin, not a red test. Confirm it is *registered* (it appears in the ctest output) before continuing.

- [ ] **Step 3: Delete the four dead branches**

In `src/render/gcs_panel.cpp`, remove the unreachable strings and the branches guarding them:

- `:127-128` — the `!live->commands_available()` early return in `GcsPanel::issue` that writes `"CPU live backend required for commands"`. Keep the `live == nullptr` guard; only the `commands_available()` half is dead.
- `:171-172` — `"Commands unavailable: run --backend cpu"`
- `:513` — `"CPU live backend required for mission execution"`
- `:792` — `"CPU live backend required"`

- [ ] **Step 4: Rewrite the README Architecture section**

Replace the "What the split means today" paragraphs and the mermaid diagram's
CUDA branch. The accurate statement, verifiable at `src/render/live/source.cpp:17-24`:

```markdown
`LiveSource` constructs one authoritative `Simulation` for both backends. The
backend selects how state is integrated — the CPU path or the CUDA
`ISwarmBackend` — while obstacle avoidance, formations, waypoint missions,
crash detection and the gated GCS command lifecycle run through the same
`Simulation` in both cases. Rendering picks between `current()` and
`device_state()`; execution does not fork.
```

- [ ] **Step 5: Rewrite the Known limitations parity row and the capability table**

Delete the row claiming the CUDA path has no formations, missions, crash
detection or state-changing commands — it is false. Replace the "Latest
validation" cell in the capability table with a reference rather than a second
copy of the numbers:

```markdown
| Latest validation | See [docs/reproduce.md](docs/reproduce.md) §3 |
```

Also remove the sentence in the Run section claiming CUDA-live "mak[es]
unsupported command buttons explicitly inactive".

- [ ] **Step 6: Verify no claim survives that the code contradicts**

Run: `ctest --preset dev --output-on-failure`
Expected: 246/246 (baseline) or 247/247 with the new case.

Then read the README Architecture and Known limitations sections against
`src/render/live/source.cpp:17-24` line by line. Every remaining sentence must
be true at this commit.

- [ ] **Step 7: Commit**

```bash
git add README.md src/render/gcs_panel.cpp tests/test_gcs_panel_state.cpp CMakeLists.txt
git commit -m "docs: describe the unified LiveSource architecture and drop the dead CPU-only UI branches"
```

---

## Task 3: Cancellation in `CommandCenter`

**Files:**
- Modify: `src/control/command_center.hpp:33,71-95,120-131`, `src/control/command_center.cpp:233-243`
- Test: `tests/test_command_center.cpp`

**Interfaces:**
- Consumes: `ISwarmControl::hold_position(std::span<const std::size_t>)` (`src/sim/control_surface.hpp`)
- Produces:
  - `CommandStatus::aborted`
  - `void CommandCenter::abort_all(ISwarmControl&, double simulation_time)`
  - `bool CommandCenter::abort(std::uint64_t id, ISwarmControl&, double simulation_time)`
  - `static bool CommandCenter::disjoint(const std::vector<std::size_t>&, const std::vector<std::size_t>&)` — used by Task 5

- [ ] **Step 1: Write the failing test**

Append to `tests/test_command_center.cpp`:

```cpp
TEST_CASE("A1 aborting an active command holds the drones it moved", "[a1][commands]") {
    drone::Simulation sim(8, drone::BackendKind::cpu,
                          drone::NeighborSearch::spatial_grid);
    drone::CommandCenter center;
    const drone::CommandRequest move{
        drone::CommandType::move_to, {drone::CommandTargetKind::all}, {40, 40, 8, 0}};
    const auto id = center.issue(move, {}, 8, 0.0);
    REQUIRE(id.has_value());
    center.tick(sim, 0.0);              // promotes and executes

    REQUIRE(center.abort(*id, sim, 1.0));
    REQUIRE(center.pending_count() == 0U);

    const auto& record = center.history().back();
    REQUIRE(record.id == *id);
    REQUIRE(record.status == drone::CommandStatus::aborted);
    REQUIRE(record.finished_at == Catch::Approx(1.0));
}

TEST_CASE("A1 abort_all clears the queue and the in-flight command", "[a1][commands]") {
    drone::Simulation sim(8, drone::BackendKind::cpu,
                          drone::NeighborSearch::spatial_grid);
    drone::CommandCenter center;
    const drone::CommandRequest move{
        drone::CommandType::move_to, {drone::CommandTargetKind::all}, {40, 40, 8, 0}};
    REQUIRE(center.issue(move, {}, 8, 0.0).has_value());
    REQUIRE(center.issue(move, {}, 8, 0.0).has_value());
    center.tick(sim, 0.0);
    REQUIRE(center.pending_count() == 2U);

    center.abort_all(sim, 2.0);
    REQUIRE(center.pending_count() == 0U);
    for (const auto& record : center.history()) {
        REQUIRE(record.status == drone::CommandStatus::aborted);
    }
}

TEST_CASE("A1 aborting an unknown command id reports failure", "[a1][commands]") {
    drone::Simulation sim(4, drone::BackendKind::cpu,
                          drone::NeighborSearch::spatial_grid);
    drone::CommandCenter center;
    REQUIRE_FALSE(center.abort(9999, sim, 0.0));
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `ctest --preset dev --output-on-failure -R command_center`
Expected: compile error — `abort` and `CommandStatus::aborted` do not exist.

- [ ] **Step 3: Add the status and the disjointness helper**

In `src/control/command_center.hpp`, extend the status enum:

```cpp
enum class CommandStatus { queued, executing, completed, failed, aborted };
```

Add to the public interface, after `tick`:

```cpp
    void abort_all(ISwarmControl& simulation, double simulation_time);
    [[nodiscard]] bool abort(std::uint64_t id, ISwarmControl& simulation,
                             double simulation_time);

    // Both index vectors come from resolve() and are sorted and unique.
    [[nodiscard]] static bool disjoint(
        const std::vector<std::size_t>& lhs,
        const std::vector<std::size_t>& rhs) noexcept;
```

In `src/control/command_center.cpp`, add the case to `status_name`:

```cpp
    case CommandStatus::aborted: return "ABORTED";
```

and implement the helper:

```cpp
bool CommandCenter::disjoint(
    const std::vector<std::size_t>& lhs,
    const std::vector<std::size_t>& rhs) noexcept {
    auto left = lhs.begin();
    auto right = rhs.begin();
    while (left != lhs.end() && right != rhs.end()) {
        if (*left < *right) {
            ++left;
        } else if (*right < *left) {
            ++right;
        } else {
            return false;
        }
    }
    return true;
}
```

- [ ] **Step 4: Separate bookkeeping from removal in `finish`**

`finish` currently ends with `active_.reset()`, which Task 5 cannot use once
`active_` becomes a container. Remove that line so `finish` only updates the
record, and make `tick`'s existing call sites reset `active_` themselves:

```cpp
void CommandCenter::finish(
    PendingCommand& pending, CommandStatus status, double simulation_time,
    std::string failure) {
    CommandRecord* record = find_record(pending.id);
    if (record != nullptr) {
        record->status = status;
        record->finished_at = simulation_time;
        record->failure = std::move(failure);
    }
}
```

In `tick`, after each `finish(...)` call on the active command, add
`active_.reset();`. There are three such call sites in the second half of
`tick` (`"target contains no active drones"`, the `completion.reached` branch,
and the timeout branch) plus one in the promotion branch
(`"target resolved to no drones"`).

- [ ] **Step 5: Implement cancellation**

```cpp
void CommandCenter::abort_all(
    ISwarmControl& simulation, double simulation_time) {
    if (active_.has_value()) {
        simulation.hold_position(active_->indices);
        finish(*active_, CommandStatus::aborted, simulation_time,
               "aborted by operator");
        active_.reset();
    }
    for (PendingCommand& queued : pending_) {
        finish(queued, CommandStatus::aborted, simulation_time,
               "aborted by operator");
    }
    pending_.clear();
}

bool CommandCenter::abort(
    std::uint64_t id, ISwarmControl& simulation, double simulation_time) {
    if (active_.has_value() && active_->id == id) {
        // The command already executed, so the drones are moving. Neutralise
        // rather than merely dequeue.
        simulation.hold_position(active_->indices);
        finish(*active_, CommandStatus::aborted, simulation_time,
               "aborted by operator");
        active_.reset();
        return true;
    }
    for (auto it = pending_.begin(); it != pending_.end(); ++it) {
        if (it->id != id) continue;
        finish(*it, CommandStatus::aborted, simulation_time,
               "aborted by operator");
        pending_.erase(it);
        return true;
    }
    return false;
}
```

- [ ] **Step 6: Run tests to verify they pass**

Run: `ctest --preset dev --output-on-failure -R command_center`
Expected: PASS, including the pre-existing cases.

- [ ] **Step 7: Commit**

```bash
git add src/control/command_center.hpp src/control/command_center.cpp tests/test_command_center.cpp
git commit -m "feat(commands): add abort and abort_all, holding the drones an aborted command moved"
```

---

## Task 4: Command priority and pre-emption

**Files:**
- Modify: `src/control/command_center.hpp` (`CommandRequest`, `PendingCommand`), `src/control/command_center.cpp` (`issue`, `tick`), `src/control/command_recording.cpp`
- Test: `tests/test_command_center.cpp`, `tests/test_command_recording.cpp`

**Interfaces:**
- Consumes: `CommandCenter::abort` and `disjoint` from Task 3
- Produces: `CommandPriority { normal, immediate }`, `CommandRequest::priority`, and the `priority` field in the JSONL sidecar

- [ ] **Step 1: Write the failing test**

Append to `tests/test_command_center.cpp`:

```cpp
TEST_CASE("A1 an immediate command pre-empts the running one", "[a1][commands]") {
    drone::Simulation sim(8, drone::BackendKind::cpu,
                          drone::NeighborSearch::spatial_grid);
    drone::CommandCenter center;
    const drone::CommandRequest move{
        drone::CommandType::move_to, {drone::CommandTargetKind::all}, {40, 40, 8, 0},
        drone::CommandPriority::normal};
    const drone::CommandRequest stop{
        drone::CommandType::hold, {drone::CommandTargetKind::all}, {},
        drone::CommandPriority::immediate};

    const auto moving = center.issue(move, {}, 8, 0.0);
    REQUIRE(moving.has_value());
    center.tick(sim, 0.0);

    const auto holding = center.issue(stop, {}, 8, 1.0);
    REQUIRE(holding.has_value());
    center.tick(sim, 1.0);

    const drone::CommandRecord* moved = nullptr;
    const drone::CommandRecord* held = nullptr;
    for (const auto& record : center.history()) {
        if (record.id == *moving) moved = &record;
        if (record.id == *holding) held = &record;
    }
    REQUIRE(moved != nullptr);
    REQUIRE(held != nullptr);
    REQUIRE(moved->status == drone::CommandStatus::aborted);
    REQUIRE(held->status == drone::CommandStatus::executing);
}
```

Append to `tests/test_command_recording.cpp`:

```cpp
TEST_CASE("A1 priority round-trips through the sidecar", "[a1][recording]") {
    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / "a1-priority.jsonl";
    std::filesystem::remove(path);

    drone::GroupRegistry groups;
    drone::CommandRequest request{
        drone::CommandType::land, {drone::CommandTargetKind::all}, {},
        drone::CommandPriority::immediate};
    {
        drone::CommandSidecarRecorder recorder(path);
        recorder.record(request, {}, groups, 8, 1.0);
        recorder.stop();
    }

    const std::vector<drone::RecordedCommand> loaded =
        drone::load_command_sidecar(path);
    REQUIRE(loaded.size() == 1U);
    REQUIRE(loaded.front().request.priority == drone::CommandPriority::immediate);
    std::filesystem::remove(path);
}

TEST_CASE("A1 a sidecar without a priority field loads as normal", "[a1][recording]") {
    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / "a1-legacy.jsonl";
    {
        std::ofstream out(path);
        // A line written before this change: no "priority" key.
        out << R"({"t":1.0,"type":"land","target":"all","selection":[]})" << '\n';
    }
    const std::vector<drone::RecordedCommand> loaded =
        drone::load_command_sidecar(path);
    REQUIRE(loaded.size() == 1U);
    REQUIRE(loaded.front().request.priority == drone::CommandPriority::normal);
    std::filesystem::remove(path);
}
```

The API is `CommandSidecarRecorder::record(request, current_selection, groups,
drone_count, simulation_time)` and `load_command_sidecar(path)`, both declared
in `src/control/command_recording.hpp:22-41`. The second case pins backward
compatibility — read one existing line from a real sidecar and match its exact
key spelling before writing that literal, because the JSON shape above is
illustrative.

- [ ] **Step 2: Run tests to verify they fail**

Run: `ctest --preset dev --output-on-failure -R "command_center|command_recording"`
Expected: compile error — `CommandPriority` does not exist.

- [ ] **Step 3: Add the enum and the fields**

In `src/control/command_center.hpp`:

```cpp
enum class CommandPriority { normal, immediate };

struct CommandRequest {
    CommandType type = CommandType::hold;
    CommandTarget target;
    CommandParameters parameters;
    CommandPriority priority = CommandPriority::normal;
};
```

Add `CommandPriority priority = CommandPriority::normal;` to `PendingCommand`,
and copy it from the request wherever `PendingCommand` is populated in `issue`
and `issue_sequence`.

- [ ] **Step 4: Pre-empt in `tick`**

`issue` keeps its signature — pre-emption happens where the simulation handle
exists. At the very top of `CommandCenter::tick`, before the existing promotion
logic:

```cpp
    for (auto it = pending_.begin(); it != pending_.end(); ++it) {
        if (it->priority != CommandPriority::immediate) continue;
        PendingCommand urgent = std::move(*it);
        pending_.erase(it);
        if (active_.has_value() && !disjoint(active_->indices, urgent.indices)) {
            simulation.hold_position(active_->indices);
            finish(*active_, CommandStatus::aborted, simulation_time,
                   "pre-empted by an immediate command");
            active_.reset();
        }
        pending_.push_front(std::move(urgent));
        break;
    }
```

Taking only the first immediate command per tick keeps the loop's iterator
valid and preserves issue order among several immediate commands.

- [ ] **Step 5: Round-trip the field in the sidecar**

In `src/control/command_recording.cpp`, beside the existing `type_token` /
`parse_type` pair, add:

```cpp
[[nodiscard]] std::string_view priority_token(CommandPriority priority) noexcept {
    return priority == CommandPriority::immediate ? "immediate" : "normal";
}

[[nodiscard]] CommandPriority parse_priority(std::string_view token) noexcept {
    return token == "immediate" ? CommandPriority::immediate
                                : CommandPriority::normal;
}
```

Write `"priority"` into the JSON object beside `"type"`, and on parse default a
missing field to `CommandPriority::normal` so existing recordings still load.

- [ ] **Step 6: Run tests to verify they pass**

Run: `ctest --preset dev --output-on-failure -R "command_center|command_recording"`
Expected: PASS.

- [ ] **Step 7: Commit**

```bash
git add src/control/command_center.hpp src/control/command_center.cpp src/control/command_recording.cpp tests/test_command_center.cpp tests/test_command_recording.cpp
git commit -m "feat(commands): add immediate priority that pre-empts an overlapping running command"
```

---

## Task 5: Concurrent commands on disjoint targets

**Files:**
- Modify: `src/control/command_center.hpp:127` (`active_`), `src/control/command_center.cpp` (`tick`, `abort`, `abort_all`, `pending_count`)
- Test: `tests/test_command_center.cpp`

**Interfaces:**
- Consumes: `CommandCenter::disjoint` (Task 3), `CommandPriority` (Task 4)
- Produces: `std::vector<PendingCommand> active_` — the invariant is one in-flight command **per drone**, not one globally

- [ ] **Step 1: Write the failing test**

Append to `tests/test_command_center.cpp`:

```cpp
TEST_CASE("A1 disjoint targets execute concurrently", "[a1][commands]") {
    drone::Simulation sim(8, drone::BackendKind::cpu,
                          drone::NeighborSearch::spatial_grid);
    drone::CommandCenter center;
    const auto alpha = center.groups().create("Alpha");
    const auto bravo = center.groups().create("Bravo");
    REQUIRE(alpha.has_value());
    REQUIRE(bravo.has_value());
    REQUIRE(center.groups().assign(*alpha, std::array<std::size_t, 2>{0, 1}, 8));
    REQUIRE(center.groups().assign(*bravo, std::array<std::size_t, 2>{4, 5}, 8));

    drone::CommandRequest first{drone::CommandType::move_to, {}, {40, 40, 8, 0}};
    first.target = {drone::CommandTargetKind::group, *alpha, 0};
    drone::CommandRequest second{drone::CommandType::move_to, {}, {10, 10, 8, 0}};
    second.target = {drone::CommandTargetKind::group, *bravo, 0};

    const auto a = center.issue(first, {}, 8, 0.0);
    const auto b = center.issue(second, {}, 8, 0.0);
    REQUIRE(a.has_value());
    REQUIRE(b.has_value());

    center.tick(sim, 0.0);

    std::size_t executing = 0;
    for (const auto& record : center.history()) {
        if (record.status == drone::CommandStatus::executing) ++executing;
    }
    REQUIRE(executing == 2U);
}

TEST_CASE("A1 overlapping targets serialise in issue order", "[a1][commands]") {
    drone::Simulation sim(8, drone::BackendKind::cpu,
                          drone::NeighborSearch::spatial_grid);
    drone::CommandCenter center;
    const drone::CommandRequest move{
        drone::CommandType::move_to, {drone::CommandTargetKind::all}, {40, 40, 8, 0}};
    const auto first = center.issue(move, {}, 8, 0.0);
    const auto second = center.issue(move, {}, 8, 0.0);
    REQUIRE(first.has_value());
    REQUIRE(second.has_value());

    center.tick(sim, 0.0);

    for (const auto& record : center.history()) {
        if (record.id == *first) {
            REQUIRE(record.status == drone::CommandStatus::executing);
        }
        if (record.id == *second) {
            REQUIRE(record.status == drone::CommandStatus::queued);
        }
    }
}
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `ctest --preset dev --output-on-failure -R command_center`
Expected: the concurrency case fails — only one command reaches `executing`.

- [ ] **Step 3: Change the active slot to a container**

In `src/control/command_center.hpp`:

```cpp
    std::vector<PendingCommand> active_;
```

and update `pending_count` to keep its existing meaning (queued plus in flight):

```cpp
    [[nodiscard]] std::size_t pending_count() const noexcept {
        return pending_.size() + active_.size();
    }
```

- [ ] **Step 4: Rewrite promotion and completion in `tick`**

Replace the body of `tick` after the immediate-priority block from Task 4:

```cpp
    // Promote every pending command whose target set is disjoint from all
    // running commands AND from every earlier pending command. The second
    // clause preserves per-drone issue order: two commands aimed at the same
    // drone still run in the order they were issued, and head-of-line blocking
    // is confined to the overlapping target set.
    bool promoted_any = true;
    while (promoted_any) {
        promoted_any = false;
        for (std::size_t index = 0; index < pending_.size(); ++index) {
            bool blocked = false;
            for (const PendingCommand& running : active_) {
                if (!disjoint(pending_[index].indices, running.indices)) {
                    blocked = true;
                    break;
                }
            }
            for (std::size_t earlier = 0; !blocked && earlier < index; ++earlier) {
                if (!disjoint(pending_[index].indices, pending_[earlier].indices)) {
                    blocked = true;
                }
            }
            if (blocked) continue;

            PendingCommand promoted = std::move(pending_[index]);
            pending_.erase(pending_.begin() + static_cast<std::ptrdiff_t>(index));
            CommandRecord* record = find_record(promoted.id);
            if (record == nullptr) {
                promoted_any = true;
                break;
            }
            record->status = CommandStatus::executing;
            record->started_at = simulation_time;
            if (promoted.indices.empty()) {
                finish(promoted, CommandStatus::failed, simulation_time,
                       "target resolved to no drones");
                promoted_any = true;
                break;
            }
            execute(simulation, promoted, *record);
            promoted.just_started = true;
            active_.push_back(std::move(promoted));
            promoted_any = true;
            break;
        }
    }

    // Advance every running command, then drop the ones that finished.
    for (PendingCommand& running : active_) {
        CommandRecord* record = find_record(running.id);
        if (record == nullptr) continue;
        if (running.just_started) {
            running.just_started = false;
            continue;
        }
        const CompletionResult completion =
            simulation.completion(running.indices, running.gate);
        if (!completion.saw_active) {
            finish(running, CommandStatus::failed, simulation_time,
                   "target contains no active drones");
        } else if (completion.reached) {
            finish(running, CommandStatus::completed, simulation_time);
        } else if (simulation_time - record->started_at >= running.timeout) {
            finish(running, CommandStatus::failed, simulation_time,
                   "completion gate timed out");
        }
    }
    active_.erase(
        std::remove_if(active_.begin(), active_.end(),
                       [this](const PendingCommand& running) {
                           const CommandRecord* record = find_record(running.id);
                           return record == nullptr ||
                                  (record->status != CommandStatus::executing);
                       }),
        active_.end());
```

`find_record` is non-const, so the lambda captures `this` and calls it
directly; if the compiler objects to constness, add a `const` overload rather
than casting.

Note the `just_started` handling: the original code cleared the flag and then
evaluated completion in the same tick. Preserving that ordering exactly matters
for the golden traces, so the `continue` above is deliberate — it reproduces
the original behaviour where a freshly promoted command is not evaluated for
completion until the following tick.

- [ ] **Step 5: Update `abort` and `abort_all` for the container**

```cpp
void CommandCenter::abort_all(
    ISwarmControl& simulation, double simulation_time) {
    for (PendingCommand& running : active_) {
        simulation.hold_position(running.indices);
        finish(running, CommandStatus::aborted, simulation_time,
               "aborted by operator");
    }
    active_.clear();
    for (PendingCommand& queued : pending_) {
        finish(queued, CommandStatus::aborted, simulation_time,
               "aborted by operator");
    }
    pending_.clear();
}

bool CommandCenter::abort(
    std::uint64_t id, ISwarmControl& simulation, double simulation_time) {
    for (auto it = active_.begin(); it != active_.end(); ++it) {
        if (it->id != id) continue;
        simulation.hold_position(it->indices);
        finish(*it, CommandStatus::aborted, simulation_time,
               "aborted by operator");
        active_.erase(it);
        return true;
    }
    for (auto it = pending_.begin(); it != pending_.end(); ++it) {
        if (it->id != id) continue;
        finish(*it, CommandStatus::aborted, simulation_time,
               "aborted by operator");
        pending_.erase(it);
        return true;
    }
    return false;
}
```

Update Task 4's pre-emption block the same way: iterate `active_` and abort
every running command that overlaps the immediate one, rather than checking a
single `active_`.

- [ ] **Step 6: Run the full suite**

Run: `ctest --preset dev --output-on-failure`
Expected: all cases pass, including `test_golden_trace`. If a golden trace
fails here, stop — this task was meant to be behaviour-preserving for a single
command, so a trace diff means the promotion or completion ordering changed.
Fix the ordering rather than the fixture.

- [ ] **Step 7: Commit**

```bash
git add src/control/command_center.hpp src/control/command_center.cpp tests/test_command_center.cpp
git commit -m "feat(commands): run commands concurrently on disjoint targets, one in-flight command per drone"
```

---

## Task 6: Wire abort and immediate commands into the GCS

**Files:**
- Modify: `src/render/live/source.hpp`, `src/render/live/source.cpp`, `src/render/gcs_panel.cpp`
- Test: `tests/test_live_source.cpp`

**Interfaces:**
- Consumes: `CommandCenter::abort_all`, `CommandCenter::abort`, `CommandPriority`
- Produces: `LiveSource::abort_all()`, `LiveSource::abort(std::uint64_t)` — `GcsPanel` never holds an `ISwarmControl&` itself

- [ ] **Step 1: Write the failing test**

Append to `tests/test_live_source.cpp`:

```cpp
TEST_CASE("A1 LiveSource exposes cancellation without an ISwarmControl", "[a1][live]") {
    drone::render::LiveSource live(16, drone::BackendKind::cpu);
    const drone::CommandRequest move{
        drone::CommandType::move_to, {drone::CommandTargetKind::all}, {30, 30, 8, 0}};
    const auto id = live.issue_command(move, {});
    REQUIRE(id.has_value());
    live.advance(0.02);
    live.abort_all();
    REQUIRE(live.command_center().pending_count() == 0U);
}
```

`LiveSource::command_center()` is declared at `src/render/live/source.hpp:50`;
the member is `command_center_` and the simulation clock is `time()` / `sim_time_`.

- [ ] **Step 2: Run test to verify it fails**

Run: `ctest --preset dev --output-on-failure -R live_source`
Expected: compile error — `abort_all` is not a member of `LiveSource`.

- [ ] **Step 3: Add the pass-throughs**

In `src/render/live/source.hpp`, beside `issue_command`:

```cpp
    void abort_all();
    bool abort(std::uint64_t id);
```

In `src/render/live/source.cpp`, forward to the command center with the
simulation `LiveSource` already owns:

```cpp
void LiveSource::abort_all() {
    if (simulation_ == nullptr) return;
    command_center_.abort_all(*simulation_, sim_time_);
}

bool LiveSource::abort(std::uint64_t id) {
    if (simulation_ == nullptr) return false;
    return command_center_.abort(id, *simulation_, sim_time_);
}
```

Match the real member names for the command center and the simulation-time
accessor as they appear in `source.hpp`.

- [ ] **Step 4: Add the always-visible abort control**

In `src/render/gcs_panel.cpp`, in `draw_global_controls` — which renders in the
OVERVIEW section and is therefore reachable without changing section — add
before the pause control:

```cpp
    if (live != nullptr) {
        ImGui::PushStyleColor(ImGuiCol_Button, IM_COL32(160, 40, 40, 255));
        if (ImGui::Button("ABORT ALL COMMANDS")) {
            live->abort_all();
        }
        ImGui::PopStyleColor();
    }
```

In `GcsPanel::issue`, mark the two stopping verbs as immediate:

```cpp
    CommandRequest request{type, target, parameters};
    if (type == CommandType::hold || type == CommandType::land) {
        request.priority = CommandPriority::immediate;
    }
```

- [ ] **Step 5: Run tests to verify they pass**

Run: `ctest --preset dev --output-on-failure`
Expected: PASS.

- [ ] **Step 6: Verify in the running product**

Run:

```powershell
cmake --build --preset dev
.\out\build\dev\drone-view.exe --live --backend cpu --drones 200
```

Press `G`, issue `Take off`, then a `Move to`, then press ABORT ALL COMMANDS
while the swarm is in transit. Expected: the swarm stops where it is rather
than continuing to the waypoint, and the command history shows `ABORTED`.

- [ ] **Step 7: Commit**

```bash
git add src/render/live/source.hpp src/render/live/source.cpp src/render/gcs_panel.cpp tests/test_live_source.cpp
git commit -m "feat(gcs): add an always-visible abort control and issue hold/land as immediate"
```

---

## Task 7: Gate the environment-pack state changes

**Files:**
- Modify: `src/render/live/source.cpp:99-113`
- Test: `tests/test_live_source.cpp`

**Interfaces:**
- Consumes: `CommandCenter::issue`, `CommandType::set_altitude`
- Produces: nothing new; establishes that `set_default_altitude` leaves a `CommandRecord`

- [ ] **Step 1: Write the failing test**

Append to `tests/test_live_source.cpp`:

```cpp
TEST_CASE("A3 changing the default altitude leaves a command record", "[a3][live]") {
    drone::render::LiveSource live(16, drone::BackendKind::cpu);
    live.advance(0.02);
    const std::size_t before = live.command_center().history().size();

    live.set_default_altitude(14.0F);
    live.advance(0.02);

    REQUIRE(live.command_center().history().size() > before);
    const auto& record = live.command_center().history().back();
    REQUIRE(record.type == drone::CommandType::set_altitude);
    REQUIRE(record.parameters.value == Catch::Approx(14.0F));
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `ctest --preset dev --output-on-failure -R live_source`
Expected: FAIL — the history size is unchanged, because `set_default_altitude`
calls `simulation_->takeoff` directly.

- [ ] **Step 3: Route the call through the queue**

Replace `LiveSource::set_default_altitude`:

```cpp
void LiveSource::set_default_altitude(float altitude) {
    default_altitude_ = std::max(altitude, 0.1F);
    if (steps_ == 0) return;
    // A pack switch is a swarm state change, so it goes through the queue like
    // every other one: recorded, gated, and present in the command sidecar.
    CommandRequest request{
        CommandType::set_altitude, {CommandTargetKind::all}, {}};
    request.parameters.value = default_altitude_;
    static_cast<void>(command_center_.issue(
        request, {}, count_, sim_time_));
}
```

`CommandType::set_altitude` is the honest verb here: the previous code called
`takeoff`, but the swarm is already airborne when a pack is switched, and
`ISwarmControl::set_altitude` is what that means.

- [ ] **Step 4: Route `set_obstacles` the same way**

`set_obstacles` mutates obstacle state rather than drone state, so it does not
map to a `CommandType`. Leave the simulation call in place and confirm it does
not touch drone position or velocity — read `Simulation::set_obstacles` and
verify. If it does move drones, stop and report; that is a larger change than
this task.

- [ ] **Step 5: Run tests to verify they pass**

Run: `ctest --preset dev --output-on-failure`
Expected: PASS.

- [ ] **Step 6: Verify the invariant**

Run: `grep -n "simulation_->takeoff\|simulation_->set_waypoint" src/render/live/source.cpp`
Expected: only the constructor's two calls remain — Task 8 removes those.

- [ ] **Step 7: Commit**

```bash
git add src/render/live/source.cpp tests/test_live_source.cpp
git commit -m "fix(live): route pack-switch altitude changes through the command queue"
```

---

## Task 8: Gate the startup sequence

**Files:**
- Modify: `src/render/live/source.cpp:17-24`
- Test: `tests/test_live_source.cpp`, `tests/test_golden_trace.cpp` (may need fixture review)

**Interfaces:**
- Consumes: `CommandCenter::issue_sequence`
- Produces: the invariant **every mutation of swarm state originates from a `CommandRecord`**

- [ ] **Step 1: Write the failing test**

```cpp
TEST_CASE("A3 startup is an issued command sequence, not a direct mutation", "[a3][live]") {
    drone::render::LiveSource live(16, drone::BackendKind::cpu);
    REQUIRE(live.command_center().pending_count() == 2U);   // takeoff + waypoint
    live.advance(0.02);
    REQUIRE(live.command_center().history().size() >= 2U);
    REQUIRE(live.command_center().history().front().type == drone::CommandType::takeoff);
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `ctest --preset dev --output-on-failure -R live_source`
Expected: FAIL — `pending_count()` is 0 because the constructor mutated
directly.

- [ ] **Step 3: Replace the constructor calls with a sequence**

```cpp
LiveSource::LiveSource(std::size_t count, BackendKind backend)
    : count_(count), backend_kind_(backend), operations_(count) {
    simulation_ = std::make_unique<Simulation>(
        count, backend, NeighborSearch::spatial_grid);
    // Startup is a command sequence so it is recorded, gated and replayable
    // like any operator action. The behaviour is unchanged: the swarm still
    // takes off and still converges on the same waypoint.
    CommandRequest takeoff{CommandType::takeoff, {CommandTargetKind::all}, {}};
    takeoff.parameters.value = default_altitude_;
    CommandRequest waypoint{CommandType::move_to, {CommandTargetKind::all}, {}};
    waypoint.parameters.x = 80.0F;
    waypoint.parameters.y = 80.0F;
    waypoint.parameters.z = default_altitude_;
    const std::array<CommandRequest, 2> startup{takeoff, waypoint};
    static_cast<void>(command_center_.issue_sequence(startup, {}, count_, 0.0));
}
```

Check how `CommandType::takeoff` reads its altitude in
`CommandCenter::execute` — if it takes `parameters.z` rather than
`parameters.value`, set that field instead. Do not guess; read `execute`.

- [ ] **Step 4: Run tests to verify they pass**

Run: `ctest --preset dev --output-on-failure -R live_source`
Expected: PASS.

- [ ] **Step 5: Run the full suite and inspect any golden-trace failure**

Run: `ctest --preset dev --output-on-failure`

The startup state now arrives one tick later than before, so
`tests/test_golden_trace.cpp` may fail legitimately. If it does, diff the first
ticks and confirm the only difference is a one-tick shift in when takeoff is
applied — not a different trajectory, different ordering, or a different final
state.

- [ ] **Step 6: Regenerate the fixtures only with a justification**

If and only if Step 5 confirms a pure one-tick shift, regenerate via
`scripts/export_golden_traces.py` and record the evidence in the commit
message:

```
The golden traces shift by exactly one control tick because startup now
executes through the command queue on the first advance instead of in the
constructor. Verified: positions at tick N+1 after the change equal positions
at tick N before it, for all 16 drones, and the final state is identical.
```

If the diff is anything other than that, stop and report — the change was
meant to be behaviour-preserving.

- [ ] **Step 7: Commit**

```bash
git add src/render/live/source.cpp tests/test_live_source.cpp
git commit -m "fix(live): issue the startup takeoff and waypoint as a recorded command sequence"
```

---

## Task 9: The operator feedback channel

**Files:**
- Create: `src/render/gcs_feedback.hpp`, `tests/test_gcs_feedback.cpp`
- Modify: `src/render/gcs_panel.hpp:69` (`message_`), `src/render/gcs_panel.cpp:123-139,217,527,620`, `CMakeLists.txt`

**Interfaces:**
- Consumes: nothing
- Produces:
  - `enum class FeedbackSeverity { info, success, warning, error }`
  - `enum class GcsSection { overview = 0, swarm = 1, drones = 2, mission = 3, telemetry = 4, events = 5 }` — values match the section combo at `gcs_panel.cpp:700`
  - `struct FeedbackEntry { double at; FeedbackSeverity severity; GcsSection section; std::string text; }`
  - `class FeedbackLog` with `push(FeedbackEntry)`, `visible(GcsSection, double now)`, `static constexpr double lifetime_seconds = 8.0`

- [ ] **Step 1: Write the failing test**

Create `tests/test_gcs_feedback.cpp`:

```cpp
#include "render/gcs_feedback.hpp"

#include <catch2/catch_test_macros.hpp>

using drone::render::FeedbackEntry;
using drone::render::FeedbackLog;
using drone::render::FeedbackSeverity;
using drone::render::GcsSection;

TEST_CASE("A4 feedback is addressed to the section that produced it", "[a4][feedback]") {
    FeedbackLog log;
    log.push({1.0, FeedbackSeverity::error, GcsSection::drones, "name is empty"});
    REQUIRE(log.visible(GcsSection::drones, 1.0).size() == 1U);
    REQUIRE(log.visible(GcsSection::mission, 1.0).empty());
}

TEST_CASE("A4 feedback expires", "[a4][feedback]") {
    FeedbackLog log;
    log.push({1.0, FeedbackSeverity::info, GcsSection::swarm, "Land ordered, 12 drones"});
    REQUIRE(log.visible(GcsSection::swarm, 1.0).size() == 1U);
    REQUIRE(log.visible(GcsSection::swarm, 1.0 + FeedbackLog::lifetime_seconds + 0.1).empty());
}

TEST_CASE("A4 the feedback log is bounded", "[a4][feedback]") {
    FeedbackLog log;
    for (std::size_t i = 0; i < FeedbackLog::capacity * 3U; ++i) {
        log.push({1.0, FeedbackSeverity::info, GcsSection::events, "tick"});
    }
    REQUIRE(log.visible(GcsSection::events, 1.0).size() <= FeedbackLog::capacity);
}
```

- [ ] **Step 2: Register and run to verify it fails**

Add `tests/test_gcs_feedback.cpp` to the `swarm_tests` source list.
Run: `cmake --preset dev && cmake --build --preset dev`
Expected: compile error — `render/gcs_feedback.hpp` does not exist.

- [ ] **Step 3: Write the header**

Create `src/render/gcs_feedback.hpp`:

```cpp
#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace drone::render {

enum class FeedbackSeverity { info, success, warning, error };

// Values match the section combo order in gcs_panel.cpp.
enum class GcsSection {
    overview = 0, swarm = 1, drones = 2, mission = 3, telemetry = 4, events = 5
};

struct FeedbackEntry {
    double at = 0.0;
    FeedbackSeverity severity = FeedbackSeverity::info;
    GcsSection section = GcsSection::overview;
    std::string text;
};

class FeedbackLog {
public:
    static constexpr std::size_t capacity = 16;
    static constexpr double lifetime_seconds = 8.0;

    void push(FeedbackEntry entry) {
        if (entries_.size() == capacity) entries_.erase(entries_.begin());
        entries_.push_back(std::move(entry));
    }

    [[nodiscard]] std::vector<const FeedbackEntry*> visible(
        GcsSection section, double now) const {
        std::vector<const FeedbackEntry*> result;
        for (const FeedbackEntry& entry : entries_) {
            if (entry.section != section) continue;
            if (now - entry.at > lifetime_seconds) continue;
            result.push_back(&entry);
        }
        return result;
    }

private:
    std::vector<FeedbackEntry> entries_;
};

}  // namespace drone::render
```

- [ ] **Step 4: Run tests to verify they pass**

Run: `ctest --preset dev --output-on-failure -R feedback`
Expected: PASS.

- [ ] **Step 5: Replace `message_` in the panel**

In `src/render/gcs_panel.hpp`, remove `std::array<char, 96> message_{};` and
add `#include "render/gcs_feedback.hpp"` plus `FeedbackLog feedback_;`.

In `GcsPanel::issue`, report what was ordered and to how many drones rather
than an opaque id:

```cpp
    const CommandRequest request{type, target, parameters};
    const auto id = live->issue_command(request, selection.indices());
    const double now = live->time();
    if (id.has_value()) {
        const std::size_t affected = live->command_center().history().back().affected_count;
        feedback_.push({now, FeedbackSeverity::success, GcsSection::swarm,
                        std::string(CommandCenter::type_name(type)) +
                            " ordered, " + std::to_string(affected) + " drones"});
    } else {
        feedback_.push({now, FeedbackSeverity::error, GcsSection::swarm,
                        "Command queue is full - abort or wait"});
    }
```

Replace the three `ImGui::TextDisabled(message_.data())` call sites (:217,
:527, :620) with a helper that renders `feedback_.visible(section, now)` in
severity colour:

```cpp
void GcsPanel::draw_feedback(GcsSection section, double now) const {
    for (const FeedbackEntry* entry : feedback_.visible(section, now)) {
        ImU32 colour = IM_COL32(200, 200, 200, 255);
        if (entry->severity == FeedbackSeverity::success) colour = IM_COL32(120, 200, 120, 255);
        if (entry->severity == FeedbackSeverity::warning) colour = IM_COL32(220, 180, 80, 255);
        if (entry->severity == FeedbackSeverity::error) colour = IM_COL32(220, 90, 90, 255);
        ImGui::PushStyleColor(ImGuiCol_Text, colour);
        ImGui::TextUnformatted(entry->text.c_str());
        ImGui::PopStyleColor();
    }
}
```

Declare `draw_feedback` in the header and pass the matching `GcsSection` at
each of the three call sites.

- [ ] **Step 6: Run the full suite**

Run: `ctest --preset dev --output-on-failure`
Expected: PASS.

- [ ] **Step 7: Commit**

```bash
git add src/render/gcs_feedback.hpp src/render/gcs_panel.hpp src/render/gcs_panel.cpp tests/test_gcs_feedback.cpp CMakeLists.txt
git commit -m "feat(gcs): replace the shared status string with per-section severity feedback"
```

---

## Task 10: Group operations report why they failed

**Files:**
- Modify: `src/control/group_registry.hpp`, `src/control/group_registry.cpp`, `src/render/gcs_panel.cpp:240-270`
- Test: `tests/test_gcs_panel_state.cpp`, `tests/test_command_center.cpp` (group cases live there)

**Interfaces:**
- Consumes: `FeedbackLog` (Task 9)
- Produces: `enum class GroupError { none, name_empty, name_taken, registry_full, not_found, selection_empty }` and `GroupRegistry::last_error()`

- [ ] **Step 1: Write the failing test**

Append to `tests/test_gcs_panel_state.cpp`:

```cpp
#include "control/group_registry.hpp"

TEST_CASE("A4 the registry reports why a create failed", "[a4][groups]") {
    drone::GroupRegistry groups;
    REQUIRE_FALSE(groups.create("").has_value());
    REQUIRE(groups.last_error() == drone::GroupError::name_empty);

    REQUIRE(groups.create("Alpha").has_value());
    REQUIRE_FALSE(groups.create("Alpha").has_value());
    REQUIRE(groups.last_error() == drone::GroupError::name_taken);
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `ctest --preset dev --output-on-failure -R groups`
Expected: compile error — `GroupError` does not exist.

- [ ] **Step 3: Add the error enum and set it**

In `src/control/group_registry.hpp`:

```cpp
enum class GroupError {
    none, name_empty, name_taken, registry_full, not_found, selection_empty
};
```

Add `[[nodiscard]] GroupError last_error() const noexcept { return last_error_; }`
and a `mutable GroupError last_error_ = GroupError::none;` member.

In `src/control/group_registry.cpp`, set `last_error_` on each failing return
in `create`, `rename`, `assign`, `unassign` and `erase`, and reset it to
`GroupError::none` at the top of each successful path.

- [ ] **Step 4: Surface the failures in the panel**

In `src/render/gcs_panel.cpp`, replace the discarded results:

```cpp
    ImGui::BeginDisabled(group_name_[0] == '\0');
    if (ImGui::Button("Create group")) {
        const auto id = groups.create(
            group_name_.data(), group_colors[color_index_++ % group_colors.size()]);
        if (id.has_value()) {
            selected_group_ = *id;
            target_group_ = *id;
            feedback_.push({now, FeedbackSeverity::success, GcsSection::drones,
                            std::string("Group created: ") + group_name_.data()});
        } else {
            feedback_.push({now, FeedbackSeverity::error, GcsSection::drones,
                            std::string("Cannot create group: ") +
                                std::string(group_error_text(groups.last_error()))});
        }
    }
    ImGui::EndDisabled();
```

Apply the same shape to `Rename`, `Assign selection`, `Unassign` and
`Delete group`, replacing every `static_cast<void>(...)` with a checked call.
Add the small mapping helper beside `draw_groups`:

```cpp
[[nodiscard]] std::string_view group_error_text(GroupError error) noexcept {
    switch (error) {
    case GroupError::name_empty: return "the name is empty";
    case GroupError::name_taken: return "that name is already used";
    case GroupError::registry_full: return "the group registry is full";
    case GroupError::not_found: return "the group no longer exists";
    case GroupError::selection_empty: return "nothing is selected";
    case GroupError::none: return "unknown reason";
    }
    return "unknown reason";
}
```

- [ ] **Step 5: Run tests to verify they pass**

Run: `ctest --preset dev --output-on-failure`
Expected: PASS.

- [ ] **Step 6: Verify in the running product**

Launch `drone-view --live --backend cpu --drones 200`, press `G`, go to
DRONES, and press `Create group` with an empty name. Expected: the button is
disabled; type a name, create it, then try the same name again and read the
red "that name is already used".

- [ ] **Step 7: Commit**

```bash
git add src/control/group_registry.hpp src/control/group_registry.cpp src/render/gcs_panel.cpp tests/test_gcs_panel_state.cpp
git commit -m "fix(gcs): report why a group operation failed instead of discarding the result"
```

---

## Task 11: Separation warnings become a counter, alerts get their own lane

**Files:**
- Modify: `src/control/operations_monitor.hpp:36-66`, `src/control/operations_monitor.cpp:204-212`, `src/render/gcs_panel.cpp` (events section)
- Test: `tests/test_operations_monitor.cpp`

**Interfaces:**
- Consumes: `TelemetrySnapshot::separation_warning_pairs` — already populated (`operations_monitor.hpp:27`), so the counter needs no new measurement
- Produces: `OperationsMonitor::alerts()` returning a second `BoundedEventLog` that separation warnings never enter

- [ ] **Step 1: Write the failing test**

Append to `tests/test_operations_monitor.cpp`:

```cpp
TEST_CASE("A4 sustained separation warnings cannot evict a crash", "[a4][events]") {
    drone::OperationsMonitor monitor(64);
    monitor.alerts_for_test().push(
        {0, 1.0, drone::OperationEventKind::crash,
         drone::EventSubjectKind::drone, 7, 1, 0.0F, {}});

    for (std::size_t i = 0; i < drone::BoundedEventLog::maximum_events * 2U; ++i) {
        monitor.events_for_test().push(
            {0, 2.0, drone::OperationEventKind::separation_warning,
             drone::EventSubjectKind::none, 0, 3, 1.2F, {}});
    }

    REQUIRE(monitor.alerts().size() == 1U);
    REQUIRE(monitor.alerts().newest(0)->kind == drone::OperationEventKind::crash);
}
```

If `OperationsMonitor` exposes no mutable accessors, add narrow test-only ones
named exactly as above rather than making the logs public.

- [ ] **Step 2: Run test to verify it fails**

Run: `ctest --preset dev --output-on-failure -R operations_monitor`
Expected: compile error — `alerts()` does not exist.

- [ ] **Step 3: Add the alert lane**

In `src/control/operations_monitor.hpp`, add a second `BoundedEventLog alerts_;`
with an `alerts()` accessor beside the existing event-log accessor. Route
`crash`, `crash_batch`, `command_failed` and `command_timeout` into `alerts_`
in addition to the main log; leave `separation_warning`,
`transition_phase` and `gate_completed` in the main log only.

- [ ] **Step 4: Stop emitting repeated separation warnings**

`collect_separation_event` currently emits every 2 s for as long as any pair is
inside 2.0 m. Emit only on the *transition* into a warning state, so the log
records "separation dropped below 2.0 m" once rather than continuously:

```cpp
void OperationsMonitor::collect_separation_event(double simulation_time) noexcept {
    const bool warning_now = telemetry_.separation_warning_pairs != 0U;
    if (warning_now && !separation_warning_active_) {
        emit({0, simulation_time, OperationEventKind::separation_warning,
              EventSubjectKind::none, 0, telemetry_.separation_warning_pairs,
              telemetry_.minimum_separation});
    }
    separation_warning_active_ = warning_now;
}
```

Add `bool separation_warning_active_ = false;` to the class and delete
`next_separation_event_time_` and its initialisation.

- [ ] **Step 5: Show the live counter in the EVENTS section**

In `src/render/gcs_panel.cpp`'s events section, render the current pair count
from telemetry above the log, so the state is visible without an event stream:

```cpp
    if (telemetry.separation_warning_pairs != 0U) {
        ImGui::PushStyleColor(ImGuiCol_Text, IM_COL32(220, 180, 80, 255));
        ImGui::Text("Separation < %.1f m: %zu pairs (min %.2f m)",
                    static_cast<double>(OperationsMonitor::separation_warning_distance),
                    telemetry.separation_warning_pairs,
                    static_cast<double>(telemetry.minimum_separation));
        ImGui::PopStyleColor();
    }
```

Render the alert lane above the main event stream in the same section.

- [ ] **Step 6: Run tests to verify they pass**

Run: `ctest --preset dev --output-on-failure`
Expected: PASS.

- [ ] **Step 7: Commit**

```bash
git add src/control/operations_monitor.hpp src/control/operations_monitor.cpp src/render/gcs_panel.cpp tests/test_operations_monitor.cpp
git commit -m "fix(events): fold repeated separation warnings into a counter and give alerts their own lane"
```

---

## Task 12: A font that can draw Turkish

**Files:**
- Create: `assets/fonts/DejaVuSans.ttf` (or the chosen equivalent)
- Modify: `src/render/hud.cpp:584-586`, `docs/asset-licenses.md`, `CMakeLists.txt` (asset path if fonts need registering)

**Interfaces:**
- Consumes: `DRONE_ASSET_DIR` (defined at `CMakeLists.txt:213`)
- Produces: an ImGui font atlas covering Latin Extended-A

- [ ] **Step 1: Choose and record the font**

Pick one with unambiguous redistribution rights — DejaVu Sans (permissive
Bitstream-derived licence) or Noto Sans (SIL OFL 1.1). `docs/asset-licenses.md`
already records that no asset in this repository has established
redistribution rights; adding a font of unclear provenance would deepen that
problem, so the licence file and the font land in the same commit.

Add a row to `docs/asset-licenses.md` naming the file, the upstream source URL,
the licence, and the date retrieved.

- [ ] **Step 2: Write the failing test**

There is no headless ImGui context in the test target, so verify the glyph
range at the source rather than by rendering. Append to
`tests/test_gcs_panel_state.cpp`:

```cpp
#include <filesystem>

TEST_CASE("A2 a Latin Extended-A font ships with the assets", "[a2][fonts]") {
    const std::filesystem::path font =
        std::filesystem::path(DRONE_ASSET_DIR) / "fonts" / "DejaVuSans.ttf";
    REQUIRE(std::filesystem::exists(font));
    REQUIRE(std::filesystem::file_size(font) > 100000U);
}
```

- [ ] **Step 3: Run test to verify it fails**

Run: `ctest --preset dev --output-on-failure -R fonts`
Expected: FAIL — the file does not exist.

- [ ] **Step 4: Add the font and load it with the right range**

Place the file at `assets/fonts/DejaVuSans.ttf`, then replace the font block in
`src/render/hud.cpp`:

```cpp
    ImFontConfig font_config;
    font_config.SizePixels = 13.0F * content_scale_;
    static const ImWchar ranges[] = {
        0x0020, 0x00FF,   // Basic Latin + Latin-1 Supplement
        0x0100, 0x017F,   // Latin Extended-A: covers ğ Ğ ı İ ş Ş
        0,
    };
    const std::string font_path =
        std::string(DRONE_ASSET_DIR) + "/fonts/DejaVuSans.ttf";
    if (io.Fonts->AddFontFromFileTTF(
            font_path.c_str(), font_config.SizePixels, &font_config, ranges) ==
        nullptr) {
        io.Fonts->AddFontDefault(&font_config);
    }
```

The fallback matters: a missing asset must degrade to the current behaviour
rather than crash the renderer.

- [ ] **Step 5: Run tests and verify visually**

Run: `ctest --preset dev --output-on-failure -R fonts`
Expected: PASS.

Then launch `drone-view --live --backend cpu --drones 50`, press `G`, and
temporarily change one button label to `"Kalkış yap"` to confirm `ı` and `ş`
render. Revert the label before committing — Task 13 does the real migration.

- [ ] **Step 6: Commit**

```bash
git add assets/fonts/DejaVuSans.ttf src/render/hud.cpp docs/asset-licenses.md tests/test_gcs_panel_state.cpp
git commit -m "feat(ui): load a Latin Extended-A font so Turkish text can be drawn"
```

---

## Task 13: String table and `gcs_panel.cpp` migration

**Files:**
- Create: `src/render/strings.hpp`, `src/render/strings.cpp`, `tests/test_strings.cpp`
- Modify: `src/render/gcs_panel.cpp`, `CMakeLists.txt`

**Interfaces:**
- Consumes: nothing
- Produces: `enum class StringId`, `std::string_view drone::render::tr(StringId)`

- [ ] **Step 1: Write the failing test**

Create `tests/test_strings.cpp`:

```cpp
#include "render/strings.hpp"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("A2 every string id resolves to a non-empty string", "[a2][strings]") {
    for (std::size_t i = 0; i < drone::render::string_id_count; ++i) {
        const auto id = static_cast<drone::render::StringId>(i);
        REQUIRE_FALSE(drone::render::tr(id).empty());
    }
}
```

- [ ] **Step 2: Register and run to verify it fails**

Add `tests/test_strings.cpp` to the `swarm_tests` source list.
Expected: compile error — `render/strings.hpp` does not exist.

- [ ] **Step 3: Write the table**

Create `src/render/strings.hpp`:

```cpp
#pragma once

#include <cstddef>
#include <string_view>

namespace drone::render {

enum class StringId {
    gcs_title,
    section_label,
    command_target,
    active_target,
    all_drones,
    current_selection,
    take_off,
    land,
    hold,
    change_formation,
    create_group,
    rename_group,
    assign_selection,
    unassign,
    select_group,
    delete_group,
    group_name,
    execute_mission,
    clear_mission,
    add_waypoint,
    abort_all_commands,
    command_queue_full,
    count_,
};

inline constexpr std::size_t string_id_count =
    static_cast<std::size_t>(StringId::count_);

[[nodiscard]] std::string_view tr(StringId id) noexcept;

}  // namespace drone::render
```

Create `src/render/strings.cpp` with a `switch` returning the current English
text for each id, and a `default`-free switch so adding an id without a string
is a compiler warning rather than a runtime surprise.

- [ ] **Step 4: Run test to verify it passes**

Run: `ctest --preset dev --output-on-failure -R strings`
Expected: PASS.

- [ ] **Step 5: Migrate `gcs_panel.cpp`**

Replace every user-visible literal in `src/render/gcs_panel.cpp` with
`tr(StringId::…)`, adding ids as needed and keeping the table test green.
ImGui takes `const char*`, so use `tr(id).data()` — every entry is a string
literal and therefore null-terminated.

Leave `##`-suffixed ImGui identity labels (`"Altitude##drone"`) alone: the part
after `##` is an internal id, not user-visible text. Split them —
`tr(StringId::altitude)` for the visible half, with the `##drone` suffix
appended at the call site.

- [ ] **Step 6: Run the full suite and check visually**

Run: `ctest --preset dev --output-on-failure`
Expected: PASS.

Launch the renderer and confirm the GCS reads exactly as before — this task
changes no wording.

- [ ] **Step 7: Commit**

```bash
git add src/render/strings.hpp src/render/strings.cpp src/render/gcs_panel.cpp tests/test_strings.cpp CMakeLists.txt
git commit -m "refactor(ui): route GCS strings through a string table"
```

---

## Task 14: `hud.cpp` migration

**Files:**
- Modify: `src/render/hud.cpp`, `src/render/strings.hpp`, `src/render/strings.cpp`

**Interfaces:**
- Consumes: `tr(StringId)` (Task 13)
- Produces: nothing further

- [ ] **Step 1: Identify the operator-facing strings**

Only the drone list, the drone inspector and the selection controls are
operator surfaces. The Performance HUD, Render Settings and Environment Editor
are developer panels and stay as inline English — translating them is scope
with no customer behind it.

- [ ] **Step 2: Extend the string table**

Add ids for the operator-facing strings in `src/render/hud.cpp`, including the
two honest "unavailable" lines at `:336-341` (`"Heading unavailable (yaw is not
modelled)"`, `"Health unavailable (not modelled)"`) — these are exactly the
sentences a Turkish operator most needs to understand.

- [ ] **Step 3: Run the table test**

Run: `ctest --preset dev --output-on-failure -R strings`
Expected: PASS — every new id has a string.

- [ ] **Step 4: Migrate the call sites**

Replace the identified literals with `tr(StringId::…).data()`.

- [ ] **Step 5: Run the full suite**

Run: `ctest --preset dev --output-on-failure`
Expected: PASS, and the count is at or above the 246 baseline plus this plan's
new cases.

- [ ] **Step 6: Verify the whole plan in the running product**

```powershell
.\out\build\dev\drone-view.exe --live --backend cpu --drones 300
```

Walk the acceptance criteria from the spec:
- ABORT ALL COMMANDS stops a swarm in transit; history shows `ABORTED`
- two groups execute different commands at the same time
- an empty group name disables the button; a duplicate name explains itself
- a crash stays visible in the alert lane under sustained separation warnings
- the GCS reads identically to before, in a font that can draw `ğ ı ş İ`

- [ ] **Step 7: Commit**

```bash
git add src/render/hud.cpp src/render/strings.hpp src/render/strings.cpp
git commit -m "refactor(ui): route operator-facing HUD strings through the string table"
```

---

## Self-review notes

**Spec coverage.** A0 → Tasks 1–2. A1 → Tasks 3–6. A3 → Tasks 7–8. A4 → Tasks
9–11. A2 → Tasks 12–14. Every spec section has at least one task.

**Known gap, deliberately left.** The spec's A3 section lists four non-gated
paths; this plan gates three (constructor, `set_default_altitude`,
`set_obstacles` — the last verified rather than changed) and does **not** gate
the headless scenario runner at `src/app/scenario.cpp:39,56`. That path is
`drone-sim` only, never reachable from the operator UI, and gating it would
change the scenario runner's timing semantics, which the P2 experiment
recordings depend on. It is recorded here so the invariant's exact boundary is
honest: *every state change reachable from the operator UI* originates from a
`CommandRecord`.

**Type consistency.** `disjoint` (Task 3) is used unchanged in Tasks 4 and 5.
`FeedbackLog`/`GcsSection` (Task 9) are used unchanged in Tasks 10 and 11.
`tr(StringId)` (Task 13) is used unchanged in Task 14. `abort`/`abort_all`
keep the same signature from Task 3 through Tasks 5 and 6.

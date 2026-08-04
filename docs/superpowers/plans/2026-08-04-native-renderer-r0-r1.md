# Native Renderer R0 + R1 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build `drone-view`, a native GL 4.5 renderer that replays protocol-v1 JSONL recordings of 10,000 drones at 60 FPS (R0), then loads the real terrain, sky, and obstacle assets with byte-identical `variantOverrides` calibration (R1).

**Architecture:** Two new libraries split on one rule — `render_core` never includes glad/GLFW/ImGui, so every parity value is unit-testable in the existing `swarm_tests` with no window or GPU; `render_gl` is the only code that touches GL. `drone-view` links both plus `swarm_core`, so at R3 it can host a `Simulation` in-process for zero-copy CUDA–GL interop. `drone-sim` never links GL.

**Tech Stack:** C++20, CMake 3.25 + CPM, GLFW 3.4, vendored glad (GL 4.5 core), Dear ImGui (docking), glm, cgltf, stb_image, Catch2.

**Spec:** `docs/superpowers/specs/2026-08-04-native-renderer-r0-r1-design.md`

## Global Constraints

Every task's requirements implicitly include this section.

- **Native world space is z-up:** `(x, y, z_up)`, matching the simulation. Axis swaps appear only in `src/render/coords.hpp`. Never scatter them.
- **No new Python.** `tests/check_retirement.cmake:5-28` asserts the `.py` files under `benchmark|bench|scripts|src` are exactly `benchmark/plot_results.py`, `scripts/diff_recordings.py`, `scripts/export_golden_traces.py`. Adding any `.py` under those directories fails CTest. Acceptance scripting uses PowerShell, CMake, or Node.
- **glad lives in `third_party/glad/`, not `src/`.** `src` is globbed by that gate, and glad's generator is Python.
- **Rendering dependencies are exactly:** GLFW, glad, Dear ImGui, ImGuizmo, cgltf, stb_image, glm. ImGuizmo is not added until R5. Add nothing else without asking.
- **picojson** (already vendored, header-only, `DOWNLOAD_ONLY`) is promoted from test-only to a `render_core` dependency **for manifest parsing only** — tiny, cold-path files. The hot protocol path is hand-rolled. Do not use picojson in `ProtocolDecoder`.
- **Instance data is 20 bytes:** `float pos[3]; float yaw; uint32_t rgba`. Never a `mat4`.
- **Instance buffers are allocated once in `reset(n)` and written in place.** No per-frame allocation, no `glBufferData` per frame, no per-instance host object.
- **Every ported parity value carries a comment citing its source file and line** in the retired viewer at `C:/Users/gundo/Desktop/paralleldronewithoutgazebo/viewer/`.
- **Build/test commands:** `cmake --build --preset dev` then `ctest --preset dev`. The `dev` preset uses Strawberry GCC; **`C:/Strawberry/c/bin` must be on `PATH`** or every test fails with `0xc0000139` (`STATUS_ENTRYPOINT_NOT_FOUND`) — a DLL resolution error, not a code failure.
- **Warnings:** all new targets call `drone_enable_warnings`. MSVC `/W4`, GCC `-Wall -Wextra -Wpedantic`.

## File Structure

**Created — `render_core` (GL-free, linked into `swarm_tests`):**

| File | Responsibility |
|---|---|
| `src/render/coords.hpp` | z-up convention; GLB Y-up→Z-up basis; documented Three remap |
| `src/render/assets/manifests.{hpp,cpp}` | drone/terrain/obstacle manifests, `variantOverrides` |
| `src/render/assets/obstacle_transform.{hpp,cpp}` | the parity core: position/yaw/scale per instance |
| `src/render/assets/gltf.{hpp,cpp}` | cgltf load, per-material merge, baked transforms, blocklist |
| `src/render/assets/heightmap.{hpp,cpp}` | PNG decode + central-difference normal derivation |
| `src/render/replay/source.{hpp,cpp}` | JSONL/sidecar → SoA frames, virtual clock, loop/seek/speed |
| `src/render/camera.{hpp,cpp}` | orbit camera (z-up) + deterministic scripted paths |
| `src/render/profiler.{hpp,cpp}` | CPU stage timers, rolling p99, CSV writer |

**Created — `render_gl`:**

| File | Responsibility |
|---|---|
| `src/render/gl/context.{hpp,cpp}` | glad load, version gate, GL debug callback |
| `src/render/gl/shader.{hpp,cpp}` | program compile/link RAII, numbered error output |
| `src/render/gl/buffer.{hpp,cpp}` | buffer/VAO RAII + persistent-mapped ring |
| `src/render/gl/texture.{hpp,cpp}` | 2D and cubemap RAII |
| `src/render/gl/gpu_timer.{hpp,cpp}` | GL timer-query bracket feeding the profiler |
| `src/render/window.{hpp,cpp}` | GLFW window, input, screenshot readback |
| `src/render/instances.{hpp,cpp}` | `InstanceBuffer`: allocate at `reset(n)`, write in place |
| `src/render/terrain.{hpp,cpp}` | displaced grid + skirt frame |
| `src/render/sky.{hpp,cpp}` | equirect HDR → cubemap background + SH9 irradiance |
| `src/render/obstacle_renderer.{hpp,cpp}` | instanced draws per (subtype, variant, material) |
| `src/render/hud.{hpp,cpp}` | ImGui HUD + replay controls |
| `src/render/renderer.{hpp,cpp}` | per-frame stage sequencing |

**Created — app and support:**

`src/app/view_options.{hpp,cpp}`, `src/app/view_main.cpp`, `third_party/glad/`, `third_party/imgui_target/CMakeLists.txt`, `assets/**` (Git LFS), `scripts/r0_acceptance.ps1`, `scripts/r1_side_by_side.ps1`.

**Modified:** `src/net/protocol.{hpp,cpp}` (add `ProtocolDecoder`), `CMakeLists.txt`, `.gitattributes` (new), `README.md`, `docs/cpp-port-notes.md`.

**Tests added to `swarm_tests`:** `tests/test_protocol_decoder.cpp`, `tests/test_coords.cpp`, `tests/test_replay_source.cpp`, `tests/test_camera.cpp`, `tests/test_profiler.cpp`, `tests/test_manifests.cpp`, `tests/test_obstacle_transform.cpp`, `tests/test_gltf_merge.cpp`, `tests/test_heightmap.cpp`.

---

# Phase R0 — Window and replay

### Task 1: ProtocolDecoder

Decodes the exact output of `ProtocolEncoder`. Hand-rolled scanner, no DOM, no picojson.

**Files:**
- Modify: `src/net/protocol.hpp` (append after `ProtocolEncoder`), `src/net/protocol.cpp`
- Modify: `CMakeLists.txt` (add `tests/test_protocol_decoder.cpp` to `swarm_tests`)
- Test: `tests/test_protocol_decoder.cpp`

**Interfaces:**
- Consumes: `drone::SwarmState` (`src/core/state.hpp:54`), `drone::Obstacle` (`src/sim/obstacles.hpp:20`), `drone::net::Meta` (`src/net/protocol.hpp:16`).
- Produces:
```cpp
namespace drone::net {
enum class EnvelopeType { meta, state, obstacles, unknown };

class ProtocolDecoder {
public:
    [[nodiscard]] static EnvelopeType peek(std::string_view line) noexcept;
    [[nodiscard]] static bool meta(std::string_view line, Meta& out);
    [[nodiscard]] static bool state(std::string_view line, double& time, SwarmState& out);
    [[nodiscard]] static bool obstacles(
        std::string_view line, double& time, std::vector<Obstacle>& out);
};
}
```
All three return `false` on malformed input. `state` resizes `out` to the envelope's `n` and is safe to call repeatedly with the same `SwarmState` (no reallocation once capacity is reached).

- [ ] **Step 1: Write the failing round-trip test**

Create `tests/test_protocol_decoder.cpp`:

```cpp
#include "net/protocol.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cstring>
#include <vector>

namespace {

drone::SwarmState make_state(std::size_t count) {
    drone::SwarmState state;
    state.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        const auto f = static_cast<float>(i);
        state.x[i] = f * 1.5F;      state.y[i] = f * -2.25F;   state.z[i] = 8.0F + f;
        state.vx[i] = 0.1F * f;     state.vy[i] = -0.2F * f;   state.vz[i] = 0.3F * f;
        state.roll[i] = 0.01F * f;  state.pitch[i] = -0.02F * f; state.yaw[i] = 0.03F * f;
        state.target_x[i] = f;      state.target_y[i] = -f;    state.target_z[i] = 8.0F;
        state.battery[i] = 100.0F - 0.001F * f;
        state.health[i] = 99.5F - 0.002F * f;
        state.armed[i] = static_cast<unsigned char>(i % 2);
        state.crashed[i] = static_cast<unsigned char>(i % 3 == 0 ? 1 : 0);
    }
    return state;
}

void require_bitwise_equal(const drone::SwarmState& a, const drone::SwarmState& b) {
    REQUIRE(a.size() == b.size());
    const auto same = [](const auto& lhs, const auto& rhs) {
        return std::memcmp(lhs.data(), rhs.data(), lhs.size() * sizeof(lhs[0])) == 0;
    };
    REQUIRE(same(a.x, b.x));       REQUIRE(same(a.y, b.y));
    REQUIRE(same(a.z, b.z));       REQUIRE(same(a.vx, b.vx));
    REQUIRE(same(a.vy, b.vy));     REQUIRE(same(a.vz, b.vz));
    REQUIRE(same(a.roll, b.roll)); REQUIRE(same(a.pitch, b.pitch));
    REQUIRE(same(a.yaw, b.yaw));   REQUIRE(same(a.battery, b.battery));
    REQUIRE(same(a.health, b.health));
    REQUIRE(same(a.target_x, b.target_x));
    REQUIRE(same(a.target_y, b.target_y));
    REQUIRE(same(a.target_z, b.target_z));
    REQUIRE(same(a.armed, b.armed));
    REQUIRE(same(a.crashed, b.crashed));
}

}  // namespace

TEST_CASE("state round-trips the encoder bitwise", "[r0][protocol-decoder]") {
    for (const std::size_t count : {std::size_t{1}, std::size_t{25}, std::size_t{10000}}) {
        const auto original = make_state(count);
        drone::net::ProtocolEncoder encoder(count);
        const std::string line = encoder.state(12.25, original);

        REQUIRE(drone::net::ProtocolDecoder::peek(line)
                == drone::net::EnvelopeType::state);

        double time = 0.0;
        drone::SwarmState decoded;
        REQUIRE(drone::net::ProtocolDecoder::state(line, time, decoded));
        REQUIRE(time == 12.25);
        require_bitwise_equal(original, decoded);
    }
}

TEST_CASE("meta round-trips including a null scenario", "[r0][protocol-decoder]") {
    drone::net::ProtocolEncoder encoder(4);
    drone::net::Meta out;

    const std::string named = encoder.meta({123.5, "showcase", 0.004, 25});
    REQUIRE(drone::net::ProtocolDecoder::meta(named, out));
    REQUIRE(out.start_time == 123.5);
    REQUIRE(out.scenario.has_value());
    REQUIRE(*out.scenario == "showcase");
    REQUIRE(out.sim_dt == 0.004);
    REQUIRE(out.n == 25);

    const std::string anonymous = encoder.meta({0.0, std::nullopt, 0.004, 3});
    REQUIRE(drone::net::ProtocolDecoder::meta(anonymous, out));
    REQUIRE_FALSE(out.scenario.has_value());
}

TEST_CASE("obstacles round-trip every shape and optional field",
          "[r0][protocol-decoder]") {
    std::vector<drone::Obstacle> original;
    auto sphere = drone::Obstacle::sphere({1.0F, 2.0F, 3.0F}, 4.5F);
    sphere.stable_id = "obs-1";
    auto cylinder = drone::Obstacle::cylinder({-5.0F, 6.0F, 0.0F}, 2.0F, 9.0F);
    cylinder.stable_id = "obs-2";
    cylinder.subtype = "tree";
    cylinder.variant = 2;
    auto box = drone::Obstacle::box({7.0F, -8.0F, 5.0F}, {3.0F, 4.0F, 5.0F});
    box.stable_id = "obs-3";
    box.subtype = "house";
    box.variant = 0;
    original = {sphere, cylinder, box};

    drone::net::ProtocolEncoder encoder(8);
    const std::string line = encoder.obstacles(1.0, original);
    REQUIRE(drone::net::ProtocolDecoder::peek(line)
            == drone::net::EnvelopeType::obstacles);

    double time = 0.0;
    std::vector<drone::Obstacle> decoded;
    REQUIRE(drone::net::ProtocolDecoder::obstacles(line, time, decoded));
    REQUIRE(time == 1.0);
    REQUIRE(decoded.size() == 3);

    REQUIRE(decoded[0].type == drone::ObstacleType::sphere);
    REQUIRE(decoded[0].radius == 4.5F);
    REQUIRE(decoded[0].stable_id == "obs-1");
    REQUIRE(decoded[0].subtype.empty());
    REQUIRE(decoded[0].variant == -1);

    REQUIRE(decoded[1].type == drone::ObstacleType::cylinder);
    REQUIRE(decoded[1].radius == 2.0F);
    // The encoder emits height = half_height * 2 (protocol.cpp:147).
    REQUIRE(decoded[1].half_height == 4.5F);
    REQUIRE(decoded[1].subtype == "tree");
    REQUIRE(decoded[1].variant == 2);

    REQUIRE(decoded[2].type == drone::ObstacleType::box);
    REQUIRE(decoded[2].extents.x == 3.0F);
    REQUIRE(decoded[2].extents.y == 4.0F);
    REQUIRE(decoded[2].extents.z == 5.0F);
    REQUIRE(decoded[2].variant == 0);
}

TEST_CASE("malformed lines are rejected without throwing",
          "[r0][protocol-decoder]") {
    double time = 0.0;
    drone::SwarmState state;
    std::vector<drone::Obstacle> obstacles;

    const char* bad_states[] = {
        "",
        "   ",
        "not json at all",
        R"({"type":"state","t":1.0,"n":2,"pos":[[0,0,0]]})",   // n disagrees with pos
        R"({"type":"state","t":1.0,"n":1})",                    // required key missing
        R"({"type":"state","t":1.0,"n":1,"pos":[[0,0)",         // truncated mid-array
    };
    for (const char* line : bad_states) {
        REQUIRE_FALSE(drone::net::ProtocolDecoder::state(line, time, state));
    }

    REQUIRE(drone::net::ProtocolDecoder::peek("{\"type\":\"banana\"}")
            == drone::net::EnvelopeType::unknown);
    REQUIRE(drone::net::ProtocolDecoder::peek("") == drone::net::EnvelopeType::unknown);
    REQUIRE_FALSE(drone::net::ProtocolDecoder::obstacles("{}", time, obstacles));
    drone::net::Meta meta;
    REQUIRE_FALSE(drone::net::ProtocolDecoder::meta("{}", meta));
}

TEST_CASE("non-finite input is encoded as zero and decodes as zero",
          "[r0][protocol-decoder]") {
    // ProtocolEncoder::number maps non-finite to 0.0 (protocol.cpp:22). The
    // decoder therefore cannot and must not recover NaN; freeze that contract.
    drone::SwarmState original;
    original.resize(1);
    original.x[0] = std::numeric_limits<float>::quiet_NaN();
    original.y[0] = std::numeric_limits<float>::infinity();

    drone::net::ProtocolEncoder encoder(1);
    const std::string line = encoder.state(0.0, original);
    double time = 0.0;
    drone::SwarmState decoded;
    REQUIRE(drone::net::ProtocolDecoder::state(line, time, decoded));
    REQUIRE(decoded.x[0] == 0.0F);
    REQUIRE(decoded.y[0] == 0.0F);
}
```

Add `#include <limits>` and `#include <string>` to the test's includes.

- [ ] **Step 2: Register the test and run it to verify it fails**

In `CMakeLists.txt`, add `tests/test_protocol_decoder.cpp` to the `swarm_tests` source list, immediately after `tests/test_protocol.cpp`.

Run: `cmake --build --preset dev`
Expected: FAIL — compile error, `ProtocolDecoder` is not a member of `drone::net`.

- [ ] **Step 3: Declare the decoder**

Append to `src/net/protocol.hpp` before the closing namespace brace, and add `#include <vector>`:

```cpp
enum class EnvelopeType { meta, state, obstacles, unknown };

// Decodes exactly what ProtocolEncoder emits. Hand-rolled rather than DOM-based
// because a 10,000-drone state envelope is ~1.56 MB and a replay fixture is
// hundreds of megabytes; a DOM per line is unaffordable. Order-tolerant on keys.
class ProtocolDecoder {
public:
    [[nodiscard]] static EnvelopeType peek(std::string_view line) noexcept;
    [[nodiscard]] static bool meta(std::string_view line, Meta& out);
    [[nodiscard]] static bool state(std::string_view line, double& time, SwarmState& out);
    [[nodiscard]] static bool obstacles(
        std::string_view line, double& time, std::vector<Obstacle>& out
    );
};
```

- [ ] **Step 4: Implement the scanner**

Append to `src/net/protocol.cpp` inside `namespace drone::net`. Add `#include <cstring>` and `#include <optional>`.

Implement an anonymous-namespace cursor with these helpers, then the three public
functions:

```cpp
namespace {

struct Cursor {
    const char* p;
    const char* end;

    void skip_ws() noexcept {
        while (p < end && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')) ++p;
    }
    [[nodiscard]] bool eat(char c) noexcept {
        skip_ws();
        if (p < end && *p == c) { ++p; return true; }
        return false;
    }
    [[nodiscard]] bool number(double& out) noexcept {
        skip_ws();
        const auto result = std::from_chars(p, end, out);
        if (result.ec != std::errc{}) return false;
        p = result.ptr;
        return true;
    }
    // Reads a JSON string, undoing the escapes ProtocolEncoder::string emits.
    [[nodiscard]] bool string(std::string& out);
    // Reads a key name and the following ':'.
    [[nodiscard]] bool key(std::string& out);
    // Skips exactly one JSON value of any type (used for unknown keys).
    [[nodiscard]] bool skip_value() noexcept;
};

// Reads `[a,b,c]` into three floats.
[[nodiscard]] bool read_vec3(Cursor& c, float& x, float& y, float& z);

// Reads `[[a,b,c],...]` of exactly `count` triples into three SoA buffers.
[[nodiscard]] bool read_vec3_array(
    Cursor& c, std::size_t count,
    StateBuffer<float>& x, StateBuffer<float>& y, StateBuffer<float>& z
);

// Reads `[n,n,...]` of exactly `count` numbers.
[[nodiscard]] bool read_scalar_array(
    Cursor& c, std::size_t count, StateBuffer<float>& out
);

// Reads `[true,false,...]` of exactly `count` literals.
[[nodiscard]] bool read_bool_array(
    Cursor& c, std::size_t count, StateBuffer<unsigned char>& out
);

}  // namespace
```

Implementation requirements, all load-bearing:

1. **`peek`** finds `"type"` and returns the matching enumerator; anything else,
   including an empty or non-JSON line, is `unknown`. Must not throw.
2. **`state`** reads `t` and `n` first — they precede the arrays in the encoder's
   output (`protocol.cpp:82-83`) — then `out.resize(n)` **once**, then dispatches
   on key name. Every array must contain exactly `n` elements; a count mismatch
   returns `false`. This is what catches truncated recordings.
3. **Parse numbers as `double` via `std::from_chars`, then narrow to `float`.**
   The encoder prints floats promoted to double at `max_digits10`
   (`protocol.cpp:24-27`), so this narrowing is exact and the round-trip is
   bitwise. Parsing directly as `float` is *not* guaranteed exact — do not.
4. **`obstacles`** maps `"height"` back to `half_height = height * 0.5F`,
   mirroring `protocol.cpp:147`. Missing `subtype` leaves it empty; missing
   `variant` leaves it `-1`.
5. Unknown keys are skipped via `skip_value` so a future protocol field does not
   break replay of older recordings.
6. No function may throw on malformed input. Return `false`.

- [ ] **Step 5: Run the tests to verify they pass**

Run: `cmake --build --preset dev && ctest --preset dev -R protocol`
Expected: PASS, both `[protocol]` and `[protocol-decoder]` cases.

- [ ] **Step 6: Run the whole suite**

Run: `ctest --preset dev`
Expected: 32 pre-existing tests plus the 5 new ones, all passing.

- [ ] **Step 7: Commit**

```bash
git add src/net/protocol.hpp src/net/protocol.cpp tests/test_protocol_decoder.cpp CMakeLists.txt
git commit -m "feat(net): add ProtocolDecoder for protocol-v1 JSONL

Hand-rolled scanner matching ProtocolEncoder's output. Round-trips bitwise at
N=1/25/10000 by parsing as double then narrowing, since the encoder prints
floats promoted to double at max_digits10. Rejects malformed and truncated
lines without throwing so replay survives a recording cut mid-write."
```

---

### Task 2: render_core library, coords, and CMake wiring

Establishes the GL-free library and the single place axis conventions live.

**Files:**
- Create: `src/render/coords.hpp`, `tests/test_coords.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Produces: the `render_core` CMake target (links `swarm_core` and `glm::glm`, publicly includes `src/`), linked into `swarm_tests`. Namespace `drone::render`.
```cpp
namespace drone::render {
inline constexpr glm::vec3 world_up{0.0F, 0.0F, 1.0F};
[[nodiscard]] glm::mat4 gltf_basis() noexcept;                       // Y-up model -> Z-up world
[[nodiscard]] constexpr glm::vec3 three_from_world(glm::vec3) noexcept;
[[nodiscard]] constexpr glm::vec3 world_from_three(glm::vec3) noexcept;
}
```

- [ ] **Step 1: Write the failing test**

Create `tests/test_coords.cpp`:

```cpp
#include "render/coords.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using Catch::Approx;

TEST_CASE("the Three remap is its own inverse", "[r0][coords]") {
    const glm::vec3 world{1.0F, 2.0F, 3.0F};
    const glm::vec3 three = drone::render::three_from_world(world);
    // Sim (x, y, z_up) -> Three (x, z, y): viewer/src/data/coords.ts:11
    REQUIRE(three.x == 1.0F);
    REQUIRE(three.y == 3.0F);
    REQUIRE(three.z == 2.0F);
    const glm::vec3 back = drone::render::world_from_three(three);
    REQUIRE(back == world);
}

TEST_CASE("the glTF basis lifts model Y to world Z", "[r0][coords]") {
    const glm::mat4 basis = drone::render::gltf_basis();
    // A GLB's up axis (+Y) must become world up (+Z).
    const glm::vec4 up = basis * glm::vec4(0.0F, 1.0F, 0.0F, 0.0F);
    REQUIRE(up.x == Approx(0.0F).margin(1e-6));
    REQUIRE(up.y == Approx(0.0F).margin(1e-6));
    REQUIRE(up.z == Approx(1.0F).margin(1e-6));
    // A GLB's forward axis (-Z) must become world +Y, keeping the basis
    // right-handed so yaw is counter-clockwise seen from above.
    const glm::vec4 forward = basis * glm::vec4(0.0F, 0.0F, -1.0F, 0.0F);
    REQUIRE(forward.y == Approx(1.0F).margin(1e-6));
    // Rigid, no scale, no reflection.
    REQUIRE(glm::determinant(glm::mat3(basis)) == Approx(1.0F).margin(1e-6));
}
```

- [ ] **Step 2: Add CPM glm, the render_core target, and the test; verify it fails**

In `CMakeLists.txt`, after the `IXWebSocket` `CPMAddPackage` block:

```cmake
CPMAddPackage(
    NAME glm
    GITHUB_REPOSITORY g-truc/glm
    GIT_TAG 1.0.1
    OPTIONS "GLM_BUILD_TESTS OFF" "BUILD_SHARED_LIBS OFF"
)
```

After the `swarm_core` target definition, add:

```cmake
# GL-free half of the renderer. Kept separate so swarm_tests can link it and
# assert every ported parity value without a window or a GPU.
add_library(render_core src/render/coords.cpp)
target_link_libraries(render_core PUBLIC swarm_core glm::glm)
target_include_directories(render_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src")
drone_enable_warnings(render_core)
drone_enable_sanitizers(render_core)
```

Add `tests/test_coords.cpp` to `swarm_tests` sources and `render_core` to its
`target_link_libraries`.

Run: `cmake --preset dev && cmake --build --preset dev`
Expected: FAIL — `render/coords.hpp` does not exist.

- [ ] **Step 3: Write coords.hpp and coords.cpp**

`src/render/coords.hpp`:

```cpp
#pragma once

#include <glm/glm.hpp>

// Coordinate conventions for the native renderer. This is the ONLY place an
// axis mapping is written down; do not scatter swaps through the renderer.
//
// World space is z-up: (x, y, z_up), identical to the simulation's SwarmState,
// so simulation positions are used verbatim with no remap on the render path.
//
// For reference when reading the retired browser viewer: Three.js is y-up, so
// that viewer mapped sim (x, y, z) to three (x, z, y) in
// viewer/src/data/coords.ts:11. Values lifted from those sources -- notably the
// obstacle manifest's variantOverrides offsets and the light/camera positions --
// are expressed in THREE space and must be converted, not copied.
//
// glTF/GLB assets are y-up per the glTF 2.0 specification, so loaded geometry
// is rebased once at load time via gltf_basis().

namespace drone::render {

inline constexpr glm::vec3 world_up{0.0F, 0.0F, 1.0F};

// Model space (glTF, y-up) -> world space (z-up). A +90 degree rotation about
// X: +Y becomes +Z, -Z becomes +Y. Applied to merged geometry at load time,
// BEFORE any per-instance yaw, because yaw is about world Z.
[[nodiscard]] glm::mat4 gltf_basis() noexcept;

// Reference conversions for values quoted from the Three.js viewer.
[[nodiscard]] constexpr glm::vec3 three_from_world(glm::vec3 w) noexcept {
    return {w.x, w.z, w.y};
}
[[nodiscard]] constexpr glm::vec3 world_from_three(glm::vec3 t) noexcept {
    return {t.x, t.z, t.y};
}

}  // namespace drone::render
```

`src/render/coords.cpp`:

```cpp
#include "render/coords.hpp"

namespace drone::render {

glm::mat4 gltf_basis() noexcept {
    // Column-major. Maps model (x, y, z) -> world (x, -z, y):
    //   +Y (glTF up)      -> +Z (world up)
    //   -Z (glTF forward) -> +Y (world forward)
    // Determinant +1, so handedness and therefore yaw direction are preserved.
    glm::mat4 basis(1.0F);
    basis[1] = glm::vec4(0.0F, 0.0F, 1.0F, 0.0F);
    basis[2] = glm::vec4(0.0F, -1.0F, 0.0F, 0.0F);
    return basis;
}

}  // namespace drone::render
```

- [ ] **Step 4: Run the tests**

Run: `cmake --build --preset dev && ctest --preset dev -R coords`
Expected: PASS, 2 cases.

- [ ] **Step 5: Commit**

```bash
git add src/render/coords.hpp src/render/coords.cpp tests/test_coords.cpp CMakeLists.txt
git commit -m "feat(render): add render_core library and coordinate conventions

World space is z-up, matching the simulation, so positions need no remap on the
render path. coords.hpp is the single place any axis mapping is written down,
including the Three.js remap needed to read values out of the retired viewer."
```

---

### Task 3: ReplaySource

**Files:**
- Create: `src/render/replay/source.hpp`, `src/render/replay/source.cpp`, `tests/test_replay_source.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Consumes: `drone::net::ProtocolDecoder` (Task 1).
- Produces:
```cpp
namespace drone::render {

// One decoded frame, borrowed from the source's storage.
struct FrameView {
    double t = 0.0;
    std::size_t count = 0;
    const float* x; const float* y; const float* z;
    const float* yaw;
    const unsigned char* armed;
    const unsigned char* crashed;
};

struct ReplayStats {
    std::size_t frames = 0;
    std::size_t skipped_lines = 0;
    double duration = 0.0;
    bool from_cache = false;
};

class ReplaySource {
public:
    // Throws std::runtime_error when the file cannot be read at all.
    explicit ReplaySource(const std::filesystem::path& jsonl);

    [[nodiscard]] const net::Meta& meta() const noexcept;
    [[nodiscard]] const std::vector<Obstacle>& obstacles() const noexcept;
    [[nodiscard]] const ReplayStats& stats() const noexcept;

    void advance(double wall_delta_seconds) noexcept;   // honours speed/paused/loop
    void seek(double sim_time) noexcept;
    void set_speed(double speed) noexcept;              // clamped to [0.25, 4.0]
    void set_paused(bool paused) noexcept;
    void set_loop(bool loop) noexcept;

    [[nodiscard]] bool paused() const noexcept;
    [[nodiscard]] double speed() const noexcept;
    [[nodiscard]] double position() const noexcept;     // current sim time
    [[nodiscard]] FrameView current() const noexcept;   // nearest frame at or before position
};

}  // namespace drone::render
```

Storage is SoA: one contiguous `std::vector<float>` per field, `frames * count`
elements, so `FrameView` is pointer arithmetic with no copy. Only the fields R0
and R2 need are retained (`x, y, z, yaw, armed, crashed`); velocity, battery,
health and targets are decoded and dropped, which is what keeps the fixture at
~174 MB rather than ~520 MB. **Add fields here when a panel needs them, not
speculatively.**

**Sidecar cache:** on construction, if `<path>.dvr` exists, its 32-byte header
matches `magic "DVR1"`, `format_version == 1`, and the recorded source file size
and mtime match the JSONL, load from it. Otherwise parse the JSONL and write the
sidecar. A write failure is non-fatal — log and continue.

- [ ] **Step 1: Write the failing test**

Create `tests/test_replay_source.cpp`. Build fixtures on the fly with
`ProtocolEncoder` so the test never depends on a checked-in recording:

```cpp
#include "render/replay/source.hpp"

#include "net/protocol.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <fstream>

namespace {

// Writes meta + `frames` state envelopes at 30 Hz, drone i at z = frame + i.
std::filesystem::path write_fixture(
    const std::string& name, std::size_t count, std::size_t frames,
    const std::string& trailing = ""
) {
    const auto path = std::filesystem::temp_directory_path() / name;
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    drone::net::ProtocolEncoder encoder(count);
    out << encoder.meta({0.0, "none", 0.004, count}) << '\n';
    drone::SwarmState state;
    state.resize(count);
    for (std::size_t f = 0; f < frames; ++f) {
        for (std::size_t i = 0; i < count; ++i) {
            state.x[i] = static_cast<float>(i);
            state.z[i] = static_cast<float>(f + i);
            state.yaw[i] = 0.5F * static_cast<float>(f);
            state.armed[i] = 1;
        }
        out << encoder.state(static_cast<double>(f) / 30.0, state) << '\n';
    }
    out << trailing;
    out.close();
    std::filesystem::remove(std::filesystem::path(path).concat(".dvr"));
    return path;
}

}  // namespace

TEST_CASE("replay decodes frames and reports duration", "[r0][replay]") {
    const auto path = write_fixture("replay_basic.jsonl", 4, 10);
    drone::render::ReplaySource source(path);
    REQUIRE(source.stats().frames == 10);
    REQUIRE(source.stats().skipped_lines == 0);
    REQUIRE(source.stats().duration == Approx(9.0 / 30.0));
    REQUIRE(source.meta().n == 4);
    REQUIRE(source.meta().scenario.has_value());

    const auto frame = source.current();
    REQUIRE(frame.count == 4);
    REQUIRE(frame.z[0] == 0.0F);
    REQUIRE(frame.z[3] == 3.0F);
}

TEST_CASE("advance walks frames at the configured speed", "[r0][replay]") {
    const auto path = write_fixture("replay_advance.jsonl", 2, 10);
    drone::render::ReplaySource source(path);
    source.set_loop(false);

    source.advance(3.0 / 30.0);
    REQUIRE(source.position() == Approx(3.0 / 30.0));
    REQUIRE(source.current().z[0] == 3.0F);

    source.set_speed(2.0);
    source.advance(2.0 / 30.0);          // 2 wall frames at 2x = 4 sim frames
    REQUIRE(source.current().z[0] == 7.0F);

    // Clamped at both ends of the speed range.
    source.set_speed(99.0);
    REQUIRE(source.speed() == Approx(4.0));
    source.set_speed(0.0);
    REQUIRE(source.speed() == Approx(0.25));
}

TEST_CASE("paused, seek, and loop behave", "[r0][replay]") {
    const auto path = write_fixture("replay_controls.jsonl", 2, 10);
    drone::render::ReplaySource source(path);

    source.set_paused(true);
    source.advance(1.0);
    REQUIRE(source.position() == Approx(0.0));

    source.set_paused(false);
    source.seek(5.0 / 30.0);
    REQUIRE(source.current().z[0] == 5.0F);

    // Looping wraps rather than clamping; this is what lets a 10 s fixture
    // cover a 30 s profiling window.
    source.set_loop(true);
    source.seek(0.0);
    source.advance(11.0 / 30.0);
    REQUIRE(source.position() < source.stats().duration);

    source.set_loop(false);
    source.seek(0.0);
    source.advance(100.0);
    REQUIRE(source.position() == Approx(source.stats().duration));
}

TEST_CASE("a truncated final line is skipped, not fatal", "[r0][replay]") {
    // A recording killed mid-write is normal, not an error.
    const auto path = write_fixture(
        "replay_truncated.jsonl", 3, 5, R"({"type":"state","t":9.9,"n":3,"pos":[[0,0)");
    drone::render::ReplaySource source(path);
    REQUIRE(source.stats().frames == 5);
    REQUIRE(source.stats().skipped_lines == 1);
}

TEST_CASE("the sidecar cache reproduces a direct parse", "[r0][replay]") {
    const auto path = write_fixture("replay_cache.jsonl", 6, 8);
    const auto sidecar = std::filesystem::path(path).concat(".dvr");

    drone::render::ReplayStats cold{};
    {
        drone::render::ReplaySource source(path);
        cold = source.stats();
        REQUIRE_FALSE(cold.from_cache);
    }
    REQUIRE(std::filesystem::exists(sidecar));

    drone::render::ReplaySource warm(path);
    REQUIRE(warm.stats().from_cache);
    REQUIRE(warm.stats().frames == cold.frames);
    REQUIRE(warm.stats().duration == Approx(cold.duration));
    REQUIRE(warm.current().z[5] == 5.0F);

    // A stale sidecar must be rejected rather than silently believed.
    {
        std::ofstream corrupt(sidecar, std::ios::binary | std::ios::trunc);
        corrupt << "XXXX garbage";
    }
    drone::render::ReplaySource rebuilt(path);
    REQUIRE_FALSE(rebuilt.stats().from_cache);
    REQUIRE(rebuilt.stats().frames == cold.frames);
}

TEST_CASE("obstacles envelopes are retained", "[r0][replay]") {
    const auto path = std::filesystem::temp_directory_path() / "replay_obs.jsonl";
    {
        std::ofstream out(path, std::ios::binary | std::ios::trunc);
        drone::net::ProtocolEncoder encoder(1);
        out << encoder.meta({0.0, std::nullopt, 0.004, 1}) << '\n';
        auto tree = drone::Obstacle::cylinder({1.0F, 2.0F, 0.0F}, 1.5F, 12.0F);
        tree.stable_id = "obs-1";
        tree.subtype = "tree";
        tree.variant = 1;
        std::vector<drone::Obstacle> list{tree};
        out << encoder.obstacles(0.0, list) << '\n';
        drone::SwarmState state;
        state.resize(1);
        out << encoder.state(0.0, state) << '\n';
    }
    std::filesystem::remove(std::filesystem::path(path).concat(".dvr"));
    drone::render::ReplaySource source(path);
    REQUIRE(source.obstacles().size() == 1);
    REQUIRE(source.obstacles()[0].subtype == "tree");
    REQUIRE(source.obstacles()[0].variant == 1);
}

TEST_CASE("an unreadable path throws", "[r0][replay]") {
    REQUIRE_THROWS_AS(
        drone::render::ReplaySource("does/not/exist.jsonl"), std::runtime_error);
}
```

- [ ] **Step 2: Register sources and run to verify failure**

Add `src/render/replay/source.cpp` to `render_core` and `tests/test_replay_source.cpp` to `swarm_tests`.

Run: `cmake --build --preset dev`
Expected: FAIL — `render/replay/source.hpp` not found.

- [ ] **Step 3: Implement ReplaySource**

Requirements:
- Read the file line by line with a reusable `std::string` buffer. Do not load the
  whole file into memory as one string; a fixture is hundreds of megabytes.
- `peek` each line, then dispatch. Blank lines are ignored and **not** counted as
  skipped; lines that fail to decode increment `skipped_lines`.
- On the first `state` line, take `count` from the decoded state and reserve
  `frames_hint * count` where `frames_hint` is estimated from file size divided by
  the first line's length. This keeps the SoA vectors from repeatedly reallocating.
- A `state` line whose `n` differs from the established `count` is skipped and
  counted; drone count cannot change mid-recording.
- `duration` is the largest `t` seen.
- `current()` returns the frame whose `t` is the greatest value at or before
  `position()`, found by binary search over the frame times.
- `advance(dt)` adds `dt * speed` when not paused; with `loop`, wrap modulo
  `duration`; without, clamp to `duration`.
- Sidecar: header `{char magic[4]; uint32 format_version; uint64 source_size;
  int64 source_mtime; uint64 frames; uint64 count;}` followed by the frame-time
  array, then each SoA field contiguously, then the obstacle envelope re-encoded
  as one JSONL line and the meta line. Reject on any header mismatch.

- [ ] **Step 4: Run the tests**

Run: `cmake --build --preset dev && ctest --preset dev -R replay`
Expected: PASS, 7 cases.

- [ ] **Step 5: Commit**

```bash
git add src/render/replay tests/test_replay_source.cpp CMakeLists.txt
git commit -m "feat(render): add ReplaySource with binary sidecar cache

Streams protocol-v1 JSONL into SoA float arrays, retaining only the fields the
renderer draws so a 10 s 10k fixture is ~174 MB resident rather than ~520 MB.
Virtual clock supports pause, seek, speed 0.25-4x and looping, so a short
fixture covers a long profiling window. A .dvr sidecar makes repeat loads fast
and is rejected whenever the source size or mtime moved."
```

---

### Task 4: Camera

**Files:**
- Create: `src/render/camera.hpp`, `src/render/camera.cpp`, `tests/test_camera.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Consumes: `drone::render::world_up` (Task 2).
- Produces:
```cpp
namespace drone::render {

enum class CameraMode { orbit, path_orbit, fixed_viewer_default };

class Camera {
public:
    void set_viewport(int width, int height) noexcept;
    void set_mode(CameraMode mode) noexcept;

    // Interactive input, ignored unless mode == orbit.
    void orbit(float delta_azimuth_radians, float delta_elevation_radians) noexcept;
    void zoom(float scroll_ticks) noexcept;
    void pan(float dx, float dy) noexcept;
    void focus(glm::vec3 world_target) noexcept;

    // Deterministic: identical frame_index yields an identical matrix, so two
    // profiling runs are comparable.
    void update(std::uint64_t frame_index) noexcept;

    [[nodiscard]] glm::mat4 view() const noexcept;
    [[nodiscard]] glm::mat4 projection() const noexcept;
    [[nodiscard]] glm::vec3 position() const noexcept;
};

}  // namespace drone::render
```

Constants, cited in code:
- `fixed_viewer_default`: eye `(0, 70, 35)`, target origin, fov 55 degrees, near 0.1,
  far 2000 — the Three default camera `[0, 35, 70]` fov 55 from `SceneRoot.tsx:252`,
  converted with `world_from_three`.
- `path_orbit`: radius 180 m, elevation 25 degrees, target `(0, 0, 20)`, one
  revolution every 900 frames.
- Elevation clamped to `[-89, 89]` degrees; radius clamped to `[2, 1200]` m.

- [ ] **Step 1: Write the failing test**

Create `tests/test_camera.cpp`:

```cpp
#include "render/camera.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using Catch::Approx;

TEST_CASE("the scripted path is deterministic and periodic", "[r0][camera]") {
    drone::render::Camera a;
    drone::render::Camera b;
    a.set_viewport(1920, 1080);
    b.set_viewport(1920, 1080);
    a.set_mode(drone::render::CameraMode::path_orbit);
    b.set_mode(drone::render::CameraMode::path_orbit);

    a.update(412);
    b.update(412);
    REQUIRE(a.view() == b.view());
    REQUIRE(a.position() == b.position());

    // 900-frame period.
    a.update(0);
    const glm::vec3 start = a.position();
    a.update(900);
    REQUIRE(a.position().x == Approx(start.x).margin(1e-4));
    REQUIRE(a.position().y == Approx(start.y).margin(1e-4));

    // Halfway round is diametrically opposite.
    a.update(450);
    REQUIRE(a.position().x == Approx(-start.x).margin(1e-3));
}

TEST_CASE("the fixed mode reproduces the browser viewer camera", "[r0][camera]") {
    drone::render::Camera camera;
    camera.set_viewport(1600, 900);
    camera.set_mode(drone::render::CameraMode::fixed_viewer_default);
    camera.update(0);
    // Three [0, 35, 70] -> world (0, 70, 35): SceneRoot.tsx:252.
    REQUIRE(camera.position().x == Approx(0.0F).margin(1e-5));
    REQUIRE(camera.position().y == Approx(70.0F).margin(1e-5));
    REQUIRE(camera.position().z == Approx(35.0F).margin(1e-5));
}

TEST_CASE("elevation and radius are clamped", "[r0][camera]") {
    drone::render::Camera camera;
    camera.set_viewport(800, 600);
    camera.set_mode(drone::render::CameraMode::orbit);

    // Straight up would make the view matrix degenerate against world_up.
    camera.orbit(0.0F, 100.0F);
    camera.update(0);
    const glm::mat4 up_view = camera.view();
    for (int c = 0; c < 4; ++c) {
        for (int r = 0; r < 4; ++r) REQUIRE(std::isfinite(up_view[c][r]));
    }

    camera.zoom(-10000.0F);
    camera.update(1);
    REQUIRE(glm::length(camera.position()) < 2000.0F);
}

TEST_CASE("projection honours aspect ratio", "[r0][camera]") {
    drone::render::Camera wide;
    drone::render::Camera tall;
    wide.set_viewport(1920, 1080);
    tall.set_viewport(1080, 1920);
    wide.update(0);
    tall.update(0);
    REQUIRE(wide.projection()[0][0] != tall.projection()[0][0]);
    // A zero-height viewport must not divide by zero.
    drone::render::Camera degenerate;
    degenerate.set_viewport(100, 0);
    degenerate.update(0);
    REQUIRE(std::isfinite(degenerate.projection()[0][0]));
}
```

Include `<cmath>` and `<glm/gtc/matrix_transform.hpp>` as needed.

- [ ] **Step 2: Register and verify failure**

Add `src/render/camera.cpp` to `render_core`, `tests/test_camera.cpp` to `swarm_tests`.
Run: `cmake --build --preset dev`
Expected: FAIL — header not found.

- [ ] **Step 3: Implement Camera**

Spherical state (`azimuth`, `elevation`, `radius`, `target`); `update` computes the
eye from them, except in `fixed_viewer_default` where the eye is the constant
above, and `path_orbit` where azimuth is `2*pi * (frame_index % 900) / 900`.
Guard `set_viewport` against a zero or negative height by treating aspect as 1.

- [ ] **Step 4: Run the tests**

Run: `cmake --build --preset dev && ctest --preset dev -R camera`
Expected: PASS, 4 cases.

- [ ] **Step 5: Commit**

```bash
git add src/render/camera.hpp src/render/camera.cpp tests/test_camera.cpp CMakeLists.txt
git commit -m "feat(render): add z-up orbit camera with deterministic paths

path_orbit is a pure function of frame index so two profiling runs are directly
comparable. fixed_viewer_default reproduces the browser viewer's default camera
for the R1 side-by-side comparison."
```

---

### Task 5: Profiler

**Files:**
- Create: `src/render/profiler.hpp`, `src/render/profiler.cpp`, `tests/test_profiler.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Produces:
```cpp
namespace drone::render {

enum class Stage { frame, replay, pack, shadow, opaque, ui, present, count_ };

class Profiler {
public:
    explicit Profiler(std::size_t window = 1024);

    void begin_frame() noexcept;
    void add_cpu_sample(Stage stage, double milliseconds) noexcept;
    void add_gpu_sample(Stage stage, double milliseconds) noexcept;
    void end_frame() noexcept;

    [[nodiscard]] double mean(Stage stage) const noexcept;
    [[nodiscard]] double p99(Stage stage) const noexcept;
    [[nodiscard]] double last(Stage stage) const noexcept;
    [[nodiscard]] std::uint64_t frames() const noexcept;
    // Frames whose total CPU+present time exceeded 16.667 ms.
    [[nodiscard]] std::uint64_t dropped() const noexcept;

    // Throws std::runtime_error if the file cannot be opened.
    void write_csv(const std::filesystem::path& path) const;

    [[nodiscard]] static const char* stage_name(Stage stage) noexcept;
};

// RAII CPU timer: adds its elapsed span to `stage` on destruction.
class ScopedCpuTimer {
public:
    ScopedCpuTimer(Profiler& profiler, Stage stage) noexcept;
    ~ScopedCpuTimer();
};

}  // namespace drone::render
```

`p99` is the 99th percentile over the rolling window using nearest-rank on a
sorted copy. The window is a fixed ring allocated in the constructor — `add_*`
must not allocate.

CSV schema: `frame,stage,cpu_ms,gpu_ms` one row per stage per frame, plus a
trailing summary block `# stage,mean_ms,p99_ms,frames,dropped`.

- [ ] **Step 1: Write the failing test**

Create `tests/test_profiler.cpp`:

```cpp
#include "render/profiler.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <fstream>
#include <sstream>

using Catch::Approx;

TEST_CASE("mean and p99 over a known distribution", "[r0][profiler]") {
    drone::render::Profiler profiler(100);
    // 99 frames at 1 ms and 1 frame at 100 ms.
    for (int i = 0; i < 99; ++i) {
        profiler.begin_frame();
        profiler.add_cpu_sample(drone::render::Stage::opaque, 1.0);
        profiler.end_frame();
    }
    profiler.begin_frame();
    profiler.add_cpu_sample(drone::render::Stage::opaque, 100.0);
    profiler.end_frame();

    REQUIRE(profiler.frames() == 100);
    REQUIRE(profiler.mean(drone::render::Stage::opaque) == Approx(1.99));
    REQUIRE(profiler.p99(drone::render::Stage::opaque) == Approx(100.0));
    REQUIRE(profiler.last(drone::render::Stage::opaque) == Approx(100.0));
}

TEST_CASE("the window drops the oldest samples", "[r0][profiler]") {
    drone::render::Profiler profiler(4);
    for (double ms : {50.0, 1.0, 1.0, 1.0, 1.0}) {
        profiler.begin_frame();
        profiler.add_cpu_sample(drone::render::Stage::pack, ms);
        profiler.end_frame();
    }
    // The 50 ms sample has aged out of a 4-frame window.
    REQUIRE(profiler.mean(drone::render::Stage::pack) == Approx(1.0));
    REQUIRE(profiler.frames() == 5);
}

TEST_CASE("dropped frames count against the 60 FPS budget", "[r0][profiler]") {
    drone::render::Profiler profiler(16);
    profiler.begin_frame();
    profiler.add_cpu_sample(drone::render::Stage::frame, 10.0);
    profiler.end_frame();
    REQUIRE(profiler.dropped() == 0);

    profiler.begin_frame();
    profiler.add_cpu_sample(drone::render::Stage::frame, 20.0);
    profiler.end_frame();
    REQUIRE(profiler.dropped() == 1);
}

TEST_CASE("an empty stage reports zero, not NaN", "[r0][profiler]") {
    drone::render::Profiler profiler(8);
    REQUIRE(profiler.mean(drone::render::Stage::shadow) == 0.0);
    REQUIRE(profiler.p99(drone::render::Stage::shadow) == 0.0);
    REQUIRE(profiler.frames() == 0);
    REQUIRE(profiler.dropped() == 0);
}

TEST_CASE("csv contains per-frame rows and a summary", "[r0][profiler]") {
    drone::render::Profiler profiler(8);
    profiler.begin_frame();
    profiler.add_cpu_sample(drone::render::Stage::opaque, 4.0);
    profiler.add_gpu_sample(drone::render::Stage::opaque, 3.0);
    profiler.end_frame();

    const auto path = std::filesystem::temp_directory_path() / "profiler.csv";
    profiler.write_csv(path);

    std::ifstream in(path);
    std::stringstream body;
    body << in.rdbuf();
    const std::string text = body.str();
    REQUIRE(text.find("frame,stage,cpu_ms,gpu_ms") != std::string::npos);
    REQUIRE(text.find("opaque") != std::string::npos);
    REQUIRE(text.find("# stage,mean_ms,p99_ms,frames,dropped") != std::string::npos);
}

TEST_CASE("ScopedCpuTimer records a positive span", "[r0][profiler]") {
    drone::render::Profiler profiler(8);
    profiler.begin_frame();
    {
        drone::render::ScopedCpuTimer timer(profiler, drone::render::Stage::ui);
        volatile double sink = 0.0;
        for (int i = 0; i < 200000; ++i) sink += static_cast<double>(i);
        (void)sink;
    }
    profiler.end_frame();
    REQUIRE(profiler.last(drone::render::Stage::ui) > 0.0);
}
```

- [ ] **Step 2: Register and verify failure**

Add `src/render/profiler.cpp` to `render_core`, `tests/test_profiler.cpp` to `swarm_tests`.
Run: `cmake --build --preset dev`
Expected: FAIL — header not found.

- [ ] **Step 3: Implement Profiler**

Fixed ring per stage, `std::chrono::steady_clock` in `ScopedCpuTimer`, percentile
by nearest rank on a scratch vector reserved in the constructor.

- [ ] **Step 4: Run the tests**

Run: `cmake --build --preset dev && ctest --preset dev -R profiler`
Expected: PASS, 6 cases.

- [ ] **Step 5: Commit**

```bash
git add src/render/profiler.hpp src/render/profiler.cpp tests/test_profiler.cpp CMakeLists.txt
git commit -m "feat(render): add stage profiler with rolling p99 and CSV output

Fixed rings sized at construction so sampling never allocates. Dropped frames
are counted against the 16.667 ms budget, and write_csv produces the artifact
the scripted acceptance runs report from."
```

---

### Task 6: GL context, window, and a cleared frame

The first task that produces a window. Adds GLFW, glad, and ImGui to the build.

**Files:**
- Create: `third_party/glad/include/glad/gl.h`, `third_party/glad/include/KHR/khrplatform.h`, `third_party/glad/src/gl.c`, `third_party/glad/CMakeLists.txt`
- Create: `third_party/imgui_target/CMakeLists.txt`
- Create: `src/render/gl/context.{hpp,cpp}`, `src/render/gl/shader.{hpp,cpp}`, `src/render/window.{hpp,cpp}`
- Create: `src/app/view_options.{hpp,cpp}`, `src/app/view_main.cpp`, `tests/test_view_options.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Produces:
```cpp
namespace drone {
struct ViewOptions {
    std::optional<std::filesystem::path> replay;
    render::CameraMode camera = render::CameraMode::orbit;
    std::uint64_t frames = 0;                       // 0 = run until closed
    std::optional<std::filesystem::path> profile;
    std::optional<std::filesystem::path> screenshot;
    bool loop = false;
    int width = 1600;
    int height = 900;
    bool realistic = true;
    bool show_help = false;
};
[[nodiscard]] ViewOptions parse_view_options(int argc, const char* const* argv);
[[nodiscard]] std::string view_usage();
}

namespace drone::render {
struct WindowConfig { int width; int height; const char* title; };

class Window {
public:
    explicit Window(const WindowConfig& config);   // throws std::runtime_error
    ~Window();
    [[nodiscard]] bool should_close() const noexcept;
    void poll() noexcept;
    void swap() noexcept;
    [[nodiscard]] int width() const noexcept;
    [[nodiscard]] int height() const noexcept;
    [[nodiscard]] GLFWwindow* handle() const noexcept;
    // Reads the front buffer and writes a PNG. Returns false on failure.
    [[nodiscard]] bool save_screenshot(const std::filesystem::path& path) const;
};

class ShaderProgram {
public:
    // Throws std::runtime_error with numbered source on compile/link failure.
    ShaderProgram(std::string_view vertex, std::string_view fragment);
    ~ShaderProgram();
    void use() const noexcept;
    [[nodiscard]] int uniform(const char* name) const noexcept;
};
}
```

`--camera` accepts `orbit`, `path:orbit`, `fixed:viewer-default`. An unknown value
throws `std::invalid_argument`, matching `parse_options` in `src/app/options.cpp`.

- [ ] **Step 1: Generate and vendor glad**

Run **once**, outside the build, then commit the output. Requires Python only for
this one-time generation; the build itself never needs it, which is what keeps
`tests/check_retirement.cmake` green.

```powershell
python -m pip install --user glad2
python -m glad --api gl:core=4.5 --out-path third_party/glad c
```

If `glad2` is unavailable, download the equivalent GL 4.5 core loader from
`https://gen.glad.sh` (Language C/C++, API gl 4.5, Profile core) and unpack it to
the same paths. Verify `third_party/glad/include/glad/gl.h` and
`third_party/glad/src/gl.c` exist and that `gl.c` contains no Python.

Create `third_party/glad/CMakeLists.txt`:

```cmake
# Pre-generated GL 4.5 core loader. Vendored rather than generated at configure
# time so the build needs no Python, which tests/check_retirement.cmake audits.
add_library(glad STATIC src/gl.c)
target_include_directories(glad PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
if(UNIX)
    target_link_libraries(glad PUBLIC dl)
endif()
```

- [ ] **Step 2: Write the failing CLI test**

Create `tests/test_view_options.cpp`:

```cpp
#include "app/view_options.hpp"

#include <catch2/catch_test_macros.hpp>

#include <stdexcept>

TEST_CASE("view options parse the R0 command line", "[r0][cli]") {
    const char* argv[] = {"drone-view", "--replay", "fixture.jsonl", "--loop",
        "--camera", "path:orbit", "--frames", "1800",
        "--profile", "p.csv", "--screenshot", "s.png",
        "--width", "2560", "--height", "1440"};
    const auto options =
        drone::parse_view_options(static_cast<int>(std::size(argv)), argv);
    REQUIRE(options.replay->filename() == "fixture.jsonl");
    REQUIRE(options.loop);
    REQUIRE(options.camera == drone::render::CameraMode::path_orbit);
    REQUIRE(options.frames == 1800);
    REQUIRE(options.profile->filename() == "p.csv");
    REQUIRE(options.screenshot->filename() == "s.png");
    REQUIRE(options.width == 2560);
    REQUIRE(options.height == 1440);
}

TEST_CASE("view options default sensibly", "[r0][cli]") {
    const char* argv[] = {"drone-view"};
    const auto options = drone::parse_view_options(1, argv);
    REQUIRE_FALSE(options.replay.has_value());
    REQUIRE(options.camera == drone::render::CameraMode::orbit);
    REQUIRE(options.frames == 0);
    REQUIRE(options.realistic);
    REQUIRE_FALSE(options.loop);
}

TEST_CASE("view options reject bad values", "[r0][cli]") {
    const char* bad_camera[] = {"drone-view", "--camera", "spiral"};
    REQUIRE_THROWS_AS(drone::parse_view_options(3, bad_camera), std::invalid_argument);
    const char* bad_width[] = {"drone-view", "--width", "0"};
    REQUIRE_THROWS_AS(drone::parse_view_options(3, bad_width), std::invalid_argument);
    const char* missing[] = {"drone-view", "--replay"};
    REQUIRE_THROWS_AS(drone::parse_view_options(2, missing), std::invalid_argument);
    const char* unknown[] = {"drone-view", "--wat"};
    REQUIRE_THROWS_AS(drone::parse_view_options(2, unknown), std::invalid_argument);
}

TEST_CASE("fixed camera mode is selectable by name", "[r0][cli]") {
    const char* argv[] = {"drone-view", "--camera", "fixed:viewer-default"};
    const auto options = drone::parse_view_options(3, argv);
    REQUIRE(options.camera == drone::render::CameraMode::fixed_viewer_default);
}
```

`view_options.cpp` goes into `render_core` so `swarm_tests` can link it without GL.

- [ ] **Step 3: Add dependencies and targets, verify the test fails**

In `CMakeLists.txt` after the glm block:

```cmake
CPMAddPackage(
    NAME glfw
    GITHUB_REPOSITORY glfw/glfw
    GIT_TAG 3.4
    OPTIONS
        "GLFW_BUILD_DOCS OFF" "GLFW_BUILD_TESTS OFF"
        "GLFW_BUILD_EXAMPLES OFF" "GLFW_INSTALL OFF"
)
CPMAddPackage(
    NAME imgui
    GITHUB_REPOSITORY ocornut/imgui
    GIT_TAG docking
    DOWNLOAD_ONLY YES
)
CPMAddPackage(
    NAME stb
    GITHUB_REPOSITORY nothings/stb
    GIT_TAG f0569113c93ad095470c54bf34a17b36646bbbb5
    DOWNLOAD_ONLY YES
)
add_subdirectory(third_party/glad)
add_subdirectory(third_party/imgui_target)
```

`third_party/imgui_target/CMakeLists.txt` — ImGui ships no CMakeLists, so name its
sources explicitly:

```cmake
# Dear ImGui (docking branch) has no upstream CMakeLists; list its sources.
add_library(imgui STATIC
    "${imgui_SOURCE_DIR}/imgui.cpp"
    "${imgui_SOURCE_DIR}/imgui_draw.cpp"
    "${imgui_SOURCE_DIR}/imgui_tables.cpp"
    "${imgui_SOURCE_DIR}/imgui_widgets.cpp"
    "${imgui_SOURCE_DIR}/imgui_demo.cpp"
    "${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp"
    "${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp"
)
target_include_directories(imgui PUBLIC
    "${imgui_SOURCE_DIR}" "${imgui_SOURCE_DIR}/backends")
target_link_libraries(imgui PUBLIC glfw)
# The GL3 backend must not pull its own loader; glad owns GL symbols.
target_compile_definitions(imgui PUBLIC IMGUI_IMPL_OPENGL_LOADER_CUSTOM)
```

Then the `render_gl` target and the executable:

```cmake
add_library(render_gl
    src/render/gl/context.cpp
    src/render/gl/shader.cpp
    src/render/window.cpp
)
target_link_libraries(render_gl PUBLIC render_core glad glfw imgui)
target_include_directories(render_gl PRIVATE "${stb_SOURCE_DIR}")
drone_enable_warnings(render_gl)
drone_enable_sanitizers(render_gl)

add_executable(drone-view src/app/view_main.cpp)
target_link_libraries(drone-view PRIVATE render_gl)
drone_enable_warnings(drone-view)
drone_enable_sanitizers(drone-view)
```

Add `src/app/view_options.cpp` to `render_core` and `tests/test_view_options.cpp`
to `swarm_tests`.

Run: `cmake --preset dev && cmake --build --preset dev`
Expected: FAIL — `app/view_options.hpp` not found.

- [ ] **Step 4: Implement options, context, shader, window, and view_main**

- `view_options.cpp`: mirror the flag-loop style of `src/app/options.cpp`. Reject a
  flag whose value is missing, a non-positive width or height, and an unknown flag.
- `context.cpp`: `gladLoadGL(glfwGetProcAddress)`; if the resulting
  `GL_VERSION` is below 4.5, throw naming the version actually reported. Install a
  `glDebugMessageCallback` that logs `GL_DEBUG_SEVERITY_HIGH` and
  `_MEDIUM` to `stderr`.
- `shader.cpp`: on failure, throw with the shader source prefixed by line numbers
  so the log is actually usable.
- `window.cpp`: request `GLFW_CONTEXT_VERSION_MAJOR 4`, `MINOR 5`,
  `GLFW_OPENGL_CORE_PROFILE`, `GLFW_OPENGL_DEBUG_CONTEXT` in debug builds.
  `save_screenshot` uses `glReadPixels` then `stbi_write_png`, flipping rows
  because GL's origin is bottom-left. Define `STB_IMAGE_WRITE_IMPLEMENTATION` in
  exactly one translation unit.
- `view_main.cpp`: parse options; on `--help` print `view_usage()` and return 0;
  create the window; loop clearing to a recognizable colour; honour `--frames` by
  exiting after that many frames; write `--screenshot` before exit; return 0.
  Wrap everything in try/catch and return 2 with the message on `stderr`.

- [ ] **Step 5: Run tests and a real window smoke run**

Run: `cmake --build --preset dev && ctest --preset dev -R cli`
Expected: PASS, 4 new cases.

Run: `./out/build/dev/drone-view --frames 5 --screenshot out/r0-clear.png`
Expected: exit 0, `out/r0-clear.png` written. Read the PNG and confirm it is the
clear colour at 1600x900. If GL initialization fails, report the exact message
rather than proceeding.

- [ ] **Step 6: Commit**

```bash
git add third_party src/render/gl src/render/window.hpp src/render/window.cpp \
        src/app/view_options.hpp src/app/view_options.cpp src/app/view_main.cpp \
        tests/test_view_options.cpp CMakeLists.txt
git commit -m "feat(render): add drone-view window, GL 4.5 context, and CLI

GLFW + vendored glad + ImGui wired through CPM. glad is pre-generated and
committed so the build needs no Python, keeping the Phase 7 retirement gate
green. drone-sim is untouched and still links no GL. Screenshot readback lands
now because scripted acceptance depends on it."
```

---

### Task 7: Instanced cubes from a replay

**Files:**
- Create: `src/render/instances.{hpp,cpp}`, `src/render/renderer.{hpp,cpp}`
- Modify: `src/app/view_main.cpp`, `CMakeLists.txt`

**Interfaces:**
- Consumes: `ReplaySource::current()` (Task 3), `Camera` (Task 4), `Profiler` (Task 5), `ShaderProgram` (Task 6).
- Produces:
```cpp
namespace drone::render {

struct Instance {                 // 20 bytes; never a mat4
    float pos[3];
    float yaw;
    std::uint32_t rgba;
};
static_assert(sizeof(Instance) == 20);

class InstanceBuffer {
public:
    InstanceBuffer();
    ~InstanceBuffer();
    // Allocates ring storage once. Safe to call again only to grow.
    void reset(std::size_t capacity);
    [[nodiscard]] std::size_t capacity() const noexcept;
    // Waits on the fence for the slot about to be written, then returns the
    // mapped span for in-place writing.
    [[nodiscard]] std::span<Instance> begin_write() noexcept;
    // Publishes `count` instances and fences the slot.
    void end_write(std::size_t count) noexcept;
    [[nodiscard]] std::size_t count() const noexcept;
    [[nodiscard]] unsigned int buffer() const noexcept;
    [[nodiscard]] std::size_t slot_offset_bytes() const noexcept;
};

// Status tints, from viewer/src/scene/Drones.tsx.
[[nodiscard]] std::uint32_t status_color(bool armed, bool crashed) noexcept;

class Renderer {
public:
    Renderer(Window& window, Profiler& profiler);
    void set_source(ReplaySource* source) noexcept;   // null = nothing to draw
    void draw(Camera& camera, std::uint64_t frame_index);
};

}  // namespace drone::render
```

Ring depth 3, `glBufferStorage` with
`GL_MAP_WRITE_BIT | GL_MAP_PERSISTENT_BIT | GL_MAP_COHERENT_BIT`, mapped once for
the buffer's lifetime. `begin_write` calls `glClientWaitSync` on the target slot's
fence. Cube geometry is one indexed 36-index draw.

Status colors, cited: armed `0x00ff88`, crashed `0xff4d4d`, otherwise white.
Crashed takes precedence over armed.

- [ ] **Step 1: Write the failing test for the GL-free parts**

Add to `tests/test_replay_source.cpp` (or create `tests/test_instances.cpp` and
register it; `status_color` must be declared in a GL-free header for this to link
— put `status_color` and `struct Instance` in `src/render/instance_data.hpp`
inside `render_core`, and keep `InstanceBuffer` in `render_gl`):

```cpp
#include "render/instance_data.hpp"

TEST_CASE("status colors match the browser viewer", "[r0][instances]") {
    // viewer/src/scene/Drones.tsx: armed 0x00ff88, crashed 0xff4d4d, else white.
    REQUIRE(drone::render::status_color(true, false) == 0xFF88FF00u);   // RGBA
    REQUIRE(drone::render::status_color(false, true) == 0xFF4D4DFFu);
    REQUIRE(drone::render::status_color(false, false) == 0xFFFFFFFFu);
    // A crashed drone reads as crashed even if still flagged armed.
    REQUIRE(drone::render::status_color(true, true) == 0xFF4D4DFFu);
}

TEST_CASE("instance layout stays 20 bytes", "[r0][instances]") {
    REQUIRE(sizeof(drone::render::Instance) == 20);
}
```

Encode `rgba` little-endian as `0xAABBGGRR` so the shader can read it as four
normalized unsigned bytes; the constants above follow that ordering. State the
byte order in a comment in `instance_data.hpp`.

- [ ] **Step 2: Run to verify failure**

Run: `cmake --build --preset dev`
Expected: FAIL — `render/instance_data.hpp` not found.

- [ ] **Step 3: Implement instance data, buffer, and renderer**

Vertex shader: instance attributes at locations 2 (`vec3 iPos`), 3 (`float iYaw`),
4 (`vec4 iColor` as `GL_UNSIGNED_BYTE` normalized), all with
`glVertexAttribDivisor(.., 1)`. Build the model matrix in the shader from position
and yaw about world Z — no host-side matrix construction.

`Renderer::draw` sequence, each stage bracketed by a `ScopedCpuTimer`:
1. `Stage::replay` — sample `source->current()`
2. `Stage::pack` — `begin_write`, write `Instance` records in place, `end_write`
3. `Stage::opaque` — clear, bind program, set view/projection, one instanced draw
4. `Stage::present` is timed by the caller around `swap()`

The pack loop reads `FrameView` pointers and writes the mapped span directly. No
intermediate container, no per-instance object.

- [ ] **Step 4: Run tests and a real replay**

Run: `cmake --build --preset dev && ctest --preset dev`
Expected: all passing.

Generate a small fixture and render it:
```powershell
./out/build/dev/drone-sim --backend cpu --headless --drones 200 --duration 3 `
  --scenario none --record out/fixture-200.jsonl --no-websocket
./out/build/dev/drone-view --replay out/fixture-200.jsonl --frames 120 `
  --screenshot out/r0-cubes.png
```
Expected: exit 0. Read `out/r0-cubes.png` and confirm 200 distinct cubes are
visible, tinted green (armed). If they are absent, debug before continuing —
do not proceed to the HUD on top of a renderer that draws nothing.

- [ ] **Step 5: Commit**

```bash
git add src/render/instance_data.hpp src/render/instances.hpp src/render/instances.cpp \
        src/render/renderer.hpp src/render/renderer.cpp src/app/view_main.cpp \
        tests/test_instances.cpp CMakeLists.txt
git commit -m "feat(render): draw instanced cubes from a replay source

20-byte instances written in place into a triple-buffered persistent-mapped VBO,
allocated once at reset(n) and fenced per slot. Yaw becomes a model matrix in the
vertex shader, so no host-side matrix work and no per-instance host object -- the
two things that capped the browser viewer near 250 drones."
```

---

### Task 8: ImGui HUD and replay controls

**Files:**
- Create: `src/render/hud.{hpp,cpp}`
- Modify: `src/render/renderer.cpp`, `src/app/view_main.cpp`, `CMakeLists.txt`

**Interfaces:**
- Consumes: `Profiler` (Task 5), `ReplaySource` (Task 3), `Window` (Task 6).
- Produces:
```cpp
namespace drone::render {
class Hud {
public:
    Hud(Window& window);            // installs the ImGui GLFW/GL3 backends
    ~Hud();
    // `source` may be null. `error` is shown as a banner when non-empty.
    void draw(const Profiler& profiler, ReplaySource* source,
              std::string_view error, std::uint64_t frame_index);
};
}
```

Panels for R0 only:
- **HUD:** FPS, frame time, per-stage CPU and GPU mean and p99, drone count,
  mission time, dropped frames, backend label (`replay` at R0), scenario from
  `meta().scenario`, and the replay source's `skipped_lines` when non-zero.
- **Replay controls:** play/pause, a scrub slider over `[0, duration]`, and a
  speed selector offering 0.25, 0.5, 1, 2, 4.
- **Error banner** when the replay failed to load.

Initialize ImGui with `ImGui_ImplOpenGL3_Init("#version 450 core")`.

- [ ] **Step 1: Extend the HUD-facing test**

The HUD itself needs a GL context, so it is verified by the scripted screenshot
rather than a unit test. Instead assert the formatting helper that feeds it, which
lives in `render_core`. Add to `tests/test_profiler.cpp`:

```cpp
TEST_CASE("stage names are stable and complete", "[r0][profiler]") {
    // The HUD labels rows by these names; a missing entry would render blank.
    for (int i = 0; i < static_cast<int>(drone::render::Stage::count_); ++i) {
        const char* name =
            drone::render::Profiler::stage_name(static_cast<drone::render::Stage>(i));
        REQUIRE(name != nullptr);
        REQUIRE(std::string(name).size() > 0);
    }
}
```

- [ ] **Step 2: Run to verify it fails**

Run: `cmake --build --preset dev && ctest --preset dev -R profiler`
Expected: FAIL if `stage_name` is not yet implemented for every enumerator;
otherwise PASS and move on.

- [ ] **Step 3: Implement the HUD**

Time the whole HUD build plus `ImGui_ImplOpenGL3_RenderDrawData` under
`Stage::ui`. Docking is available but do not build a docking layout at R0 — a
single always-visible overlay window plus one controls window is enough.

- [ ] **Step 4: Verify by screenshot**

Run:
```powershell
./out/build/dev/drone-view --replay out/fixture-200.jsonl --frames 90 `
  --screenshot out/r0-hud.png
```
Expected: exit 0. Read `out/r0-hud.png` and confirm the HUD text is legible and
shows a non-zero FPS and per-stage timings. Numbers that are all zero mean the
profiler is not being fed — fix before committing.

- [ ] **Step 5: Commit**

```bash
git add src/render/hud.hpp src/render/hud.cpp src/render/renderer.cpp \
        src/app/view_main.cpp tests/test_profiler.cpp CMakeLists.txt
git commit -m "feat(render): add ImGui HUD and replay controls

Shows measured per-stage CPU and GPU timings with rolling p99, dropped frames,
and skipped recording lines. Replay controls cover play/pause, scrub and speed."
```

---

### Task 9: R0 acceptance

**Files:**
- Create: `scripts/r0_acceptance.ps1`
- Modify: `docs/cpp-port-notes.md`, `README.md`

PowerShell, not Python — `tests/check_retirement.cmake` permits exactly three
`.py` files.

- [ ] **Step 1: Write the acceptance script**

Create `scripts/r0_acceptance.ps1`:

```powershell
#requires -Version 5.1
# R0 acceptance: 10,000-drone replay over a fixed camera path for 30 s at 60 FPS.
#
# --scenario none is mandatory. main.cpp:41-44 rejects scripted scenarios unless
# --backend cpu, and every named scenario opens with a formation whose
# plan_transition builds a dense NxN cost matrix (transitions.cpp:25-89) --
# infeasible at N=10000. Unscripted runs still call takeoff(8.0F)
# (main.cpp:79), so the swarm moves.
param(
    [string]$BuildDir = "out/build/windows-cuda/Release",
    [int]$Drones = 10000,
    [int]$Frames = 1800
)
$ErrorActionPreference = "Stop"
New-Item -ItemType Directory -Force out | Out-Null

$fixture = "out/fixture-$Drones.jsonl"
if (-not (Test-Path $fixture)) {
    & "$BuildDir/drone-sim.exe" --backend gpu --headless --drones $Drones `
        --duration 10 --scenario none --no-websocket --record $fixture
    if ($LASTEXITCODE -ne 0) { throw "fixture generation failed" }
}

& "$BuildDir/drone-view.exe" --replay $fixture --loop --camera path:orbit `
    --frames $Frames --profile out/r0-profile.csv --screenshot out/r0.png
if ($LASTEXITCODE -ne 0) { throw "drone-view failed" }

Get-Content out/r0-profile.csv | Select-String "^# " 
```

- [ ] **Step 2: Generate the fixture**

Run the script's first half only, and record the wall time and file size. If the
CUDA preset is not configured, run `cmake --fresh --preset windows-cuda` then
`cmake --build --preset windows-cuda` first.

Expected: `out/fixture-10000.jsonl` exists, roughly 400-500 MB.

- [ ] **Step 3: Run the full acceptance**

Run: `pwsh -File scripts/r0_acceptance.ps1`
Expected: exit 0 and a printed summary block.

- [ ] **Step 4: Record the measured result honestly**

Read `out/r0.png` to confirm 10,000 cubes actually rendered. Then append a
`## Phase R0 checkpoint` section to `docs/cpp-port-notes.md` in the style of the
existing checkpoints, stating:
- the exact commands run,
- mean and p99 frame time and dropped-frame count **as measured**,
- whether the 60 FPS target was met.

If the target was missed, **do not** claim it was. Record the numbers and stop for
a decision; the prompt's fix order (reduce L0 count, merge draws, compress
instance data, reduce shadow resolution) belongs to R2 and must not be
pre-emptively applied here.

Add a `drone-view` section to `README.md` documenting the flags, and state why
GLFW + glad were chosen over Vulkan: the workload is a handful of instanced draws
and Vulkan's setup cost buys nothing. The prompt asks for this explicitly so the
decision is not re-litigated.

- [ ] **Step 5: Commit**

```bash
git add scripts/r0_acceptance.ps1 docs/cpp-port-notes.md README.md
git commit -m "test(render): add R0 acceptance script and record results

Scripted rather than eyeballed: fixed camera path, CSV profile, PNG screenshot.
Documents why the 10k fixture must use --scenario none."
```

---

# Phase R1 — Assets

### Task 10: Assets into the repo under Git LFS

**Files:**
- Create: `.gitattributes`, `assets/**`
- Modify: `README.md`

- [ ] **Step 1: Configure LFS before copying anything**

Order matters: files added before the `.gitattributes` rule exists are committed
as plain blobs and stay that way.

```bash
git lfs install --local
```

Create `.gitattributes`:

```
# World assets are large static binaries; keep them out of the packfile.
*.glb  filter=lfs diff=lfs merge=lfs -text
*.gltf filter=lfs diff=lfs merge=lfs -text
*.hdr  filter=lfs diff=lfs merge=lfs -text
*.png  filter=lfs diff=lfs merge=lfs -text
*.jpg  filter=lfs diff=lfs merge=lfs -text
```

```bash
git add .gitattributes && git commit -m "build: track world asset binaries with Git LFS"
```

- [ ] **Step 2: Copy the assets**

```powershell
$src = "C:/Users/gundo/Desktop/paralleldronewithoutgazebo/viewer/public/assets"
New-Item -ItemType Directory -Force assets | Out-Null
Copy-Item -Recurse -Force "$src/drones"    assets/
Copy-Item -Recurse -Force "$src/terrain"   assets/
Copy-Item -Recurse -Force "$src/sky"       assets/
Copy-Item -Recurse -Force "$src/obstacles" assets/
```

- [ ] **Step 3: Verify the expected inventory**

Confirm every one of these exists, since R1 tests reference them by path:

```
assets/drones/manifest.json                 assets/drones/quadcopter.glb
assets/drones/quadcopter/rotor_indices.json
assets/terrain/manifest.json                assets/terrain/heightmap.png
assets/terrain/grass.jpg                    assets/sky/sky.hdr
assets/obstacles/manifest.json
assets/obstacles/tree/variant-0.glb         assets/obstacles/tree/variant-1.gltf
assets/obstacles/tree/variant-2.glb
assets/obstacles/house/variant-0.glb        assets/obstacles/house/variant-1.glb
```

Note `tree/variant-1` is `.gltf` while its siblings are `.glb`. That mixed
extension is why the loader's extension fallback is load-bearing, not defensive.

Run `git lfs status` and confirm the binaries are staged as LFS pointers, not
blobs. Total should be about 48 MB.

- [ ] **Step 4: Commit**

```bash
git add assets README.md
git commit -m "assets: import world assets from the retired viewer under LFS

48 MB of drone/terrain/sky/obstacle assets, byte-identical to the retired
browser viewer's public/assets so calibration is preserved. R4 restructures
these into environments/default/."
```

---

### Task 11: Manifest parsing

**Files:**
- Create: `src/render/assets/manifests.{hpp,cpp}`, `tests/test_manifests.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Produces:
```cpp
namespace drone::render {

struct VariantOverride {
    float scale = 1.0F;
    std::array<float, 3> offset{{0.0F, 0.0F, 0.0F}};   // THREE space, y-up
    float yaw_deg = 0.0F;
};

enum class ObstacleSizing { intrinsic, wire, fit };

struct ObstacleSubtypeEntry {
    std::string folder;
    float scale = 1.0F;
    int variants = 1;
    ObstacleSizing sizing = ObstacleSizing::intrinsic;
    std::string extension = "gltf";
    std::vector<VariantOverride> variant_overrides;   // size() == variants
};

struct ObstacleManifest { std::map<std::string, ObstacleSubtypeEntry> subtypes; };

struct TerrainManifest {
    float world_size = 400.0F;
    float max_height = 2.0F;
    int segments = 128;
    std::string heightmap;
    std::string albedo;
    float albedo_repeat = 1.0F;
};

struct DroneModelEntry { std::string gltf; std::string rotor_indices; float scale = 1.0F; };
struct DroneManifest { std::string active; std::map<std::string, DroneModelEntry> models; };

// All throw std::invalid_argument with a descriptive message on malformed input.
[[nodiscard]] ObstacleManifest parse_obstacle_manifest(std::string_view json);
[[nodiscard]] TerrainManifest parse_terrain_manifest(std::string_view json);
[[nodiscard]] DroneManifest parse_drone_manifest(std::string_view json);
[[nodiscard]] std::vector<std::string> parse_rotor_indices(std::string_view json);

[[nodiscard]] std::string read_text_file(const std::filesystem::path& path);
}
```

`variant_overrides` is always padded to `variants` entries with the identity
override, so consumers never bounds-check. Uses picojson (see Global Constraints).

- [ ] **Step 1: Write the failing test against the real manifests**

Create `tests/test_manifests.cpp`. `DRONE_ASSET_DIR` is defined in Step 2.

```cpp
#include "render/assets/manifests.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <stdexcept>

using Catch::Approx;

namespace {
std::filesystem::path asset(const char* relative) {
    return std::filesystem::path(DRONE_ASSET_DIR) / relative;
}
}

TEST_CASE("the real obstacle manifest parses with all overrides",
          "[r1][manifests]") {
    const auto manifest = drone::render::parse_obstacle_manifest(
        drone::render::read_text_file(asset("obstacles/manifest.json")));
    REQUIRE(manifest.subtypes.size() == 2);

    const auto& tree = manifest.subtypes.at("tree");
    REQUIRE(tree.folder == "tree");
    REQUIRE(tree.scale == Approx(1.0F));
    REQUIRE(tree.variants == 3);
    REQUIRE(tree.sizing == drone::render::ObstacleSizing::intrinsic);
    REQUIRE(tree.variant_overrides.size() == 3);
    // Hand-tuned in the browser inspector; losing these means redoing the
    // calibration by hand. Offsets are THREE-space (y-up).
    REQUIRE(tree.variant_overrides[0].scale == Approx(1.08F));
    REQUIRE(tree.variant_overrides[0].offset[1] == Approx(-4.0F));
    REQUIRE(tree.variant_overrides[1].scale == Approx(1.95F));
    REQUIRE(tree.variant_overrides[1].offset[1] == Approx(-5.9F));
    REQUIRE(tree.variant_overrides[2].scale == Approx(1.52F));
    REQUIRE(tree.variant_overrides[2].offset[1] == Approx(-6.95F));

    const auto& house = manifest.subtypes.at("house");
    REQUIRE(house.variants == 2);
    REQUIRE(house.variant_overrides[0].scale == Approx(0.96F));
    REQUIRE(house.variant_overrides[1].scale == Approx(1.78F));
    REQUIRE(house.variant_overrides[1].offset[0] == Approx(-1.3F));
    REQUIRE(house.variant_overrides[1].offset[1] == Approx(0.35F));
    REQUIRE(house.variant_overrides[1].offset[2] == Approx(-0.25F));
    REQUIRE(house.variant_overrides[1].yaw_deg == Approx(0.0F));
}

TEST_CASE("the real terrain manifest parses", "[r1][manifests]") {
    const auto manifest = drone::render::parse_terrain_manifest(
        drone::render::read_text_file(asset("terrain/manifest.json")));
    REQUIRE(manifest.world_size == Approx(400.0F));
    REQUIRE(manifest.max_height == Approx(2.0F));
    REQUIRE(manifest.segments == 128);
    REQUIRE(manifest.heightmap == "heightmap.png");
    REQUIRE(manifest.albedo == "grass.jpg");
    REQUIRE(manifest.albedo_repeat == Approx(90.0F));
}

TEST_CASE("the real drone manifest and rotor indices parse", "[r1][manifests]") {
    const auto manifest = drone::render::parse_drone_manifest(
        drone::render::read_text_file(asset("drones/manifest.json")));
    REQUIRE(manifest.active == "quadcopter");
    const auto& model = manifest.models.at("quadcopter");
    REQUIRE(model.gltf == "quadcopter.glb");
    REQUIRE(model.scale == Approx(0.003F));

    const auto rotors = drone::render::parse_rotor_indices(
        drone::render::read_text_file(asset("drones/quadcopter/rotor_indices.json")));
    REQUIRE(rotors.size() == 4);
    REQUIRE(rotors[0] == "default012");
    REQUIRE(rotors[3] == "default015");
}

TEST_CASE("missing variantOverrides are padded to identity", "[r1][manifests]") {
    const auto manifest = drone::render::parse_obstacle_manifest(R"({
        "subtypes": { "rock": { "folder": "rock", "scale": 2.0, "variants": 3 } }
    })");
    const auto& rock = manifest.subtypes.at("rock");
    REQUIRE(rock.variant_overrides.size() == 3);
    for (const auto& ov : rock.variant_overrides) {
        REQUIRE(ov.scale == Approx(1.0F));
        REQUIRE(ov.offset[0] == Approx(0.0F));
        REQUIRE(ov.yaw_deg == Approx(0.0F));
    }
    REQUIRE(rock.sizing == drone::render::ObstacleSizing::intrinsic);
    REQUIRE(rock.extension == "gltf");
}

TEST_CASE("sizing modes parse and unknown ones are rejected", "[r1][manifests]") {
    const auto wire = drone::render::parse_obstacle_manifest(
        R"({"subtypes":{"a":{"folder":"a","variants":1,"sizing":"wire"}}})");
    REQUIRE(wire.subtypes.at("a").sizing == drone::render::ObstacleSizing::wire);
    const auto fit = drone::render::parse_obstacle_manifest(
        R"({"subtypes":{"a":{"folder":"a","variants":1,"sizing":"fit"}}})");
    REQUIRE(fit.subtypes.at("a").sizing == drone::render::ObstacleSizing::fit);
    REQUIRE_THROWS_AS(
        drone::render::parse_obstacle_manifest(
            R"({"subtypes":{"a":{"folder":"a","variants":1,"sizing":"blob"}}})"),
        std::invalid_argument);
}

TEST_CASE("malformed manifests throw rather than silently defaulting",
          "[r1][manifests]") {
    REQUIRE_THROWS_AS(drone::render::parse_obstacle_manifest("not json"),
                      std::invalid_argument);
    REQUIRE_THROWS_AS(drone::render::parse_obstacle_manifest("{}"),
                      std::invalid_argument);          // no subtypes
    REQUIRE_THROWS_AS(drone::render::parse_terrain_manifest(
        R"({"worldSize":0,"maxHeight":2,"segments":128})"), std::invalid_argument);
    REQUIRE_THROWS_AS(drone::render::parse_obstacle_manifest(
        R"({"subtypes":{"a":{"folder":"a","variants":0}}})"),
        std::invalid_argument);
    REQUIRE_THROWS_AS(drone::render::read_text_file("nope/nope.json"),
                      std::runtime_error);
}
```

- [ ] **Step 2: Wire picojson into render_core and define the asset dir; verify failure**

In `CMakeLists.txt`, move the `picojson` `CPMAddPackage` out of the
`DRONE_BUILD_TESTS` block up to the other top-level packages, then:

```cmake
target_include_directories(render_core PRIVATE "${picojson_SOURCE_DIR}")
target_compile_definitions(render_core
    PRIVATE DRONE_ASSET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/assets")
```

Add `src/render/assets/manifests.cpp` to `render_core`, `tests/test_manifests.cpp`
to `swarm_tests`, and give `swarm_tests` the same `DRONE_ASSET_DIR` definition.

Run: `cmake --preset dev && cmake --build --preset dev`
Expected: FAIL — `render/assets/manifests.hpp` not found.

- [ ] **Step 3: Implement the parsers**

Validate: `worldSize > 0`, `maxHeight >= 0`, `segments >= 1`, `variants >= 1`,
`scale > 0`. Reject an unknown `sizing`. Pad `variant_overrides` to `variants`.
Include `picojson.h` only from the `.cpp`, never the header, so picojson stays out
of `render_core`'s public interface.

- [ ] **Step 4: Run the tests**

Run: `cmake --build --preset dev && ctest --preset dev -R manifests`
Expected: PASS, 6 cases.

- [ ] **Step 5: Commit**

```bash
git add src/render/assets/manifests.hpp src/render/assets/manifests.cpp \
        tests/test_manifests.cpp CMakeLists.txt
git commit -m "feat(render): parse drone, terrain, and obstacle manifests

Tests assert the real hand-tuned variantOverrides values so the calibration
cannot regress silently. Malformed manifests throw instead of defaulting."
```

---

### Task 12: Obstacle transform math

The parity core of R1. Pure functions, no GL, no file I/O.

**Files:**
- Create: `src/render/assets/obstacle_transform.{hpp,cpp}`, `tests/test_obstacle_transform.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Consumes: `VariantOverride`, `ObstacleSizing`, `ObstacleSubtypeEntry` (Task 11); `drone::Obstacle` (`src/sim/obstacles.hpp:20`); `gltf_basis()` (Task 2).
- Produces:
```cpp
namespace drone::render {

struct ObstaclePlacement {
    glm::vec3 position{};      // world, z-up
    float yaw_radians = 0.0F;  // about world Z
    glm::vec3 scale{1.0F};     // world axes
};

// Resolves which model variant an obstacle uses.
// `instance_index` is its position within its own subtype's list, matching the
// browser viewer's round-robin fallback.
[[nodiscard]] int resolve_variant(
    const Obstacle& obstacle, int variant_count, std::size_t instance_index) noexcept;

// The full placement composition. Ported from
// viewer/src/scene/Obstacles.tsx:154-172 and :236-257.
[[nodiscard]] ObstaclePlacement place_obstacle(
    const Obstacle& obstacle, float subtype_scale, ObstacleSizing sizing,
    const VariantOverride& override_) noexcept;

}  // namespace drone::render
```

- [ ] **Step 1: Write the failing test**

Create `tests/test_obstacle_transform.cpp`. These expectations are hand-derived
from the TypeScript; do not weaken them to match an implementation.

```cpp
#include "render/assets/obstacle_transform.hpp"

#include "render/assets/manifests.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using Catch::Approx;
using drone::render::ObstacleSizing;
using drone::render::VariantOverride;

TEST_CASE("box obstacles are anchored to the ground, not their centre",
          "[r1][obstacle-transform]") {
    // The sim puts box pos.z at the collision centre; building GLBs put their
    // origin at the base, so the visual drops by half_extents.z before the
    // override offset is applied. Obstacles.tsx:161-165.
    auto box = drone::Obstacle::box({10.0F, -20.0F, 6.0F}, {3.0F, 4.0F, 6.0F});
    const VariantOverride identity{};
    const auto placed = drone::render::place_obstacle(
        box, 1.0F, ObstacleSizing::intrinsic, identity);
    REQUIRE(placed.position.x == Approx(10.0F));
    REQUIRE(placed.position.y == Approx(-20.0F));
    REQUIRE(placed.position.z == Approx(0.0F));       // 6 - 6
}

TEST_CASE("non-box obstacles keep their z", "[r1][obstacle-transform]") {
    auto cylinder = drone::Obstacle::cylinder({1.0F, 2.0F, 7.0F}, 2.0F, 10.0F);
    const auto placed = drone::render::place_obstacle(
        cylinder, 1.0F, ObstacleSizing::intrinsic, VariantOverride{});
    REQUIRE(placed.position.z == Approx(7.0F));
}

TEST_CASE("override offsets convert from THREE y-up to world z-up",
          "[r1][obstacle-transform]") {
    // Obstacles.tsx:166 applies offset[1] to THREE's Y (world up) and offset[2]
    // to THREE's Z (world Y). Copying the triple verbatim would be wrong.
    auto cylinder = drone::Obstacle::cylinder({0.0F, 0.0F, 0.0F}, 1.0F, 2.0F);
    VariantOverride ov{};
    ov.offset = {{1.0F, 2.0F, 3.0F}};
    const auto placed = drone::render::place_obstacle(
        cylinder, 1.0F, ObstacleSizing::intrinsic, ov);
    REQUIRE(placed.position.x == Approx(1.0F));    // offset[0] -> world X
    REQUIRE(placed.position.y == Approx(3.0F));    // offset[2] -> world Y
    REQUIRE(placed.position.z == Approx(2.0F));    // offset[1] -> world Z (up)
}

TEST_CASE("intrinsic and fit sizing both use the manifest scale",
          "[r1][obstacle-transform]") {
    // 'fit' is reserved and behaves as 'intrinsic' today: Obstacles.tsx:243.
    auto sphere = drone::Obstacle::sphere({0.0F, 0.0F, 0.0F}, 5.0F);
    VariantOverride ov{};
    ov.scale = 2.0F;
    for (const auto sizing : {ObstacleSizing::intrinsic, ObstacleSizing::fit}) {
        const auto placed =
            drone::render::place_obstacle(sphere, 1.5F, sizing, ov);
        REQUIRE(placed.scale.x == Approx(3.0F));   // 1.5 * 2.0
        REQUIRE(placed.scale.y == Approx(3.0F));
        REQUIRE(placed.scale.z == Approx(3.0F));
    }
}

TEST_CASE("wire sizing derives scale from the collision primitive",
          "[r1][obstacle-transform]") {
    // Obstacles.tsx:247-255, with the THREE (x, z, y) ordering undone.
    const VariantOverride identity{};

    auto box = drone::Obstacle::box({0.0F, 0.0F, 0.0F}, {3.0F, 4.0F, 5.0F});
    const auto boxed = drone::render::place_obstacle(
        box, 1.0F, ObstacleSizing::wire, identity);
    REQUIRE(boxed.scale.x == Approx(6.0F));
    REQUIRE(boxed.scale.y == Approx(8.0F));
    REQUIRE(boxed.scale.z == Approx(10.0F));

    auto cylinder = drone::Obstacle::cylinder({0.0F, 0.0F, 0.0F}, 2.0F, 9.0F);
    const auto cyl = drone::render::place_obstacle(
        cylinder, 1.0F, ObstacleSizing::wire, identity);
    REQUIRE(cyl.scale.x == Approx(4.0F));
    REQUIRE(cyl.scale.y == Approx(4.0F));
    REQUIRE(cyl.scale.z == Approx(9.0F));

    auto sphere = drone::Obstacle::sphere({0.0F, 0.0F, 0.0F}, 3.0F);
    const auto sph = drone::render::place_obstacle(
        sphere, 1.0F, ObstacleSizing::wire, identity);
    REQUIRE(sph.scale.x == Approx(6.0F));
    REQUIRE(sph.scale.z == Approx(6.0F));
}

TEST_CASE("yawDeg becomes radians about world Z", "[r1][obstacle-transform]") {
    auto sphere = drone::Obstacle::sphere({0.0F, 0.0F, 0.0F}, 1.0F);
    VariantOverride ov{};
    ov.yaw_deg = 90.0F;
    const auto placed = drone::render::place_obstacle(
        sphere, 1.0F, ObstacleSizing::intrinsic, ov);
    REQUIRE(placed.yaw_radians == Approx(1.57079633F).margin(1e-6));
}

TEST_CASE("variant resolution honours the sim then falls back round-robin",
          "[r1][obstacle-transform]") {
    // Obstacles.tsx:99-105.
    auto obstacle = drone::Obstacle::sphere({0, 0, 0}, 1.0F);
    obstacle.variant = 2;
    REQUIRE(drone::render::resolve_variant(obstacle, 3, 0) == 2);

    obstacle.variant = -1;                       // absent
    REQUIRE(drone::render::resolve_variant(obstacle, 3, 4) == 1);   // 4 % 3

    obstacle.variant = 7;                        // out of range
    REQUIRE(drone::render::resolve_variant(obstacle, 3, 4) == 1);

    obstacle.variant = 0;
    REQUIRE(drone::render::resolve_variant(obstacle, 3, 9) == 0);
}

TEST_CASE("the real tree and house variants land where the viewer put them",
          "[r1][obstacle-transform]") {
    // R1's acceptance criterion in executable form. Values derived by applying
    // Obstacles.tsx's composition to the real manifest overrides.
    const auto manifest = drone::render::parse_obstacle_manifest(
        drone::render::read_text_file(
            std::filesystem::path(DRONE_ASSET_DIR) / "obstacles/manifest.json"));

    const auto& tree = manifest.subtypes.at("tree");
    auto trunk = drone::Obstacle::cylinder({12.0F, -8.0F, 0.0F}, 1.5F, 14.0F);
    trunk.subtype = "tree";

    // variant 0: scale 1.08, offset [0, -4, 0] -> world z -4.
    auto placed = drone::render::place_obstacle(
        trunk, tree.scale, tree.sizing, tree.variant_overrides[0]);
    REQUIRE(placed.position.x == Approx(12.0F));
    REQUIRE(placed.position.y == Approx(-8.0F));
    REQUIRE(placed.position.z == Approx(-4.0F));
    REQUIRE(placed.scale.x == Approx(1.08F));

    // variant 1: scale 1.95, offset [0, -5.9, 0].
    placed = drone::render::place_obstacle(
        trunk, tree.scale, tree.sizing, tree.variant_overrides[1]);
    REQUIRE(placed.position.z == Approx(-5.9F));
    REQUIRE(placed.scale.x == Approx(1.95F));

    // variant 2: scale 1.52, offset [0, -6.95, 0].
    placed = drone::render::place_obstacle(
        trunk, tree.scale, tree.sizing, tree.variant_overrides[2]);
    REQUIRE(placed.position.z == Approx(-6.95F));
    REQUIRE(placed.scale.x == Approx(1.52F));

    const auto& house = manifest.subtypes.at("house");
    auto building = drone::Obstacle::box({30.0F, 40.0F, 5.0F}, {6.0F, 8.0F, 5.0F});
    building.subtype = "house";

    // variant 0: scale 0.96, zero offset, ground-anchored to z = 0.
    placed = drone::render::place_obstacle(
        building, house.scale, house.sizing, house.variant_overrides[0]);
    REQUIRE(placed.position.x == Approx(30.0F));
    REQUIRE(placed.position.y == Approx(40.0F));
    REQUIRE(placed.position.z == Approx(0.0F));
    REQUIRE(placed.scale.x == Approx(0.96F));

    // variant 1: scale 1.78, offset [-1.3, 0.35, -0.25]
    //   -> world (x-1.3, y-0.25, z+0.35), z anchored from 5 - 5 = 0.
    placed = drone::render::place_obstacle(
        building, house.scale, house.sizing, house.variant_overrides[1]);
    REQUIRE(placed.position.x == Approx(28.7F));
    REQUIRE(placed.position.y == Approx(39.75F));
    REQUIRE(placed.position.z == Approx(0.35F));
    REQUIRE(placed.scale.x == Approx(1.78F));
}
```

- [ ] **Step 2: Register and verify failure**

Add `src/render/assets/obstacle_transform.cpp` to `render_core` and the test to
`swarm_tests`.
Run: `cmake --build --preset dev`
Expected: FAIL — header not found.

- [ ] **Step 3: Implement place_obstacle and resolve_variant**

Follow the composition in the spec exactly. Order: compute `groundZ`, then add the
remapped offset, then yaw, then `base * override.scale`.

- [ ] **Step 4: Run the tests**

Run: `cmake --build --preset dev && ctest --preset dev -R obstacle-transform`
Expected: PASS, 8 cases.

- [ ] **Step 5: Commit**

```bash
git add src/render/assets/obstacle_transform.hpp \
        src/render/assets/obstacle_transform.cpp \
        tests/test_obstacle_transform.cpp CMakeLists.txt
git commit -m "feat(render): port obstacle placement math from the browser viewer

Ground-anchors boxes by half_extents.z, remaps THREE y-up override offsets into
world z-up, reproduces all three sizing modes and the round-robin variant
fallback. Tests pin the real tree and house variant placements, which is R1's
acceptance criterion in executable form."
```

---

### Task 13: glTF loading with per-material merge

**Files:**
- Create: `src/render/assets/gltf.{hpp,cpp}`, `tests/test_gltf_merge.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Consumes: `gltf_basis()` (Task 2).
- Produces:
```cpp
namespace drone::render {

struct MeshVertex { glm::vec3 position; glm::vec3 normal; glm::vec2 uv; };

struct MaterialGroup {
    std::string material_name;
    std::vector<MeshVertex> vertices;
    std::vector<std::uint32_t> indices;
    glm::vec4 base_color{1.0F};
    std::string base_color_texture;      // URI or empty
    bool double_sided = false;
};

struct RotorGroup {
    std::string node_name;
    std::vector<MeshVertex> vertices;    // recentred on its own bbox centre
    std::vector<std::uint32_t> indices;
    glm::vec3 local_position{};          // recovered bbox centre, model space
};

struct LoadedModel {
    std::vector<MaterialGroup> body;
    std::vector<RotorGroup> rotors;
    glm::vec3 bbox_min{}; glm::vec3 bbox_max{};
    std::vector<std::string> warnings;
};

// `rotor_names` come from rotor_indices.json; empty means treat every mesh as
// body. `blocked_materials` are dropped before merging.
// Throws std::runtime_error when the file cannot be parsed at all.
[[nodiscard]] LoadedModel load_model(
    const std::filesystem::path& path,
    const std::vector<std::string>& rotor_names,
    const std::set<std::string>& blocked_materials);

// Per-subtype material blocklist, ported from
// viewer/src/data/assets/obstacleLoader.ts:214-229.
[[nodiscard]] const std::set<std::string>& blocked_materials_for(
    std::string_view subtype);

// Resolves `scene.<ext>` or `variant-<i>.<ext>`, honouring the manifest's
// extension hint and falling back to the other format when absent.
[[nodiscard]] std::optional<std::filesystem::path> resolve_variant_path(
    const std::filesystem::path& folder, int variant_index, int variant_count,
    std::string_view preferred_extension);

}  // namespace drone::render
```

Node-local transforms are baked into vertex positions (and normals, via the
inverse transpose) so a per-instance matrix is the *obstacle* matrix, not a
per-submesh one — the reason the browser viewer could use one instanced mesh per
material. Skinned meshes and meshes without positions are skipped with a warning.
`gltf_basis()` is applied last, so all output is world-oriented.

- [ ] **Step 1: Write the failing test against the real GLBs**

Create `tests/test_gltf_merge.cpp`:

```cpp
#include "render/assets/gltf.hpp"

#include <catch2/catch_test_macros.hpp>

#include <filesystem>

namespace {
std::filesystem::path asset(const char* relative) {
    return std::filesystem::path(DRONE_ASSET_DIR) / relative;
}
}

TEST_CASE("a real obstacle GLB merges into per-material groups",
          "[r1][gltf]") {
    const auto model = drone::render::load_model(
        asset("obstacles/tree/variant-0.glb"), {}, {});
    REQUIRE_FALSE(model.body.empty());
    for (const auto& group : model.body) {
        REQUIRE_FALSE(group.vertices.empty());
        REQUIRE(group.indices.size() % 3 == 0);
        for (const auto index : group.indices) {
            REQUIRE(index < group.vertices.size());
        }
    }
    // Bounding box must be non-degenerate and finite.
    REQUIRE(model.bbox_max.x > model.bbox_min.x);
    REQUIRE(model.bbox_max.z > model.bbox_min.z);
}

TEST_CASE("the mixed-extension tree variant loads as .gltf", "[r1][gltf]") {
    // variant-1 is .gltf while its siblings are .glb; the fallback is
    // load-bearing, not defensive. obstacleLoader.ts:172-202.
    const auto folder = asset("obstacles/tree");
    const auto resolved =
        drone::render::resolve_variant_path(folder, 1, 3, "glb");
    REQUIRE(resolved.has_value());
    REQUIRE(resolved->extension() == ".gltf");

    const auto zero = drone::render::resolve_variant_path(folder, 0, 3, "gltf");
    REQUIRE(zero.has_value());
    REQUIRE(zero->extension() == ".glb");

    // variants == 1 resolves scene.<ext>, not variant-0.<ext>.
    const auto single =
        drone::render::resolve_variant_path(folder, 0, 1, "glb");
    REQUIRE_FALSE(single.has_value());     // no scene.glb in this folder

    const auto missing =
        drone::render::resolve_variant_path(folder, 9, 12, "glb");
    REQUIRE_FALSE(missing.has_value());
}

TEST_CASE("the house blocklist drops the fire-escape stairs", "[r1][gltf]") {
    const auto& blocked = drone::render::blocked_materials_for("house");
    REQUIRE(blocked.contains("Stairs"));
    REQUIRE(blocked.contains("Street lamp"));
    REQUIRE(blocked.contains("Ground"));
    REQUIRE(blocked.size() == 12);
    // Unknown subtypes block nothing.
    REQUIRE(drone::render::blocked_materials_for("tree").empty());

    const auto unfiltered = drone::render::load_model(
        asset("obstacles/house/variant-0.glb"), {}, {});
    const auto filtered = drone::render::load_model(
        asset("obstacles/house/variant-0.glb"), {}, blocked);

    std::size_t unfiltered_verts = 0;
    for (const auto& g : unfiltered.body) unfiltered_verts += g.vertices.size();
    std::size_t filtered_verts = 0;
    for (const auto& g : filtered.body) filtered_verts += g.vertices.size();

    // Stairs alone is ~11k vertices paid per instance.
    REQUIRE(filtered_verts < unfiltered_verts);
    for (const auto& g : filtered.body) REQUIRE_FALSE(blocked.contains(g.material_name));
}

TEST_CASE("the drone GLB separates its four rotors", "[r1][gltf]") {
    const auto rotors = std::vector<std::string>{
        "default012", "default013", "default014", "default015"};
    const auto model =
        drone::render::load_model(asset("drones/quadcopter.glb"), rotors, {});
    REQUIRE(model.rotors.size() == 4);
    REQUIRE_FALSE(model.body.empty());
    // Rotor geometry is recentred so a vertex-shader spin rotates in place;
    // the recovered offset lives in local_position. gltfWalker.ts:70-96.
    for (const auto& rotor : model.rotors) {
        glm::vec3 centroid{0.0F};
        for (const auto& v : rotor.vertices) centroid += v.position;
        centroid /= static_cast<float>(rotor.vertices.size());
        REQUIRE(glm::length(centroid) < 1.0F);
    }
    // The four rotors must not all sit at the origin -- some exporters encode
    // placement in vertex coordinates rather than node translation.
    const float spread = glm::length(
        model.rotors[0].local_position - model.rotors[1].local_position);
    REQUIRE(spread > 0.0F);
}

TEST_CASE("an unreadable model throws", "[r1][gltf]") {
    REQUIRE_THROWS_AS(drone::render::load_model("nope.glb", {}, {}),
                      std::runtime_error);
}
```

- [ ] **Step 2: Add cgltf and verify failure**

```cmake
CPMAddPackage(
    NAME cgltf
    GITHUB_REPOSITORY jkuhlmann/cgltf
    GIT_TAG v1.15
    DOWNLOAD_ONLY YES
)
```
Add `"${cgltf_SOURCE_DIR}"` to `render_core`'s private includes and
`src/render/assets/gltf.cpp` to its sources; register the test.

Run: `cmake --preset dev && cmake --build --preset dev`
Expected: FAIL — header not found.

- [ ] **Step 3: Implement load_model**

Define `CGLTF_IMPLEMENTATION` in exactly one translation unit. Use
`cgltf_parse_file`, `cgltf_load_buffers`, `cgltf_validate`. Walk nodes
recursively accumulating world matrices; for each mesh primitive read
`POSITION`, `NORMAL` and `TEXCOORD_0` via `cgltf_accessor_read_float`, bake the
node matrix, bucket by material name, then concatenate per bucket with index
rebasing. For rotors, bake, compute the bbox centre, store it as
`local_position`, and translate the geometry by its negation.

- [ ] **Step 4: Run the tests**

Run: `cmake --build --preset dev && ctest --preset dev -R gltf`
Expected: PASS, 5 cases.

- [ ] **Step 5: Commit**

```bash
git add src/render/assets/gltf.hpp src/render/assets/gltf.cpp \
        tests/test_gltf_merge.cpp CMakeLists.txt
git commit -m "feat(render): load glTF with per-material merge and baked transforms

Bakes node transforms into vertices so one instanced draw per material suffices.
Ports the house aux-mesh blocklist verbatim, including the ~11k-vertex Stairs
mesh, and the extension fallback the mixed-format tree folder depends on."
```

---

### Task 14: Heightmap decoding and normal derivation

**Files:**
- Create: `src/render/assets/heightmap.{hpp,cpp}`, `tests/test_heightmap.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Produces:
```cpp
namespace drone::render {

struct Heightmap {
    int width = 0;
    int height = 0;
    std::vector<unsigned char> red;      // one byte per pixel, the R channel
};

// Throws std::runtime_error when the image cannot be decoded.
[[nodiscard]] Heightmap load_heightmap(const std::filesystem::path& path);

// Central-difference normal map, RGBA8, encoded n * 0.5 + 0.5.
// Ported from viewer/src/data/assets/heightmapNormals.ts:15-55.
[[nodiscard]] std::vector<unsigned char> derive_normal_map(
    const Heightmap& map, float max_height, float world_size);

// Bilinear height sample in metres at a normalized [0,1] coordinate.
[[nodiscard]] float sample_height(
    const Heightmap& map, float u, float v, float max_height) noexcept;

}  // namespace drone::render
```

- [ ] **Step 1: Write the failing test**

Create `tests/test_heightmap.cpp`:

```cpp
#include "render/assets/heightmap.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <filesystem>

using Catch::Approx;

TEST_CASE("a flat heightmap encodes to the neutral normal", "[r1][heightmap]") {
    // heightmapNormals.ts:37 -- a flat sample is (0.5, 0.5, 1.0).
    drone::render::Heightmap flat;
    flat.width = 8;
    flat.height = 8;
    flat.red.assign(64, 128);
    const auto normals = drone::render::derive_normal_map(flat, 2.0F, 400.0F);
    REQUIRE(normals.size() == 64 * 4);
    for (std::size_t i = 0; i < normals.size(); i += 4) {
        REQUIRE(normals[i] == 128);
        REQUIRE(normals[i + 1] == 128);
        REQUIRE(normals[i + 2] == 255);
        REQUIRE(normals[i + 3] == 255);
    }
}

TEST_CASE("a west-to-east ramp tilts the normal in X", "[r1][heightmap]") {
    drone::render::Heightmap ramp;
    ramp.width = 16;
    ramp.height = 4;
    ramp.red.resize(64);
    for (int y = 0; y < 4; ++y) {
        for (int x = 0; x < 16; ++x) {
            ramp.red[static_cast<std::size_t>(y) * 16 + x] =
                static_cast<unsigned char>(x * 16);
        }
    }
    const auto normals = drone::render::derive_normal_map(ramp, 10.0F, 16.0F);
    // Height increases with x, so nx = -dz/dx < 0, encoding below 128.
    const std::size_t middle = (1 * 16 + 8) * 4;
    REQUIRE(normals[middle] < 128);
    REQUIRE(normals[middle + 1] == 128);      // flat along y
    REQUIRE(normals[middle + 2] > 128);
}

TEST_CASE("border sampling clamps rather than wrapping", "[r1][heightmap]") {
    // heightmapNormals.ts:28-31 clamps; wrapping would create a seam artefact.
    drone::render::Heightmap step;
    step.width = 4;
    step.height = 1;
    step.red = {0, 0, 255, 255};
    const auto normals = drone::render::derive_normal_map(step, 5.0F, 4.0F);
    REQUIRE(normals.size() == 16);
    for (std::size_t i = 0; i < normals.size(); i += 4) {
        REQUIRE(normals[i + 3] == 255);
    }
    // The leftmost pixel clamps to itself, so its slope is zero.
    REQUIRE(normals[0] == 128);
}

TEST_CASE("the real heightmap decodes", "[r1][heightmap]") {
    const auto map = drone::render::load_heightmap(
        std::filesystem::path(DRONE_ASSET_DIR) / "terrain/heightmap.png");
    REQUIRE(map.width > 0);
    REQUIRE(map.height > 0);
    REQUIRE(map.red.size() ==
            static_cast<std::size_t>(map.width) * static_cast<std::size_t>(map.height));
    const auto normals = drone::render::derive_normal_map(map, 2.0F, 400.0F);
    REQUIRE(normals.size() == map.red.size() * 4);
}

TEST_CASE("height sampling spans zero to max_height", "[r1][heightmap]") {
    drone::render::Heightmap map;
    map.width = 2;
    map.height = 1;
    map.red = {0, 255};
    REQUIRE(drone::render::sample_height(map, 0.0F, 0.0F, 2.0F) == Approx(0.0F));
    REQUIRE(drone::render::sample_height(map, 1.0F, 0.0F, 2.0F) == Approx(2.0F));
    // Out-of-range coordinates clamp instead of reading out of bounds.
    REQUIRE(drone::render::sample_height(map, -5.0F, 9.0F, 2.0F) == Approx(0.0F));
}

TEST_CASE("a missing image throws", "[r1][heightmap]") {
    REQUIRE_THROWS_AS(drone::render::load_heightmap("nope.png"),
                      std::runtime_error);
}
```

- [ ] **Step 2: Register and verify failure**

Add `src/render/assets/heightmap.cpp` to `render_core`, give `render_core`
`"${stb_SOURCE_DIR}"` as a private include, register the test.

Run: `cmake --build --preset dev`
Expected: FAIL — header not found.

- [ ] **Step 3: Implement**

`STB_IMAGE_IMPLEMENTATION` in this translation unit only; request 1 channel from
`stbi_load`. `derive_normal_map` follows the formula in the spec exactly:
`pixelStep = world_size / width`, central differences over clamped samples,
normalize, encode `round((n * 0.5 + 0.5) * 255)`.

- [ ] **Step 4: Run the tests**

Run: `cmake --build --preset dev && ctest --preset dev -R heightmap`
Expected: PASS, 6 cases.

- [ ] **Step 5: Commit**

```bash
git add src/render/assets/heightmap.hpp src/render/assets/heightmap.cpp \
        tests/test_heightmap.cpp CMakeLists.txt
git commit -m "feat(render): decode heightmaps and derive normals

Central-difference derivation ported from the browser viewer, including border
clamping, verified against the real terrain heightmap."
```

---

### Task 15: Terrain rendering with the skirt frame

**Files:**
- Create: `src/render/terrain.{hpp,cpp}`
- Modify: `src/render/renderer.cpp`, `CMakeLists.txt`

**Interfaces:**
- Consumes: `TerrainManifest` (Task 11), `Heightmap`/`derive_normal_map` (Task 14), `ShaderProgram` (Task 6).
- Produces:
```cpp
namespace drone::render {
class Terrain {
public:
    // Falls back to the debug grid when assets are missing; never throws for a
    // missing heightmap or albedo.
    Terrain(const std::filesystem::path& asset_dir, const TerrainManifest& manifest);
    void draw(const glm::mat4& view, const glm::mat4& projection, bool realistic) const;
    [[nodiscard]] bool using_fallback() const noexcept;
};
}
```

Geometry, all values cited:
- **Displaced grid:** `segments x segments` quads over `world_size`, displaced in the
  vertex shader by the heightmap times `max_height`. Albedo tiled `albedo_repeat`
  times per side (90 for the real manifest), roughness 0.95, metalness 0.
- **Skirt:** a *frame*, not a downward skirt. Outer `world_size * 10`, inner hole
  `world_size`, at `z = -0.05`, unlit `0x4f5a3a`, neither casting nor receiving
  shadows, realistic mode only. Cite `Terrain.tsx:157-174` **and** its comment: the
  earlier oversized-plane-under-the-terrain version z-fought where the displaced
  heightmap dipped to ~0, producing stipple that read as spurious shadows.
- **Fallback:** `400 x 400` plane at `z = -0.02` in `0x0a1410` roughness 1, plus a
  60-division grid in `0x112211` / `0x0d1a0d` (`Terrain.tsx:67-77`). Also used in
  debug mode even when assets loaded, matching `Terrain.tsx:66`.

- [ ] **Step 1: Implement Terrain and render it**

No unit test: this is geometry whose correctness is visual. It is covered by the
Task 19 side-by-side. Wire it into `Renderer::draw` under `Stage::opaque`, before
the drone instances.

- [ ] **Step 2: Verify by screenshot**

Run:
```powershell
./out/build/dev/drone-view --replay out/fixture-200.jsonl --frames 60 `
  --camera fixed:viewer-default --screenshot out/r1-terrain.png
```
Expected: exit 0. Read `out/r1-terrain.png` and confirm: displaced green terrain,
no hard edge at the border, and no stippled dark patches in the low spots. Stipple
means the skirt is z-fighting — check it is the frame geometry with a hole, not a
plane underneath.

- [ ] **Step 3: Verify the fallback path**

Temporarily rename `assets/terrain/heightmap.png`, re-run, and confirm the debug
grid renders instead of a crash or a black screen. Restore the file.

- [ ] **Step 4: Commit**

```bash
git add src/render/terrain.hpp src/render/terrain.cpp src/render/renderer.cpp CMakeLists.txt
git commit -m "feat(render): render displaced terrain with the skirt frame

The skirt is a frame with the terrain footprint punched out, not a plane
underneath: the plane version z-fought where the heightmap dipped to zero.
Missing assets fall back to the debug grid rather than failing."
```

---

### Task 16: HDR sky

**Files:**
- Create: `src/render/sky.{hpp,cpp}`
- Modify: `src/render/renderer.cpp`, `CMakeLists.txt`

**Interfaces:**
- Produces:
```cpp
namespace drone::render {
class Sky {
public:
    // Falls back to the debug background when the HDR is missing.
    explicit Sky(const std::filesystem::path& hdr_path);
    void draw_background(const glm::mat4& view, const glm::mat4& projection) const;
    // SH9 irradiance coefficients for the diffuse environment term.
    [[nodiscard]] const std::array<glm::vec3, 9>& irradiance() const noexcept;
    [[nodiscard]] float intensity() const noexcept;   // ramps to 0.35
    void advance(float delta_seconds) noexcept;
    [[nodiscard]] bool using_fallback() const noexcept;
};
}
```

- Load the equirectangular Radiance HDR with `stbi_loadf`, upload as a float
  texture, and draw the background with a full-screen triangle that reconstructs a
  view ray. No cubemap conversion is required for the background.
- Project the equirect into **SH9 irradiance** for the diffuse term, with
  solid-angle weighting per texel.
- Environment intensity ramps `0` to `0.35` over 0.35 s
  (`SceneRoot.tsx` `HDR_TARGET_INTENSITY`, `HDR_FADE_SECONDS`). The ramp exists
  because a single-frame activation reads as a saturation spike.
- Tone mapping is Khronos PBR Neutral at exposure 1.0
  (`SceneRoot.tsx:261-262`), applied in the fragment shader.
- Debug mode: background `0x080810` with `fogExp2` density `0.006`. **Realistic
  mode has no fog** — `SceneRoot.tsx:170`'s comment claims otherwise, but that
  branch renders only `HdrSky`. Follow the code and say so in a comment.
- **Per the spec, no GGX-prefiltered specular cubemap in R1.** Add a comment
  saying so and why: terrain and obstacles are roughness 0.95; the glossy
  `Paint_Gloss_*` drone materials that need it arrive in R2.

- [ ] **Step 1: Implement Sky and wire it in**

Draw the background first each frame, with depth writes off.

- [ ] **Step 2: Verify by screenshot**

Run the same command as Task 15 with `--screenshot out/r1-sky.png`. Read it and
confirm a plausible sky with terrain lit consistently — not a black void, not a
blown-out white field. A blown-out result usually means the intensity ramp is
being skipped or exposure is misapplied.

- [ ] **Step 3: Commit**

```bash
git add src/render/sky.hpp src/render/sky.cpp src/render/renderer.cpp CMakeLists.txt
git commit -m "feat(render): add HDR sky background with SH9 irradiance

Equirect background plus SH9 diffuse irradiance at the viewer's 0.35 intensity
with its 0.35 s ramp, and Khronos PBR Neutral tone mapping at exposure 1.0.
GGX-prefiltered specular is deliberately deferred to R2 per the spec."
```

---

### Task 17: Obstacle rendering

**Files:**
- Create: `src/render/obstacle_renderer.{hpp,cpp}`
- Modify: `src/render/renderer.cpp`, `CMakeLists.txt`

**Interfaces:**
- Consumes: `place_obstacle`/`resolve_variant` (Task 12), `load_model`/`resolve_variant_path`/`blocked_materials_for` (Task 13), `parse_obstacle_manifest` (Task 11).
- Produces:
```cpp
namespace drone::render {
class ObstacleRenderer {
public:
    ObstacleRenderer(const std::filesystem::path& asset_dir);
    // Rebuilds instance batches. Call when the obstacle set changes, not per frame.
    void set_obstacles(const std::vector<Obstacle>& obstacles);
    void draw(const glm::mat4& view, const glm::mat4& projection,
              const Sky& sky, bool realistic) const;
    // Obstacles whose subtype has no usable model, drawn as primitive hitboxes.
    [[nodiscard]] std::size_t fallback_count() const noexcept;
    [[nodiscard]] const std::vector<std::string>& warnings() const noexcept;
};
}
```

Behaviour, matching `Obstacles.tsx`:
- Bucket obstacles by subtype; unknown subtypes go to the primitive-hitbox path.
- One instanced draw per `(subtype, variant, material)`, exactly as the browser
  viewer did — that is what the per-material merge in Task 13 is for.
- **Per-variant failure isolation:** a broken variant is skipped and reported while
  its siblings load; a subtype with no usable variant falls entirely to the
  primitive path. `obstacleLoader.ts:114-118` records that a shared failure mode
  once dropped whole subtypes.
- Debug mode (`realistic == false`) forces the primitive-hitbox path for *every*
  obstacle (`Obstacles.tsx:65-72`).
- Instance transforms come from `place_obstacle`; do not recompute the composition
  here.

- [ ] **Step 1: Implement and wire in**

Load the manifest and every variant once in the constructor. Build batches in
`set_obstacles`. `Renderer::draw` calls `set_obstacles` only when the replay's
obstacle generation changes.

- [ ] **Step 2: Verify by screenshot**

Generate a fixture whose recording contains the 36 default obstacles:
```powershell
./out/build/dev/drone-sim --backend cpu --headless --drones 50 --duration 3 `
  --scenario none --record out/fixture-obstacles.jsonl --no-websocket
./out/build/dev/drone-view --replay out/fixture-obstacles.jsonl --frames 60 `
  --camera fixed:viewer-default --screenshot out/r1-obstacles.png
```
Read `out/r1-obstacles.png`. Confirm trees and houses appear, sit *on* the
terrain rather than floating or sunk, and that no house shows the floating
window-panel artefact that means the `Stairs` mesh was not filtered.

- [ ] **Step 3: Verify the debug path**

Run with `--realistic false` (add the flag if not already present) and confirm
every obstacle renders as a primitive hitbox.

- [ ] **Step 4: Commit**

```bash
git add src/render/obstacle_renderer.hpp src/render/obstacle_renderer.cpp \
        src/render/renderer.cpp CMakeLists.txt
git commit -m "feat(render): render obstacles from GLB variants

One instanced draw per (subtype, variant, material), transforms from the ported
placement math. Per-variant failure isolation so one broken file cannot drop a
whole subtype, and debug mode forces the primitive hitbox path."
```

---

### Task 18: R1 acceptance — side-by-side against the browser viewer

**Files:**
- Create: `scripts/r1_side_by_side.ps1`
- Modify: `docs/cpp-port-notes.md`

- [ ] **Step 1: Confirm the transform test is green**

Run: `ctest --preset dev -R obstacle-transform`
Expected: PASS. This is half the acceptance and must pass before the visual half
is worth doing.

- [ ] **Step 2: Write the comparison script**

Create `scripts/r1_side_by_side.ps1` that:
1. starts `drone-sim --backend cpu --headless --drones 50 --duration 120 --scenario none --websocket` in the background,
2. starts the retired viewer's Vite dev server in `C:/Users/gundo/Desktop/paralleldronewithoutgazebo/viewer` (`npm install` if `node_modules` is absent, then `npm run dev`),
3. renders `drone-view --replay <fixture> --camera fixed:viewer-default --frames 60 --screenshot out/r1-native.png`,
4. stops both background processes on exit, including on failure.

Use `--backend cpu`: 50 drones is below the crossover and the viewer tops out near
250 anyway. The obstacle set is the 36 stable defaults regardless of drone count.

- [ ] **Step 3: Capture the browser side**

Run the script, then open `http://localhost:5173` in Chrome, click **Connect
Live**, wait for the connected state, and capture `out/r1-browser.png` at the
default camera. `scripts/viewer_live_smoke.mjs` already automates the
connect-and-screenshot flow — reuse it rather than writing a new one.

- [ ] **Step 4: Compare and record honestly**

Read both PNGs and compare, per obstacle variant: ground contact, relative scale,
and yaw. All three tree variants and both house variants must match.

Append a `## Phase R1 checkpoint` section to `docs/cpp-port-notes.md` recording
the commands, which variants matched, and any that did not. **If a variant does
not match, record that it does not** and stop for a decision rather than adjusting
the manifest — those values are hand-tuned calibration and the manifest is the
source of truth, so a mismatch means the renderer is wrong, not the data.

- [ ] **Step 5: Commit**

```bash
git add scripts/r1_side_by_side.ps1 docs/cpp-port-notes.md
git commit -m "test(render): add R1 side-by-side acceptance against the viewer

Compares native obstacle placement to the browser viewer at an identical camera,
backing the unit test that pins all five variant transforms."
```

---

## Self-Review

**Spec coverage.** Every spec section maps to a task: architecture and the GL-free
split (2, 6); the file list (2-17); dependencies (2, 6, 13, 14); per-frame data
flow and the 20-byte instance (7); coordinates (2); obstacle placement (12);
variant file resolution (13); terrain values and the skirt (15); lighting and tone
mapping (15, 16); the sky scope cut (16); R0 drone appearance and status colors
(7); error handling (1, 3, 6, 11, 13, 15, 16, 17); the full test list (1-5, 11-14);
R0 acceptance (9); R1 acceptance (18); assets under LFS (10). The decisions table
maps to: port commits (already landed), assets (10), executable (6), JSONL decode
(1), acceptance (9, 18).

**Gaps found and closed.** Two spec items had no home on the first pass: the
`--realistic` debug toggle needed by `Terrain.tsx:66` and `Obstacles.tsx:65` is now
in `ViewOptions` (Task 6) and exercised in Tasks 15 and 17; and `status_color` had
to move to a GL-free header (`instance_data.hpp`) so it could be unit-tested at
all, which Task 7 now states explicitly.

**Deferred deliberately, and flagged rather than dropped:** the drone GLB body,
shader rotor spin, LOD, frustum culling and shadows are all R2 in the prompt, so
they are out of this plan even though Task 13 already loads the rotor groups the
R2 work will need. The drone-list, drone-detail and telemetry panels are R3
selection work; the HUD in Task 8 covers only what R0 accepts on.

**Type consistency.** `Stage`, `Profiler`, `Camera`/`CameraMode`, `FrameView`,
`ReplaySource`, `Instance`/`status_color`, `VariantOverride`/`ObstacleSizing`,
`ObstaclePlacement`, `LoadedModel`/`MaterialGroup`/`RotorGroup`, `Heightmap` are
each defined once and referenced with identical names and signatures downstream.
`ProtocolDecoder`'s three static methods are used as declared in Task 3.
`resolve_variant_path` returns `std::optional<std::filesystem::path>` in both its
definition and its test.

**One open item for the human, not a blocker:** Task 11 promotes picojson from a
test-only dependency to a `render_core` dependency for manifest parsing. It is
already vendored, pinned and header-only, and the hot protocol path remains
hand-rolled as decided — but the prompt says to ask before adding anything, so
confirm or reject before Task 11 lands.

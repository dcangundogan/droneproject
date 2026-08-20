#include "app/view_options.hpp"

#include <catch2/catch_test_macros.hpp>

#include <iterator>
#include <stdexcept>
#include <string>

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
    REQUIRE(options.vsync);
    REQUIRE_FALSE(options.loop);
}

TEST_CASE("view options accept both VSync modes", "[r0][cli]") {
    const char* on_argv[] = {"drone-view", "--vsync", "on"};
    REQUIRE(drone::parse_view_options(3, on_argv).vsync);

    const char* off_argv[] = {"drone-view", "--vsync", "off"};
    REQUIRE_FALSE(drone::parse_view_options(3, off_argv).vsync);
}

TEST_CASE("R2 shadow mode is configurable", "[r2][cli]") {
    const char* off_argv[] = {"drone-view", "--shadows", "off"};
    REQUIRE_FALSE(drone::parse_view_options(3, off_argv).shadows);
    const char* default_argv[] = {"drone-view"};
    REQUIRE(drone::parse_view_options(1, default_argv).shadows);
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
    const char* bad_vsync[] = {"drone-view", "--vsync", "adaptive"};
    try {
        static_cast<void>(drone::parse_view_options(3, bad_vsync));
        FAIL("invalid VSync value was accepted");
    } catch (const std::invalid_argument& error) {
        REQUIRE(std::string(error.what()) == "--vsync must be on or off");
    }
}

TEST_CASE("fixed camera mode is selectable by name", "[r0][cli]") {
    const char* argv[] = {"drone-view", "--camera", "fixed:viewer-default"};
    const auto options = drone::parse_view_options(3, argv);
    REQUIRE(options.camera == drone::render::CameraMode::fixed_viewer_default);
}

TEST_CASE("R3 live source options select backend and drone count", "[r3][cli]") {
    const char* argv[] = {
        "drone-view", "--live", "--backend", "gpu", "--drones", "10000"};
    const auto options = drone::parse_view_options(6, argv);
    REQUIRE(options.live);
    REQUIRE(options.backend == drone::ViewBackend::cuda);
    REQUIRE(options.drones == 10000);
}

TEST_CASE("live and replay sources are mutually exclusive", "[r3][cli]") {
    const char* argv[] = {"drone-view", "--live", "--replay", "state.jsonl"};
    REQUIRE_THROWS_AS(drone::parse_view_options(4, argv), std::invalid_argument);
}

TEST_CASE("R4 environment packs are selectable and scriptable", "[r4][cli]") {
    const char* argv[] = {
        "drone-view", "--environment", "meadow", "--switch-environment", "dusk",
        "--switch-frame", "45"};
    const auto options = drone::parse_view_options(
        static_cast<int>(std::size(argv)), argv);
    REQUIRE(options.environment == "meadow");
    REQUIRE(options.switch_environment == "dusk");
    REQUIRE(options.switch_frame == 45);
}

TEST_CASE("R7 MSAA levels parse and scripted defaults stay comparable", "[r7][cli]") {
    const char* explicit_argv[] = {"drone-view", "--msaa", "8"};
    const auto explicit_options = drone::parse_view_options(3, explicit_argv);
    REQUIRE(drone::effective_msaa_samples(explicit_options) == 8);

    const char* off_argv[] = {"drone-view", "--msaa", "off"};
    REQUIRE(drone::effective_msaa_samples(
        drone::parse_view_options(3, off_argv)) == 0);

    const char* scripted_argv[] = {"drone-view", "--frames", "10"};
    REQUIRE(drone::effective_msaa_samples(
        drone::parse_view_options(3, scripted_argv)) == 0);
    const char* interactive_argv[] = {"drone-view"};
    REQUIRE(drone::effective_msaa_samples(
        drone::parse_view_options(1, interactive_argv)) == 2);

    const char* bad_argv[] = {"drone-view", "--msaa", "3"};
    REQUIRE_THROWS_AS(
        drone::parse_view_options(3, bad_argv), std::invalid_argument);
}

TEST_CASE("R7 scripted drone selection parses", "[r7][cli]") {
    const char* argv[] = {"drone-view", "--select-drone", "17"};
    const auto options = drone::parse_view_options(3, argv);
    REQUIRE(options.selected_drone == 17);
}

TEST_CASE("R11 quality presets are scriptable and preserve explicit AA",
          "[r11][cli]") {
    const char* high_argv[] = {"drone-view", "--quality", "high"};
    const auto high = drone::parse_view_options(3, high_argv);
    REQUIRE(high.quality == drone::render::QualityPreset::high);
    REQUIRE(drone::effective_msaa_samples(high) == 4);

    const char* override_argv[] = {
        "drone-view", "--quality", "ultra", "--msaa", "2"};
    REQUIRE(drone::effective_msaa_samples(
        drone::parse_view_options(5, override_argv)) == 2);

    const char* bad_argv[] = {"drone-view", "--quality", "cinematic"};
    REQUIRE_THROWS_AS(
        drone::parse_view_options(3, bad_argv), std::invalid_argument);
}

TEST_CASE("R8 GCS visibility is scriptable", "[r8][cli]") {
    const char* on_argv[] = {"drone-view", "--gcs", "on"};
    REQUIRE(drone::parse_view_options(3, on_argv).gcs);
    const char* off_argv[] = {"drone-view", "--gcs", "off"};
    REQUIRE_FALSE(drone::parse_view_options(3, off_argv).gcs);
}

TEST_CASE("R8 scripted command validation is explicit", "[r8][cli]") {
    const char* hold_argv[] = {"drone-view", "--gcs-command", "hold"};
    REQUIRE(drone::parse_view_options(3, hold_argv).gcs_command == "hold");
    const char* bad_argv[] = {"drone-view", "--gcs-command", "teleport"};
    REQUIRE_THROWS_AS(
        drone::parse_view_options(3, bad_argv), std::invalid_argument);
}

TEST_CASE("R9 tactical map section is scriptable", "[r9][cli]") {
    const char* argv[] = {"drone-view", "--gcs", "on", "--gcs-section", "mission"};
    const auto options = drone::parse_view_options(5, argv);
    REQUIRE(options.gcs);
    REQUIRE(options.gcs_section == 3);
    const char* bad[] = {"drone-view", "--gcs-section", "radar"};
    REQUIRE_THROWS_AS(drone::parse_view_options(3, bad), std::invalid_argument);
}

TEST_CASE("R10 command sidecars require a live source", "[r10][cli]") {
    const char* argv[] = {
        "drone-view", "--live", "--command-record", "commands.jsonl",
        "--command-replay", "input.commands.jsonl", "--gcs-section", "telemetry"};
    const auto options = drone::parse_view_options(
        static_cast<int>(std::size(argv)), argv);
    REQUIRE(options.command_recording->filename() == "commands.jsonl");
    REQUIRE(options.command_playback->filename() == "input.commands.jsonl");
    REQUIRE(options.gcs_section == 4);

    const char* invalid[] = {
        "drone-view", "--command-record", "commands.jsonl"};
    REQUIRE_THROWS_AS(
        drone::parse_view_options(3, invalid), std::invalid_argument);
}

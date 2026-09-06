#include "render/gcs_feedback.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cstddef>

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

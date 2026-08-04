#include "net/protocol.hpp"

#include <picojson.h>
#include <catch2/catch_test_macros.hpp>

namespace {
picojson::object parse_object(const std::string& json) {
    picojson::value value;
    const auto error = picojson::parse(value, json);
    REQUIRE(error.empty());
    REQUIRE(value.is<picojson::object>());
    return value.get<picojson::object>();
}
}

TEST_CASE("meta envelope is protocol version one", "[phase6][protocol]") {
    drone::net::ProtocolEncoder encoder(3);
    const auto object = parse_object(encoder.meta({123.5, "showcase", 0.004, 3}));
    REQUIRE(object.at("type").get<std::string>() == "meta");
    REQUIRE(object.at("protocol_version").get<double>() == 1.0);
    REQUIRE(object.at("scenario").get<std::string>() == "showcase");
    REQUIRE(object.at("sim_dt").get<double>() == 0.004);
    REQUIRE(object.at("n").get<double>() == 3.0);
}

TEST_CASE("state envelope matches the viewer schema", "[phase6][protocol]") {
    drone::SwarmState state;
    state.resize(2);
    state.x[0] = 1.0F; state.y[0] = 2.0F; state.z[0] = 3.0F;
    state.armed[0] = 1; state.crashed[1] = 1;
    state.battery[0] = 99.0F; state.health[0] = 98.0F;
    drone::net::ProtocolEncoder encoder(2);
    const auto object = parse_object(encoder.state(2.5, state));
    REQUIRE(object.at("type").get<std::string>() == "state");
    REQUIRE(object.at("n").get<double>() == 2.0);
    for (const auto* field : {"pos", "vel", "ori", "armed", "crashed",
                              "battery", "health", "targets"}) {
        REQUIRE(object.contains(field));
        REQUIRE(object.at(field).get<picojson::array>().size() == 2);
    }
    REQUIRE(object.at("pos").get<picojson::array>()[0].get<picojson::array>().size() == 3);
    REQUIRE(object.at("armed").get<picojson::array>()[0].get<bool>());
}

TEST_CASE("obstacles retain stable viewer metadata", "[phase6][protocol]") {
    auto tree = drone::Obstacle::cylinder({0.0F, 0.0F, 3.0F}, 1.5F, 6.0F);
    tree.stable_id = "obs-42"; tree.subtype = "tree"; tree.variant = 2;
    drone::net::ProtocolEncoder encoder;
    const auto object = parse_object(encoder.obstacles(10.0, std::span(&tree, 1)));
    const auto obstacle = object.at("obstacles").get<picojson::array>()[0].get<picojson::object>();
    REQUIRE(obstacle.at("id").get<std::string>() == "obs-42");
    REQUIRE(obstacle.at("type").get<std::string>() == "cylinder");
    REQUIRE(obstacle.at("height").get<double>() == 6.0);
    REQUIRE(obstacle.at("subtype").get<std::string>() == "tree");
    REQUIRE(obstacle.at("variant").get<double>() == 2.0);
}

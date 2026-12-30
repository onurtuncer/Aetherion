// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include "ActuatorMap.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <limits>
#include <stdexcept>

using namespace Aetherion::Px4Bridge;
using Catch::Matchers::ContainsSubstring;

namespace {
    double trim(const std::string& port) { return port == "el" ? -2.5 : 0.0; }
    ActuatorEntry elevator() { return { 2, "el", -25.0, 0.0, true, -25.0, 25.0 }; }
} // namespace

TEST_CASE("Actuator map: neutral means trim, positive pitches up", "[px4][actuator]")
{
    const ActuatorMap map({ elevator(), { 4, "power", 100.0, 0.0, false, 0.0, 100.0 } }, trim);
    Controls u{};
    CHECK(map.apply(u).at("el") == -2.5);
    CHECK(map.apply(u).at("power") == 0.0);
    u[1] = 0.5; // nose up is a negative F-16 elevator deflection
    u[3] = 0.25;
    CHECK(map.apply(u).at("el") == -15.0);
    CHECK(map.apply(u).at("power") == 25.0);
    u[1] = 1.0;
    CHECK(map.apply(u).at("el") == -25.0); // limited: -27.5 without

    u[1] = std::numeric_limits<double>::quiet_NaN();
    REQUIRE_THROWS_WITH(map.apply(u), ContainsSubstring("output 2"));
    u[1] = 0.0;
    u[9] = std::numeric_limits<double>::quiet_NaN(); // not mapped
    CHECK_NOTHROW(map.apply(u));
}

TEST_CASE("Actuator map: mistakes in a profile are refused", "[px4][actuator]")
{
    auto e = elevator();
    e.channel = 0;
    REQUIRE_THROWS_AS(ActuatorMap({ e }, trim), std::invalid_argument);
    e.channel = 17;
    REQUIRE_THROWS_AS(ActuatorMap({ e }, trim), std::invalid_argument);
    e = elevator();
    e.min = 0.0;
    REQUIRE_THROWS_WITH(ActuatorMap({ e }, trim), ContainsSubstring("trim value"));
    e.max = -1.0;
    REQUIRE_THROWS_WITH(ActuatorMap({ e }, trim), ContainsSubstring("min must be below max"));
    REQUIRE_THROWS_WITH(ActuatorMap({ elevator(), elevator() }, trim), ContainsSubstring("mapped twice"));
}

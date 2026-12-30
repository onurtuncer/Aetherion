// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include "Profile.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <nlohmann/json.hpp>

#include <fstream>

using namespace Aetherion::Px4Bridge;
using Catch::Matchers::ContainsSubstring;

namespace {
    nlohmann::json f16()
    {
        std::ifstream in(PX4_BRIDGE_F16_PROFILE);
        return nlohmann::json::parse(in);
    }
} // namespace

TEST_CASE("Profile: the F-16 profile says what the contract page says", "[px4][profile]")
{
    const Profile p = loadProfile(PX4_BRIDGE_F16_PROFILE);
    CHECK(p.px4Airframe == 22016);
    CHECK(p.step_usec == 4000);
    REQUIRE(p.actuators.size() == 4);
    CHECK((p.actuators[0].port == "ctrl.ail_deg" && p.actuators[0].scale == -21.5 && p.actuators[0].fromTrim));
    CHECK((p.actuators[1].port == "ctrl.el_deg" && p.actuators[1].scale == -25.0));
    CHECK((p.actuators[2].port == "ctrl.rdr_deg" && p.actuators[2].scale == -30.0));
    CHECK((p.actuators[3].port == "ctrl.pwr_pct" && p.actuators[3].scale == 100.0 && !p.actuators[3].fromTrim));
    CHECK(p.hold.inputs.at("fb.alt_m") == "plant:out.alt_m");
}

TEST_CASE("Profile: a scenario adds its parameters", "[px4][profile]")
{
    Profile p = loadProfile(PX4_BRIDGE_F16_PROFILE);
    applyScenario(p, "calm");
    CHECK(p.plant.parameters.empty());
    applyScenario(p, "1e-3");
    CHECK(std::get<double>(p.plant.parameters.at("turb.sigma_w_mps")) == 2.9);
    REQUIRE_THROWS_WITH(applyScenario(p, "light"), ContainsSubstring("'light'"));
}

TEST_CASE("Profile: mistakes are named", "[px4][profile]")
{
    auto j = f16();
    const auto refused = [&](const std::string& why) {
        REQUIRE_THROWS_WITH(parseProfile(j.dump()), ContainsSubstring(why));
    };
    SECTION("unknown key")
    {
        j["plant"]["min_verison"] = "0.1.0";
        refused("plant.min_verison");
    }
    SECTION("missing truth")
    {
        j["truth"].erase("altitude_m");
        refused("truth.altitude_m");
    }
    SECTION("wrong type")
    {
        j["actuators"][1]["scale"] = "large";
        refused("actuators[1].scale");
    }
    SECTION("unknown channel")
    {
        j["sensors"]["channels"]["lidar"] = "ideal";
        refused("lidar");
    }
    SECTION("channel from an FMU without a decoder")
    {
        j["sensors"]["channels"]["imu"] = "fmu";
        refused("sensors.decoder");
    }
    SECTION("another schema")
    {
        j["schema"] = 2;
        refused("schema 2");
    }
}

TEST_CASE("Profile: version floors", "[px4][profile]")
{
    CHECK(versionAtLeast("0.24.1", "0.24.0"));
    CHECK(versionAtLeast("v0.24.0", "0.24.0"));
    CHECK(versionAtLeast("0.100.0", "0.24.9"));
    CHECK_FALSE(versionAtLeast("0.23.9", "0.24.0"));
    REQUIRE_THROWS(versionAtLeast("0.24", "0.24.0"));
}

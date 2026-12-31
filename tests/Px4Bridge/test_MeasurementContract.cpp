// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// The contract's rules: missing port, partial channel, wrong version, repeated
// and skipped counts.

#include "MeasurementContract.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <nlohmann/json.hpp>

#include <fstream>
#include <string>

using namespace Aetherion::Px4Bridge;
using Catch::Matchers::ContainsSubstring;

namespace {

    /// Every port of the given channels, with recognisable values.
    MeasurementPorts::Source source(const std::vector<std::string>& channels, int version = 1)
    {
        MeasurementPorts::Source s;
        for (const auto& p : contractPorts())
            for (const auto& c : channels)
                if (c == p.channel) s.ports[p.name] = p.type;
        s.integer = [version](const std::string& name) { return name == "meas_contract_version" ? version : 7; };
        s.real = [](const std::string&) { return 0.5; };
        return s;
    }

    Measurements counts(int imu, int baro)
    {
        Measurements m;
        m.imu = ImuSample{ imu, 0.0, {}, {} };
        m.baro = BaroSample{ baro, 0.0, 0.0, 0.0 };
        return m;
    }

} // namespace

TEST_CASE("Measurement contract: the code has the ports of the interface file", "[px4][contract]")
{
    std::ifstream in(PX4_BRIDGE_CONTRACT_FILE);
    const auto file = nlohmann::json::parse(in);
    CHECK(file["version"] == kContractVersion);
    const auto& ports = contractPorts();
    REQUIRE(file["ports"].size() == ports.size());
    for (std::size_t i = 0; i < ports.size(); ++i) {
        CHECK(file["ports"][i]["channel"] == ports[i].channel);
        CHECK(file["ports"][i]["name"] == ports[i].name);
        CHECK(file["ports"][i]["unit"] == ports[i].unit);
        CHECK((file["ports"][i]["type"] == "Integer") == (ports[i].type == PortType::Integer));
    }
}

TEST_CASE("Measurement contract: channels are complete or absent", "[px4][contract]")
{
    const MeasurementPorts all(source({ "contract", "imu", "baro", "gnss", "mag", "diffp" }));
    const auto m = all.read();
    CHECK((m.imu && m.baro && m.gnss && m.mag && m.diffp));
    CHECK(m.gnss->fixType == 7);

    const MeasurementPorts some(source({ "contract", "imu" }));
    CHECK(some.has("imu"));
    CHECK_FALSE(some.has("gnss"));
    CHECK_FALSE(some.read().gnss);

    auto partial = source({ "contract", "imu", "gnss" });
    partial.ports.erase("gnss_alt_m");
    REQUIRE_THROWS_WITH(MeasurementPorts(partial), ContainsSubstring("'gnss'") && ContainsSubstring("gnss_alt_m"));

    auto wrongType = source({ "contract", "imu" });
    wrongType.ports["imu_count"] = PortType::Real;
    REQUIRE_THROWS_WITH(MeasurementPorts(wrongType), ContainsSubstring("imu_count"));

    REQUIRE_THROWS_WITH(MeasurementPorts(source({ "contract", "imu" }, 2)), ContainsSubstring("contract 2"));
    REQUIRE_THROWS_WITH(MeasurementPorts(source({ "imu" })), ContainsSubstring("meas_contract_version"));
}

TEST_CASE("Measurement contract: counts say what is new", "[px4][contract]")
{
    SampleTracker t(counts(10, 4)); // a decoder may have counted before the run
    auto fresh = t.update(counts(11, 4));
    CHECK((fresh.imu && !fresh.baro && !fresh.gnss));
    fresh = t.update(counts(12, 5));
    CHECK(fresh.baro);
    CHECK(t.missed().empty());
    fresh = t.update(counts(13, 8)); // two never seen: the last one is sent
    CHECK(fresh.baro);
    CHECK(t.missed().at("baro") == 2);

    SECTION("a repeated IMU sample") { REQUIRE_THROWS_AS(t.update(counts(13, 8)), ContractError); }
    SECTION("a skipped IMU sample") { REQUIRE_THROWS_WITH(t.update(counts(15, 8)), ContainsSubstring("from 13 to 15")); }
    SECTION("a count that falls") { REQUIRE_THROWS_WITH(t.update(counts(14, 7)), ContainsSubstring("'baro'")); }
    SECTION("a channel that disappears")
    {
        auto m = counts(14, 8);
        m.baro.reset();
        REQUIRE_THROWS_AS(t.update(m), ContractError);
    }
    SECTION("no IMU at all")
    {
        Measurements none;
        REQUIRE_THROWS_AS(SampleTracker(none), ContractError);
    }
}

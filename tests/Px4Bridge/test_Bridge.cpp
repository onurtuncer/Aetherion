// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// Whole runs with the real F-16 FMUs against the scripted peer.

#include "Bridge.h"
#include "FakePx4.h"
#include "TcpLink.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <nlohmann/json.hpp>

#include <array>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <thread>

#ifndef _WIN32
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

using namespace Px4BridgeTest;
using namespace std::chrono_literals;
using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;

namespace {

    Profile f16(const std::string& scenario = "calm")
    {
        Profile p = loadProfile(PX4_BRIDGE_F16_PROFILE);
        applyScenario(p, scenario);
        return p;
    }

    /// Disarmed always, or armed from step `arm` with small steady outputs.
    FakePx4::Script script(long arm = 0, long disarm = 0)
    {
        return [=](long n, const mavlink_hil_sensor_t& s) {
            const bool armed = arm > 0 && n >= arm && (disarm == 0 || n < disarm);
            return n < 3 ? Bytes{} : controlsBytes(s.time_usec, armed, { 0.01F, -0.02F, 0.0F, 0.14F });
        };
    }

    std::string fly(const Profile& p, FakePx4& px4, long steps, std::string* status = nullptr)
    {
        Vehicle vehicle(p, PX4_BRIDGE_FMU_DIR);
        std::ostringstream log, text;
        RunOptions o;
        o.steps = steps;
        o.realTime = false;
        o.replyTimeout = 1000ms;
        o.log = &log;
        o.status = &text;
        run(vehicle, px4, o);
        if (status) *status = text.str();
        return log.str();
    }

} // namespace

TEST_CASE("Bridge: HOLD is the direct co-simulation, bit for bit", "[px4][bridge]")
{
    const auto p = f16("1e-3");
    constexpr long kSteps = 250;

    // F16Plant and F16Autopilot stepped by hand, as any FMI master would.
    Fmu plant(p.plant, PX4_BRIDGE_FMU_DIR), pilot(p.hold, PX4_BRIDGE_FMU_DIR);
    std::vector<std::array<double, 4>> direct;
    for (long k = 1; k <= kSteps; ++k) {
        const double t0 = static_cast<double>((k - 1) * 4000) / 1e6;
        for (const auto& [in, source] : p.hold.inputs) pilot.setReal(in, plant.real(source.from.substr(source.from.find(':') + 1)));
        pilot.step(t0, 0.004);
        for (const char* c : { "ctrl.el_deg", "ctrl.ail_deg", "ctrl.rdr_deg", "ctrl.pwr_pct" }) plant.setReal(c, pilot.real(c));
        plant.step(t0, 0.004);
        direct.push_back({ plant.real("out.alt_m"), plant.real("out.roll_rad"), plant.real("out.vt_m_s"),
            plant.real("out.specificForce_z_m_s2") });
    }

    FakePx4 px4(script());
    Vehicle vehicle(p, PX4_BRIDGE_FMU_DIR);
    RunOptions o;
    o.steps = kSteps;
    o.realTime = false;
    long differences = 0;
    o.onStep = [&](long k, const Vehicle::State& s, Mode mode) {
        const auto& d = direct[static_cast<std::size_t>(k - 1)];
        differences += mode != Mode::Hold || s.truth.altitude_m != d[0] || s.truth.roll_rad != d[1] ||
                       s.truth.trueAirspeed_m_s != d[2] || s.truth.specificForce_m_s2[2] != d[3];
    };
    const auto summary = run(vehicle, px4, o);
    CHECK(differences == 0);
    CHECK(summary.steps == kSteps);
    CHECK(summary.stepsFlownByPx4 == 0);
    CHECK(px4.sensors.size() == static_cast<std::size_t>(kSteps));
    CHECK(px4.sensors.back().time_usec == 1'000'000);
    CHECK(px4.fixes.size() == 10);
}

TEST_CASE("Bridge: every value in the log is under its own name", "[px4][bridge]")
{
    const Profile p = f16();
    Vehicle vehicle(p, PX4_BRIDGE_FMU_DIR);
    std::ostringstream log;
    writeLogHeader(log, p, "calm", vehicle);
    std::string names;
    std::istringstream header(log.str());
    while (std::getline(header, names) && names.starts_with('#')) {
    }

    std::string expected;
    for (const auto& [port, value] : vehicle.step(1, nullptr).inputs) expected += "," + port;
    CHECK(names.ends_with("yaw_rad" + expected));
}

TEST_CASE("Bridge: arming hands over one step later, disarming hands back", "[px4][bridge]")
{
    FakePx4 px4(script(20, 60));
    std::string status;
    const auto log = fly(f16(), px4, 80, &status);
    CHECK_THAT(status, ContainsSubstring("t = 0.080 s: PX4 flies") && ContainsSubstring("t = 0.240 s: HOLD flies"));

    // Step 20 brings the armed reply, so step 21 is the first that PX4 flies.
    std::istringstream rows(log);
    std::vector<std::string> modes;
    std::string line, trimRow;
    while (std::getline(rows, line)) {
        if (line.empty() || line[0] == '#' || line[0] == 't') continue;
        const auto a = line.find(','), b = line.find(',', a + 1);
        modes.push_back(line.substr(a + 1, b - a - 1));
        if (modes.size() == 21) CHECK_THAT(line, ContainsSubstring(",14.0") || ContainsSubstring(",14") || ContainsSubstring(",13.99"));
    }
    REQUIRE(modes.size() == 80);
    CHECK(modes[19] == "HOLD");
    CHECK(modes[20] == "PX4");
    CHECK(modes[59] == "PX4");
    CHECK(modes[60] == "HOLD");
}

TEST_CASE("Bridge: the same controls give the same run, bit for bit", "[px4][bridge]")
{
    FakePx4 a(script(10)), b(script(10));
    const auto p = f16("1e-3");
    const auto first = fly(p, a, 150);
    CHECK(first == fly(p, b, 150));
    auto other = p;
    other.plant.parameters["turb.seed"] = 2.0;
    FakePx4 c(script(10));
    CHECK(first != fly(other, c, 150));
}

TEST_CASE("Bridge: what goes wrong ends the run", "[px4][bridge]")
{
    SECTION("PX4 disconnects")
    {
        FakePx4* self = nullptr;
        FakePx4 px4([&](long n, const mavlink_hil_sensor_t& s) {
            self->gone = n == 10;
            return controlsBytes(s.time_usec, false);
        });
        self = &px4;
        REQUIRE_THROWS_AS(fly(f16(), px4, 20), LinkError);
    }
    SECTION("PX4 stops answering")
    {
        FakePx4 px4([](long n, const mavlink_hil_sensor_t& s) { return n > 9 ? Bytes{} : controlsBytes(s.time_usec, false); });
        REQUIRE_THROWS_AS(fly(f16(), px4, 20), LockstepError);
    }
    SECTION("the FMU is too old")
    {
        auto p = f16();
        p.plant.minVersion = "99.0.0";
        REQUIRE_THROWS_WITH(Vehicle(p, PX4_BRIDGE_FMU_DIR), ContainsSubstring("needs at least 99.0.0"));
    }
    SECTION("a port is missing")
    {
        auto p = f16();
        p.truth["altitude_m"] = "out.altitude";
        REQUIRE_THROWS_WITH(Vehicle(p, PX4_BRIDGE_FMU_DIR), ContainsSubstring("out.altitude"));
    }
    SECTION("a parameter is misspelt")
    {
        auto p = f16();
        p.plant.parameters["turb.sigma_u"] = 1.0;
        REQUIRE_THROWS_WITH(Vehicle(p, PX4_BRIDGE_FMU_DIR), ContainsSubstring("turb.sigma_u"));
    }
}

TEST_CASE("Bridge: measurements from a decoder FMU, with the other channels ideal", "[px4][bridge][decoder]")
{
    auto p = f16();
    p.sensors.push_back({ "decoder", "TestDecoder/TestDecoder.fmu", "", {},
        { { "truth.f_x", "plant:out.specificForce_x_m_s2" }, { "truth.f_y", "plant:out.specificForce_y_m_s2" },
            { "truth.f_z", "plant:out.specificForce_z_m_s2" }, { "truth.p", "plant:out.p_rad_s" },
            { "truth.q", "plant:out.q_rad_s" }, { "truth.r", "plant:out.r_rad_s" }, { "truth.pressure", "plant:out.P_Pa" },
            { "truth.temperature_K", "plant:out.T_K" } } });
    p.decoder = "decoder";
    p.channels["imu"] = p.channels["baro"] = "fmu";
    FakePx4 px4(script());

    SECTION("truth at t reaches PX4 in the message stamped t")
    {
        Vehicle vehicle(p, PX4_BRIDGE_FMU_DIR);
        RunOptions o;
        o.steps = 30;
        o.realTime = false;
        long wrong = 0;
        o.onStep = [&](long k, const Vehicle::State& s, Mode) {
            wrong += s.measurements.imu->specificForce_m_s2 != s.truth.specificForce_m_s2;
            wrong += s.fresh.baro != (k % 5 == 0);
        };
        run(vehicle, px4, o);
        CHECK(wrong == 0);
        CHECK(px4.fixes.size() == 1); // ideal
    }
    SECTION("a slow FMU measures at the start of its interval; conversions and initial inputs")
    {
        // A second test double, stepped every 10th step: its IMU outputs are its inputs at that moment.
        FmuSpec slow = p.sensors[0];
        slow.name = "slow";
        slow.every = 10;
        slow.inputs = { { "truth.f_x", "plant:out.lat_deg" }, { "truth.f_y", { "plant:out.T_K", 2.0, -273.15 } } };
        slow.initialInputs = { { "truth.f_z", "plant:out.lat_deg" } };
        p.sensors.insert(p.sensors.begin(), slow);
        // The decoder sees the slow one's outputs, held between its steps.
        p.sensors[1].inputs["truth.f_x"] = "slow:imu_f_x_m_s2";
        p.sensors[1].inputs["truth.f_y"] = "slow:imu_f_y_m_s2";
        p.sensors[1].inputs["truth.f_z"] = "slow:imu_f_z_m_s2";
        Vehicle vehicle(p, PX4_BRIDGE_FMU_DIR);
        const double lat0 = vehicle.plant().real("out.lat_deg");
        double lat = lat0, held = 0.0, temperature = vehicle.plant().real("out.T_K"), heldTemperature = 0.0;
        for (long k = 1; k <= 25; ++k) {
            if ((k - 1) % 10 == 0) {
                held = lat; // before the plant moves on
                heldTemperature = 2.0 * temperature - 273.15;
            }
            const auto f = vehicle.step(k, nullptr).measurements.imu->specificForce_m_s2;
            CAPTURE(k);
            CHECK(f[0] == held);
            CHECK(f[1] == heldTemperature);
            CHECK(f[2] == lat0);
            lat = vehicle.plant().real("out.lat_deg");
            temperature = vehicle.plant().real("out.T_K");
        }
        CHECK(held != lat0);
    }
    SECTION("the magnetic field is a source of its own")
    {
        p.sensors[0].inputs["truth.f_x"] = "field:x_ut";
        p.sensors[0].inputs["truth.f_y"] = "field:y_ut";
        p.sensors[0].inputs["truth.f_z"] = { "field:z_ut", 1000.0 };
        Vehicle vehicle(p, PX4_BRIDGE_FMU_DIR);
        for (long k = 1; k <= 5; ++k) {
            const auto& s = vehicle.step(k, nullptr);
            const auto field = magneticField_body_uT(s.truth, p.date);
            const auto f = s.measurements.imu->specificForce_m_s2;
            CHECK((f[0] == field[0] && f[1] == field[1] && f[2] == 1000.0 * field[2]));
        }
        p.sensors[0].inputs["truth.f_x"] = "field:north_ut";
        REQUIRE_THROWS_WITH(Vehicle(p, PX4_BRIDGE_FMU_DIR), ContainsSubstring("field:north_ut"));
    }
    SECTION("a slow FMU can only read the plant")
    {
        FmuSpec slow = p.sensors[0];
        slow.name = "slow";
        slow.every = 10;
        slow.inputs["truth.p"] = "decoder:imu_p_rad_s";
        p.sensors.push_back(slow);
        REQUIRE_THROWS_WITH(Vehicle(p, PX4_BRIDGE_FMU_DIR), ContainsSubstring("decoder:imu_p_rad_s"));
    }
    SECTION("a skipped IMU sample")
    {
        p.sensors[0].parameters["skip_imu_at_step"] = 12.0;
        REQUIRE_THROWS_WITH(fly(p, px4, 30), ContainsSubstring("from 11 to 13"));
    }
    SECTION("a repeated IMU sample")
    {
        p.sensors[0].parameters["repeat_imu_at_step"] = 12.0;
        REQUIRE_THROWS_WITH(fly(p, px4, 30), ContainsSubstring("from 11 to 11"));
    }
    SECTION("another contract version")
    {
        p.sensors[0].parameters["version"] = 2.0;
        REQUIRE_THROWS_WITH(Vehicle(p, PX4_BRIDGE_FMU_DIR), ContainsSubstring("contract 2"));
    }
    SECTION("a channel the decoder does not have")
    {
        p.channels["gnss"] = "fmu";
        REQUIRE_THROWS_WITH(Vehicle(p, PX4_BRIDGE_FMU_DIR), ContainsSubstring("'gnss'"));
    }
    SECTION("a connection to an FMU that comes later")
    {
        p.sensors[0].inputs["truth.p"] = "elsewhere:out.p_rad_s";
        REQUIRE_THROWS_WITH(Vehicle(p, PX4_BRIDGE_FMU_DIR), ContainsSubstring("elsewhere"));
    }
}

#ifndef _WIN32
TEST_CASE("Bridge: a run over TCP", "[px4][bridge][tcp]")
{
    TcpServer server("127.0.0.1", 0);
    std::thread client([port = server.port()] {
        const int s = ::socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in to{};
        to.sin_family = AF_INET;
        to.sin_port = htons(port);
        inet_pton(AF_INET, "127.0.0.1", &to.sin_addr);
        if (::connect(s, reinterpret_cast<const sockaddr*>(&to), sizeof to) == 0) {
            FakePx4 px4(script(10));
            std::array<std::uint8_t, 512> buffer{};
            for (ssize_t n = 0; (n = ::recv(s, buffer.data(), buffer.size(), 0)) > 0;) {
                px4.send(std::span(buffer.data(), static_cast<std::size_t>(n)));
                const Bytes reply = px4.receive(0ms);
                if (!reply.empty() && ::send(s, reply.data(), reply.size(), MSG_NOSIGNAL) < 0) break;
            }
        }
        ::close(s);
    });
    RunSummary summary;
    {
        const auto link = server.accept(5000ms);
        Vehicle vehicle(f16(), PX4_BRIDGE_FMU_DIR);
        RunOptions o;
        o.steps = 100;
        o.realTime = false;
        summary = run(vehicle, *link, o);
    }
    client.join();
    CHECK(summary.steps == 100);
    CHECK(summary.stepsFlownByPx4 > 80);
    CHECK(summary.corruptMessages == 0);
}
#endif

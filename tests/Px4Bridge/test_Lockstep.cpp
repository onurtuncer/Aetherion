// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// Lockstep against the scripted peer: start without replies, late replies,
// arming, disarming, disconnection and timeout; and the same over TCP.

#include "FakePx4.h"
#include "TcpLink.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <thread>

using namespace Px4BridgeTest;
using namespace std::chrono_literals;
using Catch::Matchers::ContainsSubstring;

namespace {

    Bytes sensorBytes(std::uint64_t t)
    {
        mavlink_hil_sensor_t s{};
        s.time_usec = t;
        s.fields_updated = 0x3F;
        mavlink_message_t m{};
        mavlink_msg_hil_sensor_encode(kSystemId, kComponentId, &m, &s);
        Bytes out;
        appendMessage(out, m);
        return out;
    }

    void append(Bytes& to, const Bytes& what) { to.insert(to.end(), what.begin(), what.end()); }

} // namespace

TEST_CASE("Step clock: exact after a million steps", "[px4][lockstep]")
{
    const StepClock clock(4000);
    CHECK(clock.time_usec(1'000'000) == 4'000'000'000ULL);
    CHECK(clock.seconds(1'000'000) == 4000.0);
    CHECK(clock.time_usec(1'000'001) - clock.time_usec(1'000'000) == 4000);
    CHECK(clock.period_s() == 0.004);
    REQUIRE_THROWS(StepClock(0));
}

TEST_CASE("Lockstep: no waiting until PX4 answers, then every step waits", "[px4][lockstep]")
{
    FakePx4 px4([](long n, const mavlink_hil_sensor_t& s) { return n < 4 ? Bytes{} : controlsBytes(s.time_usec, false); });
    Lockstep lockstep(px4, 20ms);
    for (std::uint64_t t = 4000; t <= 12000; t += 4000) {
        CHECK_FALSE(lockstep.exchange(t, sensorBytes(t)));
        CHECK_FALSE(lockstep.locked());
    }
    const auto reply = lockstep.exchange(16000, sensorBytes(16000));
    REQUIRE(reply);
    CHECK(reply->time_usec == 16000);
    CHECK_FALSE(reply->armed);
    CHECK(lockstep.locked());
}

TEST_CASE("Lockstep: a silent PX4 ends the run", "[px4][lockstep]")
{
    FakePx4 px4([](long n, const mavlink_hil_sensor_t& s) { return n > 1 ? Bytes{} : controlsBytes(s.time_usec, false); });
    Lockstep lockstep(px4, 20ms);
    REQUIRE(lockstep.exchange(4000, sensorBytes(4000)));
    REQUIRE_THROWS_AS(lockstep.exchange(8000, sensorBytes(8000)), LockstepError);
}

TEST_CASE("Lockstep: a reply belongs to one step", "[px4][lockstep]")
{
    // Answers step 2 twice; the second copy arrives with step 3.
    FakePx4 px4([](long n, const mavlink_hil_sensor_t& s) {
        Bytes out;
        if (n == 3) append(out, controlsBytes(s.time_usec - 4000, true, { 0.9F }));
        append(out, controlsBytes(s.time_usec, true, { static_cast<float>(n) * 0.125F }));
        return out;
    });
    Lockstep lockstep(px4, 20ms);
    CHECK(lockstep.exchange(4000, sensorBytes(4000))->controls[0] == 0.125);
    CHECK(lockstep.exchange(8000, sensorBytes(8000))->controls[0] == 0.25);
    CHECK(lockstep.exchange(12000, sensorBytes(12000))->controls[0] == 0.375);
    CHECK(lockstep.staleReplies() == 1);

    SECTION("an answer for the future is an error")
    {
        FakePx4 ahead([](long, const mavlink_hil_sensor_t& s) { return controlsBytes(s.time_usec + 4000, false); });
        Lockstep l(ahead, 20ms);
        REQUIRE_THROWS_WITH(l.exchange(4000, sensorBytes(4000)), ContainsSubstring("answered for"));
    }
    SECTION("the first answer may be late, and then the bridge waits for the current one")
    {
        FakePx4 late([](long n, const mavlink_hil_sensor_t& s) {
            return n == 2 ? controlsBytes(s.time_usec - 4000, false) : Bytes{};
        });
        Lockstep l(late, 20ms);
        CHECK_FALSE(l.exchange(4000, sensorBytes(4000)));
        REQUIRE_THROWS_AS(l.exchange(8000, sensorBytes(8000)), LockstepError);
        CHECK(l.locked());
    }
}

TEST_CASE("Lockstep: other messages and damaged bytes are passed over", "[px4][lockstep]")
{
    FakePx4 px4([](long n, const mavlink_hil_sensor_t& s) {
        mavlink_message_t m{};
        mavlink_msg_heartbeat_pack(1, 1, &m, 1, 12, 0, 0, 0);
        Bytes out;
        appendMessage(out, m);
        Bytes damaged = controlsBytes(s.time_usec, true, { 1.0F });
        damaged[30] ^= 0xFF;
        if (n == 1) append(out, damaged);
        append(out, controlsBytes(s.time_usec, false));
        return out;
    });
    Lockstep lockstep(px4, 20ms);
    const auto reply = lockstep.exchange(4000, sensorBytes(4000));
    REQUIRE(reply);
    CHECK_FALSE(reply->armed);
    CHECK(lockstep.corruptMessages() == 1);
}

TEST_CASE("Mode switch: arming hands over, disarming hands back", "[px4][lockstep]")
{
    ModeSwitch m;
    CHECK(m.mode() == Mode::Hold);
    CHECK_FALSE(m.update(std::nullopt));
    CHECK_FALSE(m.update(ControlsMessage{ 1, {}, false }));
    CHECK(m.update(ControlsMessage{ 2, {}, true }) == Mode::Px4);
    CHECK_FALSE(m.update(ControlsMessage{ 3, {}, true }));
    CHECK(m.update(ControlsMessage{ 4, {}, false }) == Mode::Hold);
}

TEST_CASE("TCP link: a client on loopback", "[px4][lockstep][tcp]")
{
    TcpServer server("127.0.0.1", 0);
    REQUIRE(server.port() != 0);
    REQUIRE_THROWS_WITH(TcpServer("127.0.0.1", server.port()), ContainsSubstring("another simulator"));
    REQUIRE_THROWS_AS(TcpServer("not an address", 0), LinkError);
    REQUIRE_THROWS_WITH(server.accept(10ms), ContainsSubstring("did not connect"));
}

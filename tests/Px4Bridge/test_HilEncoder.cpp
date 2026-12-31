// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// Every field of the HIL messages against values worked out by hand, and whole
// messages against the bytes of an independent MAVLink implementation.

#include "HilEncoder.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <cmath>
#include <limits>
#include <numbers>
#include <string>

using namespace Aetherion::Px4Bridge;
using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;

namespace {

    /// Bytes from the hex text, with the sequence number (byte 4) and the
    /// checksum (last two bytes) cleared: the sequence differs between runs.
    Bytes comparable(Bytes b)
    {
        b.at(4) = 0;
        b.at(b.size() - 1) = b.at(b.size() - 2) = 0;
        return b;
    }
    Bytes fromHex(const std::string& hex)
    {
        Bytes out;
        for (std::size_t i = 0; i < hex.size(); i += 2)
            out.push_back(static_cast<std::uint8_t>(std::stoi(hex.substr(i, 2), nullptr, 16)));
        return out;
    }

    Measurements measurements()
    {
        Measurements m;
        m.imu = ImuSample{ 1, 0.004, { 0.5, -1.25, -9.75 }, { 0.125, -0.25, 0.0625 } };
        m.mag = MagSample{ 1, 0.004, { 25.0, -12.5, 50.0 } };
        m.baro = BaroSample{ 1, 0.004, 100000.0, 15.0 };
        m.diffp = DiffPressureSample{ 1, 0.004, 1250.0 };
        m.gnss = GnssSample{ 1, 0.1, 3, 36.01917, -75.67444, 3051.962, { 121.92, 121.96, -0.25 }, 0.9, 1.5, 0.05 };
        return m;
    }

    Truth truth()
    {
        Truth t;
        t.latitude_deg = 36.01917;
        t.longitude_deg = -75.67444;
        t.altitude_m = 3051.962;
        t.bodyRate_rad_s = { 0.125, -0.25, 0.0625 };
        t.velocityNED_m_s = { 121.92, 121.96, -0.25 };
        t.specificForce_m_s2 = { 0.5, -1.25, -9.75 };
        t.dynamicPressure_Pa = 0.5 * 1.225 * 148.05 * 148.05;
        t.trueAirspeed_m_s = 172.42;
        return t;
    }

} // namespace

TEST_CASE("HIL encoder: whole messages match an independent implementation", "[px4][encoder]")
{
    // From pymavlink 2.4, MAVLink 2, system 1, component 200.
    const std::string sensor = "fd3e00000001c86b0000a00f0000000000000000003f0000a0bf00001cc10000003e000080be0000803d0000803e0000"
                               "00be0000003f00007a44000048410000000000007041ff1f9d1c";
    const std::string gps = "fd2400000001c8710000a086010000000000d416781530ffe4d2ba912e005a0096005d43a02fa42fe7ffffff03ffeba5";
    const std::string state = "fd4000000001c8730000a00f0000000000000000803f0000000000000000000000000000003e000080be0000803dd416"
                              "781530ffe4d2ba912e00a02fa42fe7ffd5395a43330081ff1efc1959";

    const auto m = measurements();
    auto s = encodeSensor(4000, m, { true, true, true, true, true });
    s.pressure_alt = 0.0F; // tested below; PX4 ignores it
    mavlink_message_t packed{};
    Bytes out;
    mavlink_msg_hil_sensor_encode(kSystemId, kComponentId, &packed, &s);
    appendMessage(out, packed);
    CHECK(comparable(out) == comparable(fromHex(sensor)));

    out.clear();
    const auto g = encodeGps(*m.gnss);
    mavlink_msg_hil_gps_encode(kSystemId, kComponentId, &packed, &g);
    appendMessage(out, packed);
    CHECK(comparable(out) == comparable(fromHex(gps)));

    out.clear();
    const auto q = encodeState(4000, truth());
    mavlink_msg_hil_state_quaternion_encode(kSystemId, kComponentId, &packed, &q);
    appendMessage(out, packed);
    CHECK(comparable(out) == comparable(fromHex(state)));

    // The checksum too: the parser accepts pymavlink's bytes as they are.
    MessageParser parser;
    int accepted = 0;
    for (const auto& hex : { sensor, gps, state }) parser.feed(fromHex(hex), [&](const mavlink_message_t&) { ++accepted; });
    CHECK(accepted == 3);
    CHECK(parser.corrupt() == 0);
}

TEST_CASE("HIL encoder: only new samples are flagged", "[px4][encoder]")
{
    const auto m = measurements();
    CHECK(encodeSensor(1, m, { true, false, false, false, false }).fields_updated == 0x3FU);
    CHECK(encodeSensor(1, m, { true, true, false, false, false }).fields_updated == (0x3FU | 0x1A00U));
    CHECK(encodeSensor(1, m, { true, false, false, true, false }).fields_updated == (0x3FU | 0x1C0U));
    CHECK(encodeSensor(1, m, { true, false, false, false, true }).fields_updated == (0x3FU | 0x400U));
    CHECK(encodeSensor(1, m, { true, true, true, true, true }).fields_updated == 0x1FFFU);

    Measurements only;
    only.imu = m.imu;
    CHECK(encodeSensor(1, only, { true, false, false, false, false }).fields_updated == 0x3FU);

    // ICAO: 700 hPa is 3012 m.
    Measurements high = m;
    high.baro->pressure_Pa = 70000.0;
    CHECK_THAT(encodeSensor(1, high, {}).pressure_alt, WithinAbs(3012.0, 1.0));
}

TEST_CASE("HIL encoder: a value that does not fit ends the run and names the field", "[px4][encoder]")
{
    auto fix = *measurements().gnss;
    fix.velocityNED_m_s = { 327.67, -327.68, 0.0 };
    CHECK(encodeGps(fix).vn == 32767);
    CHECK(encodeGps(fix).ve == -32768);

    fix.velocityNED_m_s = { 327.68, 0.0, 0.0 };
    REQUIRE_THROWS_AS(encodeGps(fix), FieldRangeError);
    REQUIRE_THROWS_WITH(encodeGps(fix), ContainsSubstring("'vn'"));
    fix.velocityNED_m_s = { 0.0, 0.0, -327.69 };
    REQUIRE_THROWS_WITH(encodeGps(fix), ContainsSubstring("'vd'"));

    fix = *measurements().gnss;
    fix.horizontalAccuracy_m = 655.35; // the code for "unknown"
    REQUIRE_THROWS_WITH(encodeGps(fix), ContainsSubstring("'eph'"));
    fix = *measurements().gnss;
    fix.longitude_deg = std::numeric_limits<double>::quiet_NaN();
    REQUIRE_THROWS_WITH(encodeGps(fix), ContainsSubstring("'lon'"));

    auto m = measurements();
    m.imu->bodyRate_rad_s[2] = std::numeric_limits<double>::infinity();
    REQUIRE_THROWS_WITH(encodeSensor(1, m, {}), ContainsSubstring("'zgyro'"));

    auto t = truth();
    t.velocityNED_m_s[1] = 600.0; // the Mach 2 case
    REQUIRE_THROWS_WITH(encodeState(1, t), ContainsSubstring("'vy'"));
    t = truth();
    t.specificForce_m_s2[2] = -33.0 * 9.80665;
    REQUIRE_THROWS_WITH(encodeState(1, t), ContainsSubstring("'zacc'"));
}

TEST_CASE("HIL encoder: attitude is w, x, y, z of body to NED", "[px4][encoder]")
{
    constexpr double pi = std::numbers::pi;
    const double h = std::sqrt(0.5);
    const auto is = [](const std::array<double, 4>& q, std::array<double, 4> expected) {
        for (std::size_t i = 0; i < 4; ++i) CHECK_THAT(q[i], WithinAbs(expected[i], 1e-15));
    };
    is(quaternionBodyToNED(0, 0, 0), { 1, 0, 0, 0 });
    is(quaternionBodyToNED(pi / 2, 0, 0), { h, 0, 0, h }); // nose east: about down
    is(quaternionBodyToNED(0, pi / 2, 0), { h, 0, h, 0 }); // nose up: about right
    is(quaternionBodyToNED(0, 0, pi / 2), { h, h, 0, 0 }); // right wing down: about forward
    // Heading east, then 90 deg bank: body right (0,1,0) points down.
    const auto q = quaternionBodyToNED(pi / 2, 0, pi / 2);
    const double down = 2.0 * (q[2] * q[3] + q[0] * q[1]);
    CHECK_THAT(down, WithinAbs(1.0, 1e-15));
}

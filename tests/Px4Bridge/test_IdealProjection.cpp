// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include "IdealProjection.h"

#include <Aetherion/Environment/WorldMagneticModel.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <cmath>
#include <numbers>

using namespace Aetherion::Px4Bridge;
using Catch::Matchers::WithinAbs;

namespace {
    Truth truth()
    {
        Truth t;
        t.latitude_deg = 36.0;
        t.longitude_deg = -75.7;
        t.altitude_m = 3052.0;
        t.velocityNED_m_s = { 100.0, 50.0, -1.0 };
        t.specificForce_m_s2 = { 0.5, 0.0, -9.8 };
        t.bodyRate_rad_s = { 0.01, 0.02, 0.03 };
        t.staticPressure_Pa = 69700.0;
        t.temperature_K = 268.15;
        t.dynamicPressure_Pa = 13400.0;
        return t;
    }
} // namespace

TEST_CASE("Ideal projection: truth in the contract's units, at the contract's rates", "[px4][ideal]")
{
    IdealProjection ideal(1, 2026.75, 0.004);
    const auto t = truth();
    for (long k = 1; k <= 50; ++k) ideal.sample(k, t);
    const auto& m = ideal.current();
    CHECK(m.imu->count == 50);
    CHECK((m.baro->count == 10 && m.mag->count == 10 && m.diffp->count == 10));
    CHECK(m.gnss->count == 2);
    CHECK_THAT(m.gnss->t_s, WithinAbs(0.2, 1e-15));

    CHECK_THAT(m.imu->specificForce_m_s2[2], WithinAbs(-9.8, IdealProjection::kAccelerometerDither_m_s2));
    CHECK_THAT(m.imu->bodyRate_rad_s[1], WithinAbs(0.02, IdealProjection::kGyroDither_rad_s));
    CHECK_THAT(m.baro->pressure_Pa, WithinAbs(69700.0, IdealProjection::kPressureDither_Pa));
    CHECK_THAT(m.baro->temperature_C, WithinAbs(-5.0, 1e-12));
    CHECK_THAT(m.diffp->pressure_Pa, WithinAbs(13400.0, IdealProjection::kPressureDither_Pa));
    CHECK(m.gnss->altitude_m == 3052.0);
}

TEST_CASE("Ideal projection: the magnetic field turns with the body", "[px4][ideal]")
{
    const Eigen::Vector3d ned = 1e-3 * Aetherion::Environment::WorldMagneticField_NED_nT(36.0, -75.7, 3052.0, 2026.75);
    constexpr double tolerance = IdealProjection::kMagnetometerDither_uT + 1e-9;
    auto t = truth();
    const auto field = [&] { return IdealProjection(1, 2026.75, 0.004).sample(5, t).mag->field_uT; };

    auto b = field(); // level, nose north
    for (int i = 0; i < 3; ++i) CHECK_THAT(b[static_cast<std::size_t>(i)], WithinAbs(ned[i], tolerance));
    t.yaw_rad = std::numbers::pi / 2; // nose east: north is on the left
    b = field();
    CHECK_THAT(b[0], WithinAbs(ned[1], tolerance));
    CHECK_THAT(b[1], WithinAbs(-ned[0], tolerance));
    CHECK_THAT(b[2], WithinAbs(ned[2], tolerance));
}

TEST_CASE("Ideal projection: no value repeats long enough for PX4 to call it stale", "[px4][ideal]")
{
    // PX4 flags a sensor whose value repeats, to 1e-6, for more than 100 samples.
    IdealProjection ideal(3, 2026.75, 0.004);
    const auto t = truth();
    std::array<float, 9> last{};
    std::array<int, 9> repeats{};
    int longest = 0;
    for (long k = 1; k <= 20000; ++k) {
        const auto& m = ideal.sample(k, t);
        const auto s = encodeSensor(1, m, {});
        const std::array<float, 9> now{ s.xacc, s.yacc, s.zacc, s.xgyro, s.ygyro, s.zgyro, s.xmag, s.abs_pressure * 100.0F,
            s.diff_pressure * 100.0F };
        for (std::size_t i = 0; i < now.size(); ++i) {
            if (i > 5 && k % 5 != 0) continue;
            repeats[i] = std::abs(now[i] - last[i]) > 1e-6F ? 0 : repeats[i] + 1;
            longest = std::max(longest, repeats[i]);
            last[i] = now[i];
        }
    }
    CHECK(longest < 20);
}

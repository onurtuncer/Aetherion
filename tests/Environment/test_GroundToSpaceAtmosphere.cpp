// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// test_GroundToSpaceAtmosphere.cpp
//
// Reference values above 86 km: tests/Environment/data/us1976_upper.py and the
// printed tables of the US Standard Atmosphere 1976.
// ------------------------------------------------------------------------------

#include <Aetherion/Config.h>
#include <Aetherion/Environment/GroundToSpaceAtmosphere.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#if AETHERION_HAS_AD
#include <cppad/cppad.hpp>
#endif

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <numbers>
#include <vector>

using namespace Aetherion::Environment;
using namespace std::chrono;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

    const MarshallThermosphere& upper()
    {
        static const MarshallThermosphere air({ .f107 = 128.8, .f107Mean = 128.8, .ap = 15.7 }, sys_days{ year{ 2007 } / 11 / 20 });
        return air;
    }

    /// Over the Mediterranean unless told otherwise, by the normal of the ellipsoid.
    Vec3<double> over(double altitude_m, double latitude = 0.63)
    {
        constexpr double longitude = 0.5, e2 = WGS84::kEccentricitySq;
        const double N = WGS84::kSemiMajorAxis_m / std::sqrt(1.0 - (e2 * std::pow(std::sin(latitude), 2)));
        return { (altitude_m + N) * (std::cos(latitude) * std::cos(longitude)),
            (altitude_m + N) * (std::cos(latitude) * std::sin(longitude)),
            (altitude_m + (N * (1.0 - e2))) * std::sin(latitude) };
    }

} // namespace

TEST_CASE("GroundToSpaceAtmosphere: the standard atmosphere up to 90 km", "[atmosphere]")
{
    const GroundToSpaceAtmosphere air(upper());
    for (int step = 0; step < 169; ++step) {
        const double h = 500.0 * step;
        const auto s = air.evaluate(over(h), 0.0);
        const auto ref = US1976Atmosphere(h);
        CAPTURE(h);
        // The printed pressures at the feet of the layers are rounded.
        CHECK_THAT(s.density_kg_m3, WithinRel(ref.rho, 1e-5));
        CHECK_THAT(s.pressure_Pa, WithinRel(ref.p, 1e-5));
        CHECK_THAT(s.temperature_K, WithinAbs(ref.T, 0.035));
        CHECK_THAT(s.speedOfSound_m_s, WithinRel(ref.a, 1e-6));
    }
    // Another day, as far as US1976Atmosphere goes.
    const AtmosphereOffsets cold{ .deltaT_K = -25.0, .deltaP_sl_Pa = 1200.0 };
    for (int step = 0; step < 28; ++step) {
        const double h = 3000.0 * step;
        const auto s = air.evaluate(over(h), 0.0, cold);
        const auto ref = US1976Atmosphere(h, cold);
        CAPTURE(h);
        CHECK_THAT(s.density_kg_m3, WithinRel(ref.rho, 2e-5));
        CHECK_THAT(s.pressure_Pa, WithinRel(ref.p, 2e-5));
    }
    CHECK(air.evaluate(over(130e3), 0.0, cold).density_kg_m3 == air.evaluate(over(130e3), 0.0).density_kg_m3);
    CHECK(air.evaluate(over(-300.0), 0.0).density_kg_m3 == air.evaluate(over(-1.0), 0.0).density_kg_m3);

    struct Row
    {
        double altitude_km, density, pressure, temperature;
    };
    constexpr std::array kPrinted{ // the tables of the standard
        Row{ 86.0, 6.958e-6, 3.7338e-1, 186.87 }, Row{ 90.0, 3.416e-6, 1.8359e-1, 186.87 },
        Row{ 100.0, 5.604e-7, 3.2011e-2, 195.08 }, Row{ 110.0, 9.708e-8, 7.1042e-3, 240.00 },
        Row{ 120.0, 2.222e-8, 2.5382e-3, 360.00 }
    };
    constexpr std::array kComputed{ // us1976_upper.py, between the nodes of the table
        Row{ 88.0, 4.875098e-6, 2.617319e-1, 186.8673 }, Row{ 93.0, 1.999706e-6, 1.080105e-1, 187.2521 },
        Row{ 98.0, 8.070847e-7, 4.505663e-2, 191.7234 }, Row{ 103.0, 3.299934e-7, 1.974231e-2, 202.2305 },
        Row{ 107.0, 1.642592e-7, 1.075147e-2, 217.6306 }, Row{ 112.0, 6.837813e-8, 5.554728e-3, 264.0 },
        Row{ 118.0, 2.846865e-8, 3.014475e-3, 336.0 }
    };
    const auto check = [](const Row& r, double temperature_K) {
        const auto s = detail::StandardAir(r.altitude_km);
        CAPTURE(r.altitude_km);
        CHECK_THAT(s.density_kg_m3, WithinRel(r.density, 2e-4));
        CHECK_THAT(s.pressure_Pa, WithinRel(r.pressure, 2e-4));
        CHECK_THAT(s.temperature_K, WithinAbs(r.temperature, temperature_K));
    };
    for (const auto& r : kPrinted) check(r, 0.006);
    for (const auto& r : kComputed) check(r, 1e-3);
}

TEST_CASE("GroundToSpaceAtmosphere: joined to the thermosphere as in Earth-GRAM", "[atmosphere][thermosphere]")
{
    const GroundToSpaceAtmosphere air(upper());
    for (const double h : { 120.1e3, 200e3, 400e3, 800e3 }) {
        const auto s = air.evaluate(over(h), 500.0);
        const auto ref = upper().evaluate(over(h), 500.0);
        CHECK(s.density_kg_m3 == ref.density_kg_m3);
        CHECK(s.pressure_Pa == ref.pressure_Pa);
        CHECK(s.temperature_K == ref.temperature_K);
    }
    for (const double km : { 92.0, 100.0, 105.0, 117.0 }) {
        const auto s = air.evaluate(over(km * 1e3), 500.0);
        const auto low = detail::StandardAir(km);
        const auto high = upper().evaluate(over(km * 1e3), 500.0);
        const double f = std::pow(std::cos(0.5 * std::numbers::pi * (km - 90.0) / 30.0), 2);
        CHECK_THAT(s.density_kg_m3, WithinRel((f * low.density_kg_m3) + ((1.0 - f) * high.density_kg_m3), 1e-9));
        CHECK_THAT(s.pressure_Pa, WithinRel((f * low.pressure_Pa) + ((1.0 - f) * high.pressure_Pa), 1e-9));
        CHECK_THAT(s.temperature_K, WithinRel((f * low.temperature_K) + ((1.0 - f) * high.temperature_K), 1e-9));
    }
    // No step and no kink where the join begins and ends.
    for (const double edge : { 90e3, 120e3 }) {
        const auto ln = [&](double h) { return std::log(air.evaluate(over(h), 0.0).density_kg_m3); };
        const double below = (ln(edge - 0.01) - ln(edge - 10.01)) / 10.0;
        const double above = (ln(edge + 10.01) - ln(edge + 0.01)) / 10.0;
        CHECK_THAT(ln(edge + 0.01) - ln(edge - 0.01), WithinAbs(0.0, 1e-5));
        CHECK_THAT(above, WithinRel(below, 1e-3));
    }
}

TEST_CASE("GroundToSpaceAtmosphere: the pressure carries the air above it", "[atmosphere][thermosphere]")
{
    const GroundToSpaceAtmosphere air(upper());
    const auto largest = [&](double latitude, double from, double to) {
        double most = 0.0;
        for (int step = 0; (1000.0 * step) + from < to; ++step) {
            const double h = from + 500.0 + (1000.0 * step);
            const auto p = [&](double at) { return air.evaluate(over(at, latitude), 0.0).pressure_Pa; };
            const double g = 9.80665 * std::pow(6356766.0 / (6356766.0 + h), 2);
            const double weight = g * air.evaluate(over(h, latitude), 0.0).density_kg_m3;
            most = std::max(most, std::abs(((p(h - 5.0) - p(h + 5.0)) / 10.0 / weight) - 1.0));
        }
        return most;
    };
    CHECK(largest(0.0, 0.0, 86e3) < 1e-4);
    CHECK(largest(0.0, 86e3, 90e3) < 2e-3); // the standard has mixing by eddies here
    CHECK(largest(0.0, 90e3, 120e3) < 0.02);
    CHECK(largest(0.0, 120e3, 400e3) < 3e-4);
    // Away from the equator the thermosphere has a seasonal factor on the density alone (26).
    CHECK(largest(0.63, 90e3, 120e3) < 0.06);
    CHECK(largest(0.63, 120e3, 170e3) < 0.07);
}

#if AETHERION_HAS_AD
TEST_CASE("GroundToSpaceAtmosphere: one tape from the ground to orbit, derivatives too", "[atmosphere][cppad]")
{
    using AD = CppAD::AD<double>;
    const GroundToSpaceAtmosphere air(upper());
    const auto start = over(300e3);
    std::vector<AD> x{ start[0], start[1], start[2], 0.0 };
    CppAD::Independent(x);
    const auto s = air.evaluate(Vec3<AD>{ x[0], x[1], x[2] }, x[3]);
    CppAD::ADFun<double> f(x, std::vector<AD>{ log(s.density_kg_m3), log(s.pressure_Pa), log(s.temperature_K), log(s.speedOfSound_m_s) });

    // Every layer, both ends of the join included.
    for (const double h : { 0.05e3, 5e3, 11e3, 15e3, 25e3, 40e3, 49e3, 60e3, 75e3, 85e3, 88e3, 90e3, 92e3, 98e3, 103e3, 107e3,
             112e3, 118e3, 120e3, 130e3, 180e3, 300e3, 600e3 }) {
        const auto p = over(h);
        const std::vector<double> at{ p[0], p[1], p[2], 3000.0 };
        const auto value = [&](const std::vector<double>& v) {
            const auto a = air.evaluate(Vec3<double>{ v[0], v[1], v[2] }, v[3]);
            return std::array{ std::log(a.density_kg_m3), std::log(a.pressure_Pa), std::log(a.temperature_K), std::log(a.speedOfSound_m_s) };
        };
        const auto y = f.Forward(0, at);
        const auto J = f.Jacobian(at);
        const auto expected = value(at);
        for (std::size_t i = 0; i < 4; ++i) {
            CAPTURE(h, i);
            CHECK_THAT(y[i], WithinAbs(expected[i], 1e-11));
            for (std::size_t j = 0; j < 4; ++j) {
                auto up = at, down = at;
                up[j] += 2.0;
                down[j] -= 2.0;
                CAPTURE(j);
                CHECK_THAT(J[(4 * i) + j], WithinAbs((value(up)[i] - value(down)[i]) / 4.0, 2e-9));
            }
        }
    }
}
#endif

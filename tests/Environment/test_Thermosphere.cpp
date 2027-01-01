// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// test_Thermosphere.cpp
//
// Reference values: tests/Environment/data/thermosphere_reference.py, the
// equations of NASA/TM-2002-211786 with branches, angles and adaptive quadrature.
// ------------------------------------------------------------------------------

#include <Aetherion/Config.h>
#include <Aetherion/Environment/Thermosphere.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#if AETHERION_HAS_AD
#include <cppad/cppad.hpp>
#endif

#include <chrono>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

using namespace Aetherion::Environment;
using namespace std::chrono;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

    struct Reference
    {
        Vec3<double> ecef;
        double density, temperature, exospheric;
    };

    // clang-format off
    const std::vector<Reference> kNovember2007 = {
        { { 4890044.995913, 862246.869658, 4139050.395121 }, 1.45510413240479e-06, 185.3580228739, 947.3492080160 }, // 95 km
        { { -2089928.151746, 3619861.742992, -4948586.015336 }, 5.88167869562697e-08, 275.9756038312, 1137.5889275399 }, // 112 km
        { { 845588.889438, -3155780.697697, 5621720.690468 }, 4.02035713048649e-09, 596.0530778323, 978.7069743198 }, // 140 km
        { { 5696618.241502, 3288944.075202, 57031.757379 }, 2.82496241194350e-10, 855.1448793117, 953.7427997790 }, // 200 km
        { { -3231477.588731, -2711531.652862, 5288758.260569 }, 3.93412385194776e-12, 1043.2413697227, 1049.7030496397 }, // 400 km
        { { 2109197.199821, 3653236.713273, -5288758.260569 }, 3.76538745152686e-12, 1031.5469127908, 1037.8266640576 }, // 400 km
        { { -5530117.327325, 975108.891291, 3907447.834463 }, 1.71927250454946e-12, 1125.7132862315, 1129.4671693803 }, // 470 km
        { { 2461543.763940, 0.000000, -6722794.103747 }, 1.25629520410999e-14, 1047.9492366739, 1048.2704315970 }, // 800 km
        { { -1367517.883986, -7755579.313450, 2851737.074480 }, 1.91582745831621e-16, 1014.9192378842, 1014.9276712424 }, // 2000 km
    };
    const std::vector<Reference> kJuly2026 = {
        { { 4890044.995913, 862246.869658, 4139050.395121 }, 1.29158330878455e-06, 185.6705268252, 1235.5870755444 }, // 95 km
        { { -2089928.151746, 3619861.742992, -4948586.015336 }, 8.82277174018358e-08, 272.9939331442, 1059.4900016172 }, // 112 km
        { { 845588.889438, -3155780.697697, 5621720.690468 }, 4.00982317049664e-09, 661.5277018254, 1316.7617951126 }, // 140 km
        { { 5696618.241502, 3288944.075202, 57031.757379 }, 3.46080623695082e-10, 998.4574226538, 1156.2602468617 }, // 200 km
        { { -3231477.588731, -2711531.652862, 5288758.260569 }, 6.78645611108069e-12, 1215.7161458642, 1225.2151378263 }, // 400 km
        { { 2109197.199821, 3653236.713273, -5288758.260569 }, 4.43078062999797e-12, 1076.3857140976, 1083.3793910757 }, // 400 km
        { { -5530117.327325, 975108.891291, 3907447.834463 }, 1.61778791449165e-12, 1111.8011434177, 1115.4397972704 }, // 470 km
        { { 2461543.763940, 0.000000, -6722794.103747 }, 3.58815069374735e-14, 1136.5053633974, 1136.8988354255 }, // 800 km
        { { -1367517.883986, -7755579.313450, 2851737.074480 }, 4.17678433809293e-16, 1315.5668768823, 1315.5829580915 }, // 2000 km
    };
    // clang-format on

    const SolarActivity kNasaMean{ .f107 = 128.8, .f107Mean = 128.8, .ap = 15.7 };
    const sys_time<milliseconds> kNovember = sys_days{ year{ 2007 } / 11 / 20 } + 3h;

} // namespace

TEST_CASE("MarshallThermosphere: agrees with an independent evaluation at every layer", "[thermosphere]")
{
    const sys_time<milliseconds> july = sys_days{ year{ 2026 } / 7 / 1 } + 18h + 30min;
    const MarshallThermosphere quiet(kNasaMean, kNovember), active({ 190.0, 170.0, 40.0 }, july);
    const auto check = [](const MarshallThermosphere& air, const std::vector<Reference>& table, double t) {
        for (const auto& ref : table) {
            const auto s = air.evaluate(ref.ecef, t);
            CAPTURE(ref.density, s.density_kg_m3);
            // 16 points up to the satellite: 1e-7 at 500 km and 3e-5 at 2000 km.
            const double tolerance = ref.density > 1e-12 ? 1e-7 : 3e-5;
            CHECK_THAT(s.density_kg_m3, WithinRel(ref.density, tolerance));
            CHECK_THAT(s.temperature_K, WithinAbs(ref.temperature, 1e-6));
            CHECK_THAT(s.exosphericTemperature_K, WithinAbs(ref.exospheric, 1e-6));
        }
    };
    check(quiet, kNovember2007, 0.0);
    check(active, kJuly2026, 0.0);

    // The same hour reached by the run time instead of the epoch.
    check(MarshallThermosphere(kNasaMean, kNovember - 5h), kNovember2007, 5.0 * 3600.0);
}

TEST_CASE("MarshallThermosphere: refuses what it has no values for", "[thermosphere]")
{
    const MarshallThermosphere air(kNasaMean, kNovember);
    CHECK_NOTHROW(air.evaluate(Vec3<double>{ 6378137.0 + 90001.0, 0.0, 0.0 }, 0.0));
    CHECK_THROWS_AS(air.evaluate(Vec3<double>{ 6378137.0 + 89999.0, 0.0, 0.0 }, 0.0), std::out_of_range);
    CHECK_THROWS_AS(air.evaluate(Vec3<double>{ std::nan(""), 0.0, 0.0 }, 0.0), std::out_of_range);
    CHECK_THROWS_AS(MarshallThermosphere({ .f107 = 100.0, .f107Mean = 0.0, .ap = 1.0 }, kNovember), std::invalid_argument);
    CHECK_THROWS_AS(MarshallThermosphere({ .f107 = 100.0, .f107Mean = 100.0, .ap = -1.0 }, kNovember), std::invalid_argument);
}

#if AETHERION_HAS_AD
TEST_CASE("MarshallThermosphere: one tape is right in every layer, and so are its derivatives", "[thermosphere][cppad]")
{
    using AD = CppAD::AD<double>;
    const MarshallThermosphere air(kNasaMean, kNovember);
    const auto& start = kNovember2007.at(4).ecef; // 400 km
    std::vector<AD> x{ start[0], start[1], start[2], 0.0 };
    CppAD::Independent(x);
    const std::vector<AD> y{ log(air.evaluate(Vec3<AD>{ x[0], x[1], x[2] }, x[3]).density_kg_m3) };
    CppAD::ADFun<double> f(x, y);

    std::vector<Vec3<double>> places;
    places.reserve(kNovember2007.size() + 2);
    for (const auto& ref : kNovember2007) places.push_back(ref.ecef);
    places.push_back({ 7.0e6, 0.0, 0.0 });                   // on the equator
    places.push_back({ 0.0, 0.0, 6356752.3142 + 300000.0 }); // at the pole
    for (const auto& r : places) {
        const double t = 4000.0;
        const std::vector<double> at{ r[0], r[1], r[2], t };
        CAPTURE(r[0], r[1], r[2]);
        const auto log_rho = [&](const std::vector<double>& p) {
            return std::log(air.evaluate(Vec3<double>{ p[0], p[1], p[2] }, p[3]).density_kg_m3);
        };
        CHECK_THAT(f.Forward(0, at)[0], WithinAbs(log_rho(at), 1e-12));
        const auto gradient = f.Reverse(1, std::vector<double>{ 1.0 });
        for (std::size_t i = 0; i < 4; ++i) {
            CAPTURE(i);
            CHECK(std::isfinite(gradient[i]));
            if (r[0] == 0.0) continue; // the hour angle jumps at the pole
            auto up = at, down = at;
            const double h = i == 3 ? 5.0 : 10.0;
            up[i] += h;
            down[i] -= h;
            CHECK_THAT(gradient[i], WithinAbs((log_rho(up) - log_rho(down)) / (2.0 * h), 2e-10));
        }
    }
}
#endif

TEST_CASE("MarshallThermosphere: NASA's count of the days", "[thermosphere]")
{
    // 20 November 12 h is 323.5 days after the New Year; NASA's programs call it day 324, all day long.
    const auto& ecef = kNovember2007.at(4).ecef;
    const auto noon = sys_days{ year{ 2007 } / 11 / 20 } + 12h;
    const auto rho = [&](sys_time<milliseconds> utc, double t, DayCount count) {
        return MarshallThermosphere(kNasaMean, utc, count).evaluate(ecef, t).density_kg_m3;
    };
    CHECK_THAT(rho(noon, 0.0, DayCount::WholeDaysFromOne), WithinRel(rho(noon, 0.0, DayCount::SinceNewYear), 0.01));
    CHECK(rho(noon, 0.0, DayCount::WholeDaysFromOne) != rho(noon, 0.0, DayCount::SinceNewYear));
    // The hour of the day still runs.
    CHECK_THAT(rho(noon - 6h, 21600.0, DayCount::WholeDaysFromOne),
        WithinRel(rho(noon, 0.0, DayCount::WholeDaysFromOne), 1e-9));
}

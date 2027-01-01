// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// test_SolarRadiation.cpp
//
// Reference values: tests/Environment/data/solar_radiation_reference.py, which
// sends rays from the satellite to the points of the Sun's disk.
// ------------------------------------------------------------------------------

#include <Aetherion/Config.h>
#include <Aetherion/Environment/SolarRadiation.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#if AETHERION_HAS_AD
#include <cppad/cppad.hpp>
#endif

#include <cmath>
#include <cstddef>
#include <vector>

using namespace Aetherion::Environment;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

    using V = Vec3<double>;

    const V kSun{ -8.0e10, -1.14e11, -4.9e10 };

    struct Edge
    {
        V r;
        double sunlit;
    };

    // clang-format off
    /// Across the edge of the shadow at 400 km, 800 km, in geostationary orbit and at the Moon.
    const std::vector<Edge> kEdges = {
        { { 6476118.038791, -1842735.021079, 778143.167886 }, 0.000000000 },
        { { 6468402.704097, -1873998.778418, 767579.986792 }, 0.119648843 },
        { { 6465271.280557, -1886491.207120, 763349.326501 }, 0.360390294 },
        { { 6463695.870096, -1892734.594856, 761232.850274 }, 0.494343322 },
        { { 6460525.659671, -1905215.685885, 756997.616238 }, 0.756690881 },
        { { 6450860.027071, -1942613.034266, 744273.814019 }, 1.000000000 },
        { { 7011026.039659, -1066574.512900, 1109782.266777 }, 0.000000000 },
        { { 7007415.315999, -1100687.031014, 1099228.205995 }, 0.119683775 },
        { { 7005921.969528, -1114324.381202, 1094998.872301 }, 0.360462984 },
        { { 7005164.787035, -1121141.388218, 1092882.561899 }, 0.494421652 },
        { { 7003629.407322, -1134772.032011, 1088646.664564 }, 0.756749774 },
        { { 6998855.206256, -1175636.510870, 1075912.912910 }, 1.000000000 },
        { { 27559006.222670, 28748890.417591, 13849381.638767 }, 0.000000000 },
        { { 27713070.213298, 28605345.473950, 13839177.926047 }, 0.121044525 },
        { { 27774502.033570, 28547727.057929, 13834999.552340 }, 0.363268267 },
        { { 27805176.297307, 28518875.013919, 13832889.611940 }, 0.497430268 },
        { { 27866441.378614, 28461085.398163, 13828628.234600 }, 0.758991273 },
        { { 28049566.850152, 28287034.411981, 13815512.284900 }, 1.000000000 },
        { { 208633666.986290, 291491269.459885, 126114364.084820 }, 0.000000000 },
        { { 210177205.521197, 290383374.777141, 126107247.739132 }, 0.134926875 },
        { { 210793151.854333, 289938182.667500, 126103518.439350 }, 0.389183037 },
        { { 211100808.985133, 289715151.594071, 126101464.633234 }, 0.523983549 },
        { { 211715489.636914, 289268220.525152, 126096978.718818 }, 0.777171344 },
        { { 213554440.604257, 287920492.057444, 126080494.730953 }, 1.000000000 },
    };
    // clang-format on

} // namespace

TEST_CASE("SunlitFraction: across the edge of the shadow as rays find it", "[sunlight]")
{
    for (const auto& edge : kEdges) {
        CAPTURE(edge.r[0], edge.sunlit);
        // Two flat disks for two cones: 1e-3, where the air of the Earth alone moves the edge by more.
        CHECK_THAT(SunlitFraction(edge.r, kSun), WithinAbs(edge.sunlit, 1e-3));
    }
}

TEST_CASE("SunlitFraction: all, nothing, and a ring", "[sunlight]")
{
    const double n = std::sqrt((kSun[0] * kSun[0]) + (kSun[1] * kSun[1]) + (kSun[2] * kSun[2]));
    const auto along = [&](double x) { return V{ kSun[0] / n * x, kSun[1] / n * x, kSun[2] / n * x }; };
    CHECK_THAT(SunlitFraction(along(7e6), kSun), WithinAbs(1.0, 1e-12));
    CHECK_THAT(SunlitFraction(V{ kSun[1] / n * 7e6, -kSun[0] / n * 7e6, 0.0 }, kSun), WithinAbs(1.0, 1e-12)); // at the side
    CHECK_THAT(SunlitFraction(along(-7e6), kSun), WithinAbs(0.0, 1e-12));
    // Beyond 1.4 million km the Earth is smaller than the Sun and leaves a ring.
    const double d = 3e9, sun = std::asin(kSunRadius_m / (n + d)), earth = std::asin(6378137.0 / d);
    CHECK_THAT(SunlitFraction(along(-d), kSun), WithinAbs(1.0 - (earth * earth / (sun * sun)), 1e-8));
}

TEST_CASE("SolarPressure: 4.5 micropascal at one astronomical unit, away from the Sun", "[sunlight]")
{
    const auto p = SolarPressure(V{ 7e6, 0.0, 0.0 }, V{ kAstronomicalUnit_m + 7e6, 0.0, 0.0 });
    CHECK_THAT(p[0], WithinRel(-4.5398e-6, 1e-4));
    CHECK((p[1] == 0.0 && p[2] == 0.0));
    const auto half = SolarPressure(V{ 7e6, 0.0, 0.0 }, V{ (2.0 * kAstronomicalUnit_m) + 7e6, 0.0, 0.0 });
    CHECK_THAT(half[0], WithinRel(p[0] / 4.0, 1e-12));
}

#if AETHERION_HAS_AD
TEST_CASE("SolarPressure: a tape made in sunlight is right in the shadow", "[sunlight][cppad]")
{
    using AD = CppAD::AD<double>;
    std::vector<AD> x{ -7e6, 1e5, 2e5 };
    CppAD::Independent(x);
    const auto p = SolarPressure(Vec3<AD>{ x[0], x[1], x[2] }, Vec3<AD>{ kSun[0], kSun[1], kSun[2] });
    CppAD::ADFun<double> f(x, std::vector<AD>{ p[0], p[1], p[2] });

    for (const auto& edge : kEdges) {
        const std::vector<double> at{ edge.r[0], edge.r[1], edge.r[2] };
        CAPTURE(edge.r[0], edge.sunlit);
        const auto value = f.Forward(0, at);
        const auto direct = SolarPressure(edge.r, kSun);
        for (std::size_t i = 0; i < 3; ++i) CHECK_THAT(value[i], WithinAbs(direct[i], 1e-18));
        const auto J = f.Jacobian(at);
        for (std::size_t i = 0; i < 9; ++i) {
            CHECK(std::isfinite(J[i]));
            V up = edge.r, down = edge.r;
            up[i % 3] += 1.0;
            down[i % 3] -= 1.0;
            const double slope = (SolarPressure(up, kSun)[i / 3] - SolarPressure(down, kSun)[i / 3]) / 2.0;
            CHECK_THAT(J[i], WithinAbs(slope, 1e-14)); // up to 1e-10 in the penumbra
        }
    }
}
#endif

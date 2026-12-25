// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// test_WorldMagneticModel.cpp
//
// The World Magnetic Model against NOAA's own 100 reference values
// (vendor/wmm/WMM2025_TestValues.txt), plus its refusal rules.
// ------------------------------------------------------------------------------

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <Aetherion/Environment/WorldMagneticModel.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>

using namespace Aetherion::Environment;
using Catch::Matchers::WithinAbs;

TEST_CASE("WMM reproduces every NOAA reference value", "[wmm]")
{
    std::ifstream file(AETHERION_WMM_TEST_VALUES);
    REQUIRE(file.is_open());

    int points = 0;
    double worst_nT = 0.0;
    std::string line;
    while (std::getline(file, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream in(line);
        double year{}, alt_km{}, lat{}, lon{}, dec{}, inc{}, h{}, x{}, y{}, z{}, f{};
        if (!(in >> year >> alt_km >> lat >> lon >> dec >> inc >> h >> x >> y >> z >> f))
            continue;
        const Eigen::Vector3d b = WorldMagneticField_NED_nT(lat, lon, alt_km * 1000.0, year);
        worst_nT = std::max(worst_nT, (b - Eigen::Vector3d(x, y, z)).cwiseAbs().maxCoeff());
        ++points;
    }
    // NOAA ships exactly 100 points; reading none must not pass.
    CHECK(points == 100);
    CHECK(worst_nT < 0.01);
}

TEST_CASE("WMM declination at the F-16 trim point", "[wmm]")
{
    const Eigen::Vector3d b = WorldMagneticField_NED_nT(36.0, -75.7, 3052.0, 2026.75);
    CHECK_THAT(std::atan2(b.y(), b.x()) * 180.0 / std::numbers::pi, WithinAbs(-10.985, 0.05));
    CHECK_THAT(b.norm(), WithinAbs(48350.0, 100.0));
}

TEST_CASE("WMM refuses what it cannot evaluate", "[wmm]")
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    CHECK(WorldMagneticModelCovers(kWmmValidFromYear));
    CHECK(WorldMagneticModelCovers(kWmmValidUntilYear));
    CHECK_FALSE(WorldMagneticModelCovers(kWmmValidUntilYear + 0.001));
    CHECK_FALSE(WorldMagneticModelCovers(nan));

    CHECK_THROWS_AS(WorldMagneticField_NED_nT(36.0, -75.7, 0.0, 2031.0), std::domain_error);
    CHECK_THROWS_AS(WorldMagneticField_NED_nT(36.0, -75.7, 0.0, 2024.9), std::domain_error);
    CHECK_THROWS_AS(WorldMagneticField_NED_nT(nan, 0.0, 0.0, 2026.0), std::domain_error);
    CHECK_THROWS_AS(WorldMagneticField_NED_nT(0.0, nan, 0.0, 2026.0), std::domain_error);
    CHECK_THROWS_AS(WorldMagneticField_NED_nT(0.0, 0.0, nan, 2026.0), std::domain_error);
    CHECK_THROWS_AS(WorldMagneticField_NED_nT(91.0, 0.0, 0.0, 2026.0), std::domain_error);
    CHECK_THROWS_AS(WorldMagneticField_NED_nT(90.0, 0.0, 0.0, 2026.0), std::domain_error);
    CHECK_THROWS_AS(WorldMagneticField_NED_nT(-90.0, 0.0, 0.0, 2026.0), std::domain_error);
    CHECK_NOTHROW(WorldMagneticField_NED_nT(89.0, 0.0, 0.0, 2026.0));
}

TEST_CASE("WMM field weakens with altitude", "[wmm]")
{
    double previous = std::numeric_limits<double>::infinity();
    for (const double alt_m : { 0.0, 10'000.0, 50'000.0, 120'000.0, 236'000.0 })
    {
        const double f = WorldMagneticField_NED_nT(0.0, 0.0, alt_m, 2026.75).norm();
        CHECK(f < previous);
        previous = f;
    }
}

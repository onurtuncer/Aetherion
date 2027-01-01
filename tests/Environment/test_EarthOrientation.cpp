// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// test_EarthOrientation.cpp
//
// Reference values: tests/Environment/data/earth_orientation_reference.py (ERFA).
// ------------------------------------------------------------------------------

#include <Aetherion/Environment/EarthOrientation.h>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>

#include <chrono>
#include <cmath>
#include <numbers>

using namespace Aetherion::Environment;
using namespace std::chrono;

namespace {

    Eigen::Matrix3d ecefFromJ2000(const EarthOrientation& e, double t = 0.0)
    {
        return e.fixedFromPole *
               Eigen::AngleAxisd(-(e.angle_rad + (e.rate_rad_s * t)), Eigen::Vector3d::UnitZ()).toRotationMatrix() *
               e.poleFromInertial;
    }

    /// Arc seconds between two orientations.
    double angle(const Eigen::Matrix3d& a, const Eigen::Matrix3d& b)
    {
        return (a - b).norm() / std::numbers::sqrt2 * 648000.0 / std::numbers::pi;
    }

} // namespace

TEST_CASE("ComputeEarthOrientation: the matrix of ERFA at three times", "[orientation]")
{
    struct Case
    {
        sys_time<milliseconds> utc;
        int leap;
        EarthOrientationParameters observed;
        Eigen::Matrix3d expected;
    };
    Eigen::Matrix3d nasa, later, before;
    nasa << 5.2206315299466843e-01, 8.5290671943613017e-01, -4.3843581449856157e-04, //
        -8.5290647783712981e-01, 5.2206333569898444e-01, 6.4310365467999577e-04,     //
        7.7739869217752125e-04, 3.8204024636942730e-05, 9.9999969709581704e-01;
    later << -3.4673283967941321e-01, -9.3796347969630722e-01, 9.2121867417025067e-04, //
        9.3796044278176549e-01, -3.4673406154133884e-01, -2.3871203743679936e-03,      //
        2.5584496252589331e-03, 3.6373649462430076e-05, 9.9999672650087834e-01;
    before << -1.9176223577421289e-01, 9.8144135644273534e-01, -3.2984044409526254e-04, //
        -9.8143945647603570e-01, -1.9176251375480000e-01, -1.9317325031114334e-03,      //
        -1.9591332008359135e-03, -4.6714917537676954e-05, 9.9999807980556521e-01;

    for (const Case& c : { Case{ sys_days{ year{ 2007 } / 11 / 20 }, 33, { -0.469, 0.1, 0.2 }, nasa },
             Case{ sys_days{ year{ 2026 } / 3 / 2 } + 6h + 250ms, 37, { 0.1, 0.15, 0.35 }, later },
             // Before J2000, and UT1 already on the next day.
             Case{ sys_days{ year{ 1980 } / 1 / 1 } + 86399500ms, 19, { 0.5, -0.1, 0.2 }, before } }) {
        const auto e = ComputeEarthOrientation(c.utc, c.leap, c.observed);
        CAPTURE(year_month_day{ floor<days>(c.utc) });
        CHECK(angle(ecefFromJ2000(e), c.expected) < 1e-8);
        CHECK((e.angle_rad >= 0.0 && e.angle_rad < 2.0 * std::numbers::pi));
        CHECK((e.poleFromInertial * e.poleFromInertial.transpose() - Eigen::Matrix3d::Identity()).norm() < 1e-14);
    }
}

TEST_CASE("ComputeEarthOrientation: one turn at a constant rate stays close to the models", "[orientation]")
{
    // The matrix of the start is held and the angle runs on. The rate must be the one against
    // inertial space: the rate of sidereal time is off by 0.04 arc seconds after 8 h.
    const sys_time<milliseconds> start = sys_days{ year{ 2007 } / 11 / 20 };
    const auto e = ComputeEarthOrientation(start, 33);
    const auto after = [&](hours h) {
        return angle(ecefFromJ2000(e, duration<double>(h).count()), ecefFromJ2000(ComputeEarthOrientation(start + h, 33)));
    };
    CHECK(after(8h) < 0.01);
    CHECK(after(24h) < 0.04);
}

TEST_CASE("ComputeEarthOrientation: each observed parameter does its own part", "[orientation]")
{
    const sys_time<milliseconds> utc = sys_days{ year{ 2007 } / 11 / 20 };
    const auto plain = ComputeEarthOrientation(utc, 33);
    CHECK(plain.fixedFromPole == Eigen::Matrix3d::Identity());

    const auto ut1 = ComputeEarthOrientation(utc, 33, { .ut1MinusUtc_s = 0.5 });
    CHECK(std::abs(ut1.angle_rad - plain.angle_rad - (0.5 * plain.rate_rad_s)) < 1e-11);
    CHECK(ut1.poleFromInertial == plain.poleFromInertial);

    // The pole moves along Greenwich by x and along 90 degrees west by y.
    const double arcsec = std::numbers::pi / 648000.0;
    const Eigen::Vector3d pole = ComputeEarthOrientation(utc, 33, { .poleX_arcsec = 0.3, .poleY_arcsec = 0.2 }).fixedFromPole.col(2);
    CHECK((pole - Eigen::Vector3d(0.3 * arcsec, -0.2 * arcsec, 1.0)).norm() < 1e-11);
}

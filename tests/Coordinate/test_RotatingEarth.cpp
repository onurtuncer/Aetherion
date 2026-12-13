// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

// ADR-0002: Coordinate/RotatingEarth.h against independent references.

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>

#include <Aetherion/Coordinate/RotatingEarth.h>

namespace C = Aetherion::Coordinate;
using V = C::Vec3<double>;
using Catch::Approx;

namespace {
    constexpr double kOmegaE = Aetherion::Environment::WGS84::kRotationRate_rad_s;

    V cross(const V& a, const V& b)
    {
        return { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };
    }
    void requireNear(const V& a, const V& b, double tol)
    {
        for (int i = 0; i < 3; ++i) REQUIRE(a[i] == Approx(b[i]).margin(tol));
    }
} // namespace

TEST_CASE("RotatingEarth - omega_E is +Z at the WGS-84 rate", "[adr0002][rotating_earth]")
{
    const V w = C::EarthRotationVector<double>();
    REQUIRE(w[0] == 0.0);
    REQUIRE(w[1] == 0.0);
    REQUIRE(w[2] == kOmegaE);
}

TEST_CASE("RotatingEarth - EarthSurfaceVelocity equals omega x r", "[adr0002][rotating_earth]")
{
    const V w = C::EarthRotationVector<double>();
    for (const V& r : { V{ 6.378137e6, 0, 0 }, V{ 0, 6.378137e6, 0 }, V{ 0, 0, 6.356752e6 },
             V{ 4.1e6, -3.9e6, 3.0e6 }, V{ -2.0e6, 1.0e6, -5.5e6 } })
        requireNear(C::EarthSurfaceVelocity<double>(r), cross(w, r), 1e-9);

    // Equator: about 465 m/s eastward; on the axis: zero.
    const V v_eq = C::EarthSurfaceVelocity<double>(V{ 6.378137e6, 0, 0 });
    REQUIRE(v_eq[1] == Approx(465.1).margin(0.1));
    requireNear(C::EarthSurfaceVelocity<double>(V{ 0, 0, 6.356752e6 }), V{ 0, 0, 0 }, 0.0);
}

TEST_CASE("RotatingEarth - transport agrees with a finite-difference derivative", "[adr0002][rotating_earth]")
{
    // A point moving in the Earth frame: r_E(t) = r0 + v_E t (short arc), theta(t) = theta0 + omega t.
    const double theta0 = 0.9, dt = 0.25;
    const V r0{ 6.5e6, 1.1e6, 2.0e6 }, vE{ 120.0, -80.0, 40.0 };
    auto r_eci_at = [&](double t) {
        const V r_e{ r0[0] + vE[0] * t, r0[1] + vE[1] * t, r0[2] + vE[2] * t };
        return C::ECEFToECI(r_e, theta0 + kOmegaE * t);
    };
    const V rp = r_eci_at(dt), rm = r_eci_at(-dt);
    const V v_fd{ (rp[0] - rm[0]) / (2 * dt), (rp[1] - rm[1]) / (2 * dt), (rp[2] - rm[2]) / (2 * dt) };

    const V r_eci0 = r_eci_at(0.0);
    requireNear(C::InertialVelocityFromECEFRelative<double>(vE, r_eci0, theta0), v_fd, 1e-7);
}

TEST_CASE("RotatingEarth - the two directions are inverses", "[adr0002][rotating_earth]")
{
    for (double theta : { -2.0, 0.0, 0.7, 3.0 })
    {
        const V r_ecef{ 4.2e6, -4.1e6, 2.9e6 };
        const V v_rel{ 310.0, -45.0, 12.0 };
        const V r_eci = C::ECEFToECI(r_ecef, theta);
        const V v_eci = C::InertialVelocityFromECEFRelative<double>(v_rel, r_eci, theta);
        requireNear(C::ECEFRelativeVelocityFromInertial<double>(v_eci, r_ecef, theta), v_rel, 1e-9);
    }
}

TEST_CASE("RotatingEarth - at rest on the Earth is not at rest in ECI", "[adr0002][rotating_earth]")
{
    const V r_ecef = C::GeodeticToECEF(0.0, 0.3, 0.0);
    const double theta = 1.1;
    const V r_eci = C::ECEFToECI(r_ecef, theta);

    const V v_eci = C::InertialVelocityFromECEFRelative<double>(V{ 0, 0, 0 }, r_eci, theta);
    REQUIRE(std::hypot(v_eci[0], v_eci[1]) == Approx(kOmegaE * 6378137.0).epsilon(1e-9)); // ~465 m/s

    // Equivalently: at rest in ECI means moving westward relative to the ground.
    const V v_rel = C::ECEFRelativeVelocityFromInertial<double>(V{ 0, 0, 0 }, r_ecef, theta);
    REQUIRE(std::hypot(v_rel[0], v_rel[1]) == Approx(kOmegaE * 6378137.0).epsilon(1e-9));
}

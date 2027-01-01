// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// SolarRadiation.h -- pressure of sunlight and the shadow of the Earth
// (ADR-0021).
// ------------------------------------------------------------------------------

#pragma once

#include <Aetherion/Environment/Gravity.h> // Vec3
#include <Aetherion/Environment/WGS84.h>
#include <Aetherion/Environment/detail/MathWrappers.h>

#include <numbers>

namespace Aetherion::Environment {

    /// @brief Pressure of sunlight on a black surface at one astronomical unit
    ///        [N/m^2]: 1361 W/m^2 (Kopp and Lean 2011) over the speed of light.
    inline constexpr double kSolarPressure_N_m2 = 1361.0 / 299792458.0;
    inline constexpr double kAstronomicalUnit_m = 149597870700.0;
    inline constexpr double kSunRadius_m = 6.957e8; ///< IAU 2015, nominal.

    /// @brief The part of the Sun's disk that is not behind the Earth, 0 to 1.
    ///
    /// @param r  Satellite from the Earth's centre [m].
    /// @param s  Sun from the Earth's centre [m], same axes.
    ///
    /// Seen from the satellite, Sun and Earth are two disks, and the area that they
    /// share is hidden (Montenbruck and Gill, Satellite Orbits, 3.4.2). The
    /// separation of the disks is clamped to the range in which they cross, where
    /// the same formula gives all and nothing. So there is no branch, and a tape
    /// made in sunlight is right in the shadow.
    ///
    /// The Earth is a sphere of its equatorial radius, without air.
    template <class S>
    [[nodiscard]] S SunlitFraction(const Vec3<S>& r, const Vec3<S>& s)
    {
        using detail::ArcSine, detail::ArcTangent2, detail::Maximum, detail::Minimum, detail::SquareRoot;
        const auto dot = [](const Vec3<S>& a, const Vec3<S>& b) -> S { return (a[0] * b[0]) + (a[1] * b[1]) + (a[2] * b[2]); };

        const Vec3<S> d{ s[0] - r[0], s[1] - r[1], s[2] - r[2] }; // satellite to Sun
        const Vec3<S> x{ (r[1] * d[2]) - (r[2] * d[1]), (r[2] * d[0]) - (r[0] * d[2]), (r[0] * d[1]) - (r[1] * d[0]) };
        const S sun = ArcSine(S(kSunRadius_m / SquareRoot(dot(d, d))));
        const S earth = ArcSine(Minimum(S(WGS84::kSemiMajorAxis_m / SquareRoot(dot(r, r))), S(1.0 - 1e-9)));
        const S apart = ArcTangent2(SquareRoot(S(dot(x, x) + 1.0)), S(-dot(r, d)));

        // Not quite to the ends, where the derivative of the arc cosine is infinite. It changes the result by 1e-13.
        constexpr double inside = 1e-9;
        const S larger = Maximum(sun, earth), smaller = Minimum(sun, earth);
        const S c = Minimum(Maximum(apart, S(larger - (smaller * (1.0 - inside)))), S(larger + (smaller * (1.0 - inside))));

        // Each disk is cut by the common chord. The angles of its halves come from both sides of
        // the triangle sun, earth, c, so no digits are lost when one disk is much larger.
        const S chord = SquareRoot(S((sun + earth + c) * (sun + earth - c) * (c + larger - smaller) * (c - larger + smaller)));
        const S atSun = ArcTangent2(chord, S((c * c) + ((sun - earth) * (sun + earth))));
        const S atEarth = ArcTangent2(chord, S((c * c) - ((sun - earth) * (sun + earth))));
        const S hidden = (sun * sun * atSun) + (earth * earth * atEarth) - (0.5 * chord);
        return 1.0 - (hidden / (std::numbers::pi * sun * sun));
    }

    /// @brief Force of sunlight on a sphere, for each square metre of cross-section
    ///        and a coefficient of one [N/m^2], away from the Sun.
    template <class S>
    [[nodiscard]] Vec3<S> SolarPressure(const Vec3<S>& r, const Vec3<S>& s)
    {
        const Vec3<S> d{ r[0] - s[0], r[1] - s[1], r[2] - s[2] };
        const S d2 = (d[0] * d[0]) + (d[1] * d[1]) + (d[2] * d[2]);
        const S k = (kSolarPressure_N_m2 * kAstronomicalUnit_m * kAstronomicalUnit_m) * SunlitFraction(r, s) /
                    (d2 * detail::SquareRoot(d2));
        return { k * d[0], k * d[1], k * d[2] };
    }

} // namespace Aetherion::Environment

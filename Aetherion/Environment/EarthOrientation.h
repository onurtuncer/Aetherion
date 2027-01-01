// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// EarthOrientation.h -- how the Earth is turned in J2000 axes at a UTC time
// (ADR-0019).
// ------------------------------------------------------------------------------

#pragma once

#include <Eigen/Core>

#include <chrono>

namespace Aetherion::Environment {

    /// @brief What observation adds to the models, from IERS Bulletin A or B.
    ///
    /// Zero is a fair default: UT1 - UTC is below 0.9 s, 400 m at the equator, and
    /// the pole is within 0.6 arc seconds, 20 m.
    struct EarthOrientationParameters
    {
        double ut1MinusUtc_s{ 0.0 };
        double poleX_arcsec{ 0.0 };
        double poleY_arcsec{ 0.0 };
    };

    /// @brief The orientation at one time, in the parts that a run needs.
    ///
    /// r_ecef = fixedFromPole * Rz(angle + rate * t) * poleFromInertial * r_J2000
    ///
    /// Frame contract (ADR-0002): inertial axes are the mean equator and equinox of
    /// J2000. The ICRF axes of the JPL ephemerides are 0.02 arc seconds from them.
    struct EarthOrientation
    {
        double angle_rad{ 0.0 };                                         ///< Greenwich apparent sidereal time.
        double rate_rad_s{ 0.0 };                                        ///< Against inertial space, not against the moving equinox.
        Eigen::Matrix3d poleFromInertial{ Eigen::Matrix3d::Identity() }; ///< Nutation times precession.
        Eigen::Matrix3d fixedFromPole{ Eigen::Matrix3d::Identity() };    ///< Polar motion.
    };

    /// @brief Precession (IAU 1976), nutation (IAU 1980), sidereal time (GMST 1982
    ///        with the 1994 equation of the equinoxes) and polar motion.
    ///
    /// @param utc          Civil time in UTC.
    /// @param taiMinusUtc  Leap seconds at that time: 33 from 2006, 37 from 2017.
    ///
    /// These are the models of NASA's orbital check cases. The current ones, IAU
    /// 2006/2000A, differ by 0.05 arc seconds in 2026, 1.5 m on the ground.
    [[nodiscard]] EarthOrientation ComputeEarthOrientation(std::chrono::sys_time<std::chrono::milliseconds> utc,
        int taiMinusUtc, const EarthOrientationParameters& observed = {});

} // namespace Aetherion::Environment

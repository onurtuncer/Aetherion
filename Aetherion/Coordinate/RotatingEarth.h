// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#pragma once

#include <array>

#include <Aetherion/Coordinate/InertialToLocal.h>
#include <Aetherion/Coordinate/LocalToInertial.h>
#include <Aetherion/Environment/WGS84.h>

// -----------------------------------------------------------------------------
// ADR-0002: the one place where velocity crosses the rotating Earth.
//
// ECEFToECI / ECIToECEF rotate *components* only. A velocity measured relative to
// the rotating Earth differs from the inertial velocity of the same point by the
// transport term omega_E x r, so a velocity must never be converted with the
// component rotation alone:
//
//     v_I = R_IE(theta) v_E + omega_E x r_I          (ECEF-relative -> inertial)
//     v_E = R_EI(theta) v_I - omega_E x r_E          (inertial -> ECEF-relative)
//
// with omega_E = (0, 0, kRotationRate_rad_s). The rotation axis is +Z in both
// ECI and ECEF, which is why the same vector serves either frame. theta is the
// Earth Rotation Angle used by ECEFToECI; it is passed in, not derived here
// (there is no epoch model yet, see doc/adr/0002-inventory.rst).
//
// All functions are scalar generic (double, CppAD::AD<double>, ...). They take
// and return std::array triples like the rest of Aetherion/Coordinate.
// -----------------------------------------------------------------------------

namespace Aetherion::Coordinate {

    /// Earth angular velocity omega_E [rad/s], components in ECI (equally in ECEF).
    template <class Scalar>
    inline Vec3<Scalar> EarthRotationVector()
    {
        return { Scalar(0), Scalar(0), Scalar(Environment::WGS84::kRotationRate_rad_s) };
    }

    /// omega_E x r [m/s] for a position r given in ECI components (or ECEF components:
    /// the result is then in the same frame). Accepts any indexable triple, so Eigen
    /// column vectors can be passed without copying.
    template <class Scalar, class Vector>
    inline Vec3<Scalar> EarthSurfaceVelocity(const Vector& r)
    {
        const Scalar w = Scalar(Environment::WGS84::kRotationRate_rad_s);
        return { -w * r[1], w * r[0], Scalar(0) };
    }

    /// Inertial velocity of a point, given its velocity relative to the rotating Earth
    /// (ECEF components) and its ECI position.
    template <class Scalar>
    inline Vec3<Scalar> InertialVelocityFromECEFRelative(const Vec3<Scalar>& v_ecef_rel,
        const Vec3<Scalar>& r_eci,
        const Scalar& theta_era)
    {
        const Vec3<Scalar> v_rot = ECEFToECI(v_ecef_rel, theta_era);
        const Vec3<Scalar> w_x_r = EarthSurfaceVelocity<Scalar>(r_eci);
        return { v_rot[0] + w_x_r[0], v_rot[1] + w_x_r[1], v_rot[2] + w_x_r[2] };
    }

    /// Velocity relative to the rotating Earth (ECEF components), given the inertial
    /// velocity (ECI components) and the ECEF position.
    template <class Scalar>
    inline Vec3<Scalar> ECEFRelativeVelocityFromInertial(const Vec3<Scalar>& v_eci,
        const Vec3<Scalar>& r_ecef,
        const Scalar& theta_era)
    {
        const Vec3<Scalar> v_rot = ECIToECEF(v_eci, theta_era);
        const Vec3<Scalar> w_x_r = EarthSurfaceVelocity<Scalar>(r_ecef);
        return { v_rot[0] - w_x_r[0], v_rot[1] - w_x_r[1], v_rot[2] - w_x_r[2] };
    }

} // namespace Aetherion::Coordinate

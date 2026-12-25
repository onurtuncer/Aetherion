// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// WorldMagneticModel.h
//
// The Earth's magnetic field from the World Magnetic Model, degree and order 12.
//
// The coefficients are generated from NOAA's own file (vendor/wmm/WMM.COF) by
// tools/wmm/generate_wmm_coefficients.py; nothing is transcribed by hand.
//
// Ported from Hemerion's implementation and released here under MIT by its
// copyright holder.
//
// Reference: NOAA NCEI Geomagnetic Modeling Team; British Geological Survey.
//            2024: World Magnetic Model 2025.
// ------------------------------------------------------------------------------

#pragma once

#include <Eigen/Core>

#include <Aetherion/Environment/detail/WmmCoefficients.h>

namespace Aetherion::Environment {

    /// First date the model is valid for [decimal year].
    inline constexpr double kWmmValidFromYear = detail::wmm::kEpochYear;

    /// Last date the model is valid for [decimal year].
    inline constexpr double kWmmValidUntilYear = detail::wmm::kValidUntilYear;

    /// @brief Whether a date lies in the model's validity window.
    ///
    /// The secular variation is a straight line fitted over five years, so the
    /// model is refused outside the window and never extrapolated.
    [[nodiscard]] bool WorldMagneticModelCovers(double decimal_year) noexcept;

    /// @brief Magnetic field of the Earth in the local geodetic NED frame [nT].
    ///
    /// Truth for a magnetometer model, not a sensor model. For body axes, rotate
    /// with the plant's own attitude: @f$ B_B = R_{BN} B_N @f$. One gauss is
    /// 1e5 nT and one microtesla is 1e3 nT.
    ///
    /// Double precision only: the field drives no dynamics, so no derivative of
    /// it is needed (ADR-0004).
    ///
    /// @param latitude_deg  Geodetic latitude [deg], strictly between -90 and 90.
    ///                      The east component is singular at the poles.
    /// @param longitude_deg Longitude [deg], east positive.
    /// @param altitude_m    Height above the WGS-84 ellipsoid [m].
    /// @param decimal_year  Date [decimal year], e.g. 2026.75.
    /// @return Field (north, east, down) [nT].
    /// @throws std::domain_error if the date is outside the validity window, an
    ///         argument is not finite, or the position is at or beyond a pole.
    [[nodiscard]] Eigen::Vector3d WorldMagneticField_NED_nT(double latitude_deg, double longitude_deg,
        double altitude_m, double decimal_year);

} // namespace Aetherion::Environment

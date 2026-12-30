// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// Truth in the shape of measurements (ADR-0008, "ideal"): units and frames
// only. It is not a sensor model and no result obtained with it says anything
// about sensor errors. The dither exists because PX4 rejects a sensor whose
// value repeats, to 1e-6, for more than 100 samples.

#pragma once

#include "HilEncoder.h"
#include "MeasurementContract.h"

#include <array>
#include <cstdint>
#include <random>

namespace Aetherion::Px4Bridge {

    /// @brief The World Magnetic Model's field at the vehicle, body axes [uT].
    /// @param decimal_year Date, e.g. 2026.75.
    [[nodiscard]] std::array<double, 3> magneticField_body_uT(const Truth& truth, double decimal_year);

    class IdealProjection final
    {
    public:
        /// Half widths of the uniform dither: a few times the resolution of the
        /// 32-bit field each value travels in.
        static constexpr double kAccelerometerDither_m_s2 = 2e-5;
        static constexpr double kGyroDither_rad_s = 5e-6;
        static constexpr double kPressureDither_Pa = 0.05;
        static constexpr double kMagnetometerDither_uT = 1e-3;

        /// @param decimal_year Date of the magnetic field, e.g. 2026.75.
        /// @param step_s       Length of one step [s].
        IdealProjection(std::uint32_t seed, double decimal_year, double step_s);

        /// @brief All channels after step @p k: IMU every step, barometer,
        ///        magnetometer and airspeed every 5th, GNSS every 25th.
        const Measurements& sample(long k, const Truth& truth);
        [[nodiscard]] const Measurements& current() const noexcept { return m_now; }

    private:
        double dither(double halfWidth);

        std::mt19937 m_random;
        double m_year;
        double m_step_s;
        Measurements m_now;
    };

} // namespace Aetherion::Px4Bridge

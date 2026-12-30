// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// The one place where measurements and truth become HIL messages (ADR-0002,
// ADR-0008). Conversions: doc/px4_measurement_contract.rst.

#pragma once

#include "MavlinkHil.h"
#include "MeasurementContract.h"

#include <cstdint>
#include <stdexcept>

namespace Aetherion::Px4Bridge {

    /// @brief A value does not fit its message field. The run must end.
    struct FieldRangeError : std::range_error
    {
        using std::range_error::range_error;
    };

    /// @brief Plant truth used for HIL_STATE_QUATERNION and the ideal channels.
    struct Truth
    {
        double latitude_deg{ 0.0 };
        double longitude_deg{ 0.0 };
        double altitude_m{ 0.0 };
        double yaw_rad{ 0.0 };
        double pitch_rad{ 0.0 };
        double roll_rad{ 0.0 };
        Vec3 bodyRate_rad_s{};
        Vec3 velocityNED_m_s{};
        Vec3 specificForce_m_s2{};
        double staticPressure_Pa{ 0.0 };
        double temperature_K{ 0.0 };
        double dynamicPressure_Pa{ 0.0 };
        double trueAirspeed_m_s{ 0.0 };
    };

    /// @brief Quaternion (w, x, y, z) of the rotation body to NED from Euler angles 3-2-1.
    [[nodiscard]] std::array<double, 4> quaternionBodyToNED(double yaw_rad, double pitch_rad, double roll_rad);

    /// @brief HIL_SENSOR for the step at @p time_usec. Only fresh channels are flagged.
    /// @throws FieldRangeError for a value that is not finite.
    [[nodiscard]] mavlink_hil_sensor_t encodeSensor(std::uint64_t time_usec, const Measurements& m, const Fresh& fresh);

    /// @brief HIL_GPS for a fix. Accuracies are in centimetres, as PX4 v1.18 reads them.
    [[nodiscard]] mavlink_hil_gps_t encodeGps(const GnssSample& fix);

    /// @brief HIL_STATE_QUATERNION. PX4 only logs it.
    [[nodiscard]] mavlink_hil_state_quaternion_t encodeState(std::uint64_t time_usec, const Truth& truth);

    /// @brief The bytes of one step. HIL_SENSOR comes first: it sets PX4's clock,
    ///        by which PX4 stamps the fix and the truth that follow.
    [[nodiscard]] Bytes encodeStep(std::uint64_t time_usec, const Measurements& m, const Fresh& fresh, const Truth& truth);

} // namespace Aetherion::Px4Bridge

// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include "IdealProjection.h"

#include <Aetherion/Environment/WorldMagneticModel.h>

#include <Eigen/Geometry>

namespace Aetherion::Px4Bridge {

    IdealProjection::IdealProjection(std::uint32_t seed, double decimal_year, double step_s)
        : m_random(seed)
        , m_year(decimal_year)
        , m_step_s(step_s)
        , m_now{ ImuSample{}, BaroSample{}, GnssSample{}, MagSample{}, DiffPressureSample{} }
    {
    }

    // Written out rather than std::uniform_real_distribution, whose sequence depends on the standard library.
    double IdealProjection::dither(double halfWidth)
    {
        return halfWidth * (2.0 * (static_cast<double>(m_random()) / 4294967296.0) - 1.0);
    }

    std::array<double, 3> magneticField_body_uT(const Truth& truth, double decimal_year)
    {
        const Eigen::Vector3d ned_uT = 1e-3 * Environment::WorldMagneticField_NED_nT(truth.latitude_deg,
                                                  truth.longitude_deg, truth.altitude_m, decimal_year);
        const auto q = quaternionBodyToNED(truth.yaw_rad, truth.pitch_rad, truth.roll_rad);
        const Eigen::Vector3d body_uT = Eigen::Quaterniond(q[0], q[1], q[2], q[3]).conjugate() * ned_uT;
        return { body_uT.x(), body_uT.y(), body_uT.z() };
    }

    const Measurements& IdealProjection::sample(long k, const Truth& truth)
    {
        const double t = static_cast<double>(k) * m_step_s;
        auto& imu = *m_now.imu;
        ++imu.count;
        imu.t_s = t;
        for (std::size_t i = 0; i < 3; ++i) {
            imu.specificForce_m_s2[i] = truth.specificForce_m_s2[i] + dither(kAccelerometerDither_m_s2);
            imu.bodyRate_rad_s[i] = truth.bodyRate_rad_s[i] + dither(kGyroDither_rad_s);
        }
        if (k % 5 == 0) {
            auto& baro = *m_now.baro;
            baro = { baro.count + 1, t, truth.staticPressure_Pa + dither(kPressureDither_Pa),
                truth.temperature_K - 273.15 };
            auto& diffp = *m_now.diffp;
            diffp = { diffp.count + 1, t, truth.dynamicPressure_Pa + dither(kPressureDither_Pa) };

            const auto body_uT = magneticField_body_uT(truth, m_year);
            auto& mag = *m_now.mag;
            ++mag.count;
            mag.t_s = t;
            for (std::size_t i = 0; i < 3; ++i)
                mag.field_uT[i] = body_uT[i] + dither(kMagnetometerDither_uT);
        }
        if (k % 25 == 0) {
            auto& gnss = *m_now.gnss;
            // The accuracies are those of a good receiver. PX4 weighs the fix by them.
            gnss = { gnss.count + 1, t, 3, truth.latitude_deg, truth.longitude_deg, truth.altitude_m,
                truth.velocityNED_m_s, 0.9, 1.5, 0.05 };
        }
        return m_now;
    }

} // namespace Aetherion::Px4Bridge

// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include "HilEncoder.h"

#include <cmath>
#include <format>
#include <limits>

namespace Aetherion::Px4Bridge {

    namespace {

        constexpr double kStandardGravity_m_s2 = 9.80665; // definition of the milli-g of MAVLink
        constexpr double kSeaLevelPressure_Pa = 101325.0;
        constexpr double kSeaLevelDensity_kg_m3 = 1.225;

        // Bits of HIL_SENSOR.fields_updated (HIL_SENSOR_UPDATED_FLAGS).
        constexpr std::uint32_t kAccelerometer = 0x007;
        constexpr std::uint32_t kGyro = 0x038;
        constexpr std::uint32_t kMagnetometer = 0x1C0;
        constexpr std::uint32_t kAbsolutePressure = 0x200;
        constexpr std::uint32_t kDifferentialPressure = 0x400;
        constexpr std::uint32_t kPressureAltitude = 0x800;
        constexpr std::uint32_t kTemperature = 0x1000;

        /// value * scale, rounded, in the integer type of the field.
        template <class Int>
        Int fit(double value, double scale, const char* field)
        {
            const double scaled = std::round(value * scale);
            // Every limit used here is exact in double: the widest type is 32 bits.
            if (!(scaled >= static_cast<double>(std::numeric_limits<Int>::min()) &&
                    scaled <= static_cast<double>(std::numeric_limits<Int>::max())))
                throw FieldRangeError(std::format("{} does not fit the MAVLink field '{}'", value, field));
            return static_cast<Int>(scaled);
        }

        /// An accuracy or speed whose largest value means "unknown" on the wire.
        std::uint16_t fitKnown(double value, double scale, const char* field)
        {
            const auto n = fit<std::uint16_t>(value, scale, field);
            if (n == std::numeric_limits<std::uint16_t>::max())
                throw FieldRangeError(std::format("{} does not fit the MAVLink field '{}'", value, field));
            return n;
        }

        float real(double value, const char* field)
        {
            const auto f = static_cast<float>(value);
            if (!std::isfinite(f)) throw FieldRangeError(std::format("{} in the MAVLink field '{}'", value, field));
            return f;
        }

        template <class Message, class Encode>
        void append(Bytes& out, const Message& m, Encode encode)
        {
            mavlink_message_t packed{};
            encode(kSystemId, kComponentId, &packed, &m);
            appendMessage(out, packed);
        }

    } // namespace

    std::array<double, 4> quaternionBodyToNED(double yaw_rad, double pitch_rad, double roll_rad)
    {
        const double cy = std::cos(0.5 * yaw_rad), sy = std::sin(0.5 * yaw_rad);
        const double cp = std::cos(0.5 * pitch_rad), sp = std::sin(0.5 * pitch_rad);
        const double cr = std::cos(0.5 * roll_rad), sr = std::sin(0.5 * roll_rad);
        return { cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy };
    }

    mavlink_hil_sensor_t encodeSensor(std::uint64_t time_usec, const Measurements& m, const Fresh& fresh)
    {
        mavlink_hil_sensor_t s{};
        s.time_usec = time_usec;
        s.id = 0; // PX4 takes its clock from sensor 0
        if (m.imu) {
            s.xacc = real(m.imu->specificForce_m_s2[0], "xacc");
            s.yacc = real(m.imu->specificForce_m_s2[1], "yacc");
            s.zacc = real(m.imu->specificForce_m_s2[2], "zacc");
            s.xgyro = real(m.imu->bodyRate_rad_s[0], "xgyro");
            s.ygyro = real(m.imu->bodyRate_rad_s[1], "ygyro");
            s.zgyro = real(m.imu->bodyRate_rad_s[2], "zgyro");
            if (fresh.imu) s.fields_updated |= kAccelerometer | kGyro;
        }
        if (m.mag) { // uT to gauss
            s.xmag = real(m.mag->field_uT[0] * 0.01, "xmag");
            s.ymag = real(m.mag->field_uT[1] * 0.01, "ymag");
            s.zmag = real(m.mag->field_uT[2] * 0.01, "zmag");
            if (fresh.mag) s.fields_updated |= kMagnetometer;
        }
        if (m.baro) { // Pa to hPa
            s.abs_pressure = real(m.baro->pressure_Pa * 0.01, "abs_pressure");
            // ISO 2533 troposphere. PX4 uses the pressure and ignores this field.
            s.pressure_alt = real(
                44330.77 * (1.0 - std::pow(m.baro->pressure_Pa / kSeaLevelPressure_Pa, 0.190263)), "pressure_alt");
            s.temperature = real(m.baro->temperature_C, "temperature");
            if (fresh.baro) s.fields_updated |= kAbsolutePressure | kPressureAltitude | kTemperature;
        }
        if (m.diffp) {
            s.diff_pressure = real(m.diffp->pressure_Pa * 0.01, "diff_pressure");
            if (fresh.diffp) s.fields_updated |= kDifferentialPressure;
        }
        return s;
    }

    mavlink_hil_gps_t encodeGps(const GnssSample& fix)
    {
        mavlink_hil_gps_t g{};
        g.time_usec = static_cast<std::uint64_t>(fit<std::uint32_t>(fix.t_s, 1e3, "time_usec")) * 1000;
        g.fix_type = fit<std::uint8_t>(fix.fixType, 1.0, "fix_type");
        g.lat = fit<std::int32_t>(fix.latitude_deg, 1e7, "lat");
        g.lon = fit<std::int32_t>(fix.longitude_deg, 1e7, "lon");
        g.alt = fit<std::int32_t>(fix.altitude_m, 1e3, "alt");
        g.eph = fitKnown(fix.horizontalAccuracy_m, 1e2, "eph");
        g.epv = fitKnown(fix.verticalAccuracy_m, 1e2, "epv");
        const auto& v = fix.velocityNED_m_s;
        g.vn = fit<std::int16_t>(v[0], 1e2, "vn");
        g.ve = fit<std::int16_t>(v[1], 1e2, "ve");
        g.vd = fit<std::int16_t>(v[2], 1e2, "vd");
        g.vel = fitKnown(std::hypot(v[0], v[1]), 1e2, "vel");
        g.cog = std::numeric_limits<std::uint16_t>::max();               // unknown
        g.satellites_visible = std::numeric_limits<std::uint8_t>::max(); // unknown: the contract has no such port
        return g;
    }

    mavlink_hil_state_quaternion_t encodeState(std::uint64_t time_usec, const Truth& t)
    {
        mavlink_hil_state_quaternion_t s{};
        s.time_usec = time_usec;
        const auto q = quaternionBodyToNED(t.yaw_rad, t.pitch_rad, t.roll_rad);
        for (std::size_t k = 0; k < 4; ++k) s.attitude_quaternion[k] = real(q[k], "attitude_quaternion");
        s.rollspeed = real(t.bodyRate_rad_s[0], "rollspeed");
        s.pitchspeed = real(t.bodyRate_rad_s[1], "pitchspeed");
        s.yawspeed = real(t.bodyRate_rad_s[2], "yawspeed");
        s.lat = fit<std::int32_t>(t.latitude_deg, 1e7, "lat");
        s.lon = fit<std::int32_t>(t.longitude_deg, 1e7, "lon");
        s.alt = fit<std::int32_t>(t.altitude_m, 1e3, "alt");
        s.vx = fit<std::int16_t>(t.velocityNED_m_s[0], 1e2, "vx");
        s.vy = fit<std::int16_t>(t.velocityNED_m_s[1], 1e2, "vy");
        s.vz = fit<std::int16_t>(t.velocityNED_m_s[2], 1e2, "vz");
        // What PX4 computes from the ideal differential pressure: equivalent airspeed.
        const double eas = std::sqrt(2.0 * t.dynamicPressure_Pa / kSeaLevelDensity_kg_m3);
        s.ind_airspeed = fit<std::uint16_t>(eas, 1e2, "ind_airspeed");
        s.true_airspeed = fit<std::uint16_t>(t.trueAirspeed_m_s, 1e2, "true_airspeed");
        s.xacc = fit<std::int16_t>(t.specificForce_m_s2[0], 1e3 / kStandardGravity_m_s2, "xacc");
        s.yacc = fit<std::int16_t>(t.specificForce_m_s2[1], 1e3 / kStandardGravity_m_s2, "yacc");
        s.zacc = fit<std::int16_t>(t.specificForce_m_s2[2], 1e3 / kStandardGravity_m_s2, "zacc");
        return s;
    }

    Bytes encodeStep(std::uint64_t time_usec, const Measurements& m, const Fresh& fresh, const Truth& truth)
    {
        Bytes out;
        append(out, encodeSensor(time_usec, m, fresh), mavlink_msg_hil_sensor_encode);
        if (m.gnss && fresh.gnss) append(out, encodeGps(*m.gnss), mavlink_msg_hil_gps_encode);
        append(out, encodeState(time_usec, truth), mavlink_msg_hil_state_quaternion_encode);
        return out;
    }

} // namespace Aetherion::Px4Bridge

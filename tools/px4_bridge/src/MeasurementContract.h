// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// Version 1 of the PX4 measurement port contract
// (interfaces/px4_measurement_v1.json, doc/px4_measurement_contract.rst): what
// a decoder FMU publishes and the rules the bridge holds it to.

#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace Aetherion::Px4Bridge {

    inline constexpr int kContractVersion = 1;

    /// @brief A measurement source broke the contract, at startup or in a step.
    struct ContractError : std::runtime_error
    {
        using std::runtime_error::runtime_error;
    };

    enum class PortType : std::uint8_t
    {
        Integer,
        Real
    };

    struct ContractPort
    {
        const char* channel;
        const char* name;
        PortType type;
        const char* unit;
    };

    /// @brief Every port of version 1, in the order of the interface file.
    [[nodiscard]] const std::vector<ContractPort>& contractPorts();

    using Vec3 = std::array<double, 3>;

    struct ImuSample
    {
        int count{ 0 };
        double t_s{ 0.0 };
        Vec3 specificForce_m_s2{};
        Vec3 bodyRate_rad_s{};
    };
    struct BaroSample
    {
        int count{ 0 };
        double t_s{ 0.0 };
        double pressure_Pa{ 0.0 };
        double temperature_C{ 0.0 };
    };
    struct GnssSample
    {
        int count{ 0 };
        double t_s{ 0.0 };
        int fixType{ 0 };
        double latitude_deg{ 0.0 };
        double longitude_deg{ 0.0 };
        double altitude_m{ 0.0 };
        Vec3 velocityNED_m_s{};
        double horizontalAccuracy_m{ 0.0 };
        double verticalAccuracy_m{ 0.0 };
        double speedAccuracy_m_s{ 0.0 };
    };
    struct MagSample
    {
        int count{ 0 };
        double t_s{ 0.0 };
        Vec3 field_uT{};
    };
    struct DiffPressureSample
    {
        int count{ 0 };
        double t_s{ 0.0 };
        double pressure_Pa{ 0.0 };
    };

    /// @brief All channels after one step. An absent channel is empty.
    struct Measurements
    {
        std::optional<ImuSample> imu;
        std::optional<BaroSample> baro;
        std::optional<GnssSample> gnss;
        std::optional<MagSample> mag;
        std::optional<DiffPressureSample> diffp;
    };

    /// @brief Reads one decoder's ports. The constructor checks them.
    class MeasurementPorts final
    {
    public:
        struct Source
        {
            std::map<std::string, PortType> ports; ///< Everything it publishes; other names are ignored.
            std::function<int(const std::string&)> integer;
            std::function<double(const std::string&)> real;
        };

        /// @throws ContractError for a missing or unknown version, a partial
        ///         channel, or a port of the wrong type.
        explicit MeasurementPorts(Source source);

        [[nodiscard]] bool has(const std::string& channel) const;
        [[nodiscard]] Measurements read() const;

    private:
        Source m_source;
        std::vector<std::string> m_channels;
    };

    /// @brief Channels with a new sample.
    struct Fresh
    {
        bool imu{ false }, baro{ false }, gnss{ false }, mag{ false }, diffp{ false };
    };

    /// @brief Follows the sample counts from step to step.
    class SampleTracker final
    {
    public:
        /// @param initial The outputs after initialisation. Their samples are not new.
        explicit SampleTracker(const Measurements& initial);

        /// @throws ContractError if the IMU count does not rise by exactly one,
        ///         a count falls, or a channel appears or disappears.
        Fresh update(const Measurements& now);

        /// @brief Samples skipped per channel, other than the IMU.
        [[nodiscard]] const std::map<std::string, long>& missed() const noexcept { return m_missed; }

    private:
        std::map<std::string, std::optional<int>> m_counts;
        std::map<std::string, long> m_missed;
    };

} // namespace Aetherion::Px4Bridge

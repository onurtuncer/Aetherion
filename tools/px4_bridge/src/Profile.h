// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// Vehicle profile (JSON): the FMUs, their connections, the actuator map and
// the source of every measurement channel (ADR-0008). Format:
// doc/px4_bridge.rst.

#pragma once

#include "ActuatorMap.h"

#include <cstdint>
#include <filesystem>
#include <map>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace Aetherion::Px4Bridge {

    using ParameterValue = std::variant<bool, double, std::string>;
    using Parameters = std::map<std::string, ParameterValue>;

    /// Where an input gets its value: scale * port + offset. Only a Real port
    /// may have a scale or an offset.
    struct InputSource
    {
        std::string from; ///< "instance:port"
        double scale{ 1.0 };
        double offset{ 0.0 };

        InputSource() = default;
        InputSource(std::string port, double factor = 1.0, double shift = 0.0) // NOLINT(google-explicit-constructor)
            : from(std::move(port))
            , scale(factor)
            , offset(shift)
        {
        }
        InputSource(const char* port) // NOLINT(google-explicit-constructor)
            : from(port)
        {
        }
    };
    using Inputs = std::map<std::string, InputSource>; ///< Input port -> its source.

    struct FmuSpec
    {
        std::string name; ///< Instance name, used in connections.
        std::filesystem::path file;
        std::string minVersion; ///< Empty for no floor.
        Parameters parameters;
        Inputs inputs;        ///< Set before every step.
        Inputs initialInputs; ///< Set once, from the state at the start.
        /// Steps of the run in one step of this FMU. Above 1 it is stepped at the
        /// start of its interval, before the plant, with the values there.
        int every{ 1 };
    };

    struct Profile
    {
        std::string name;
        int px4Airframe{ 0 };
        std::vector<std::string> px4Versions; ///< Tested with, e.g. "v1.18".
        std::uint32_t step_usec{ 4000 };
        FmuSpec plant;
        std::map<std::string, std::string> truth; ///< Name of a truth value -> plant output port.
        FmuSpec hold;
        std::vector<ActuatorEntry> actuators;
        std::map<std::string, std::string> channels;                        ///< Measurement channel -> "ideal" or "fmu".
        double date{ 0.0 };                                                 ///< Of the magnetic field [decimal year].
        std::uint32_t seed{ 0 };                                            ///< Of the dither.
        std::vector<FmuSpec> sensors;                                       ///< Stepped in this order after the plant.
        std::string decoder;                                                ///< The sensor FMU that publishes the contract.
        std::map<std::string, std::map<std::string, Parameters>> scenarios; ///< Name -> instance -> parameters.
    };

    /// @brief Reads a profile. Unknown keys are errors, so a typing mistake cannot
    ///        quietly leave a default in place.
    /// @throws std::runtime_error with the file and the key.
    [[nodiscard]] Profile loadProfile(const std::filesystem::path& file);
    [[nodiscard]] Profile parseProfile(const std::string& text);

    /// @brief Adds a scenario's parameters to the FMUs it names.
    void applyScenario(Profile& profile, const std::string& scenario);

    /// @brief Names a profile's "truth" map must supply.
    [[nodiscard]] const std::vector<std::string>& truthNames();

    /// @brief True if @p version (x.y.z) is at least @p floor.
    [[nodiscard]] bool versionAtLeast(const std::string& version, const std::string& floor);

} // namespace Aetherion::Px4Bridge

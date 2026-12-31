// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// The co-simulation behind the link: plant, hold controller, sensor FMUs and
// decoder, stepped in a fixed order (ADR-0008). FMUs are loaded with ecos.

#pragma once

#include "HilEncoder.h"
#include "IdealProjection.h"
#include "Lockstep.h"
#include "Profile.h"

#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace Aetherion::Px4Bridge {

    class Fmu;

    /// Where connections may read: FMUs by instance name, and "field", the
    /// magnetic field at the vehicle, which no plant supplies.
    struct Sources
    {
        std::map<std::string, const Fmu*> fmus;
        std::map<std::string, double> field; ///< Port -> value.
    };

    /// @brief One loaded and initialised FMU.
    class Fmu final
    {
    public:
        /// @throws std::runtime_error if the file is missing, older than the
        ///         spec's floor, or lacks a parameter or input the spec names.
        Fmu(const FmuSpec& spec, const std::filesystem::path& directory);
        ~Fmu();
        Fmu(Fmu&&) = delete;
        Fmu& operator=(Fmu&&) = delete;
        Fmu(const Fmu&) = delete;
        Fmu& operator=(const Fmu&) = delete;

        [[nodiscard]] const std::string& name() const noexcept;
        [[nodiscard]] const std::string& version() const noexcept;

        [[nodiscard]] bool hasReal(const std::string& port) const;
        [[nodiscard]] bool hasInteger(const std::string& port) const;
        [[nodiscard]] std::map<std::string, PortType> ports() const;

        [[nodiscard]] double real(const std::string& port) const;
        [[nodiscard]] int integer(const std::string& port) const;
        void setReal(const std::string& port, double value);
        /// @brief Copies the inputs of the spec from @p sources (instance and port).
        void connect(const Sources& sources);
        /// @brief The same for the inputs that are set once.
        void connectInitial(const Sources& sources);
        /// @brief Steps of the run in one step of this FMU.
        [[nodiscard]] int every() const noexcept;
        void step(double t_s, double h_s);

    private:
        struct Impl;
        void copy(const Inputs& inputs, const Sources& sources);
        std::unique_ptr<Impl> m;
    };

    class Vehicle final
    {
    public:
        /// @param directory Where relative FMU paths of the profile start.
        Vehicle(const Profile& profile, const std::filesystem::path& directory);

        struct State
        {
            Truth truth;
            Measurements measurements;
            Fresh fresh;
            std::map<std::string, double> inputs; ///< What drove the plant in this step.
        };

        /// @brief Advances to the end of step @p k (from 1): hold controller or
        ///        actuator map, plant, sensor FMUs, decoder.
        /// @param controls PX4's outputs, or null for the hold controller.
        const State& step(long k, const Controls* controls);

        [[nodiscard]] const StepClock& clock() const noexcept { return m_clock; }
        [[nodiscard]] const std::map<std::string, long>& missedSamples() const noexcept { return m_tracker->missed(); }
        /// @brief Instance name -> version, for the log.
        [[nodiscard]] std::map<std::string, std::string> versions() const;
        [[nodiscard]] const Fmu& plant() const noexcept { return *m_plant; }

    private:
        [[nodiscard]] Truth readTruth() const;
        [[nodiscard]] Measurements combine() const;
        /// @brief Updates the magnetic field, if an input reads it.
        void updateField();

        Profile m_profile;
        StepClock m_clock;
        bool m_needsField{ false };
        std::unique_ptr<Fmu> m_plant, m_hold;
        std::vector<std::unique_ptr<Fmu>> m_sensors;
        Sources m_all; ///< Every FMU by its name, and the field.
        std::optional<ActuatorMap> m_actuators;
        std::optional<IdealProjection> m_ideal;
        std::optional<MeasurementPorts> m_decoder;
        std::optional<SampleTracker> m_tracker;
        State m_state;
    };

} // namespace Aetherion::Px4Bridge

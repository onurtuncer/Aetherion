// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// One run: lockstep between a vehicle and PX4, with a log.

#pragma once

#include "Lockstep.h"
#include "Vehicle.h"

#include <chrono>
#include <functional>
#include <iosfwd>

namespace Aetherion::Px4Bridge {

    struct RunOptions
    {
        long steps{ 0 };
        std::chrono::milliseconds replyTimeout{ 10'000 };
        bool realTime{ true };                                         ///< False: as fast as PX4 answers.
        std::ostream* log{ nullptr };                                  ///< One CSV row per step.
        std::ostream* status{ nullptr };                               ///< Mode changes and a summary.
        std::function<void(long, const Vehicle::State&, Mode)> onStep; ///< After every step.
    };

    struct RunSummary
    {
        long steps{ 0 };
        long stepsFlownByPx4{ 0 };
        double wallTime_s{ 0.0 };
        double speed{ 0.0 }; ///< Simulated over wall-clock time.
        long staleReplies{ 0 };
        std::size_t corruptMessages{ 0 };
    };

    /// @brief Runs until @p options.steps. Errors of the link, the lockstep, the
    ///        contract or a message field end the run as exceptions.
    ///
    /// Step k advances the vehicle to t_k with the controls PX4 gave for
    /// t_(k-1): a fixed delay of one step.
    RunSummary run(Vehicle& vehicle, Link& link, const RunOptions& options);

    /// @brief Comment lines that say what a log was made with.
    void writeLogHeader(std::ostream& out, const Profile& profile, const std::string& scenario, const Vehicle& vehicle);

} // namespace Aetherion::Px4Bridge

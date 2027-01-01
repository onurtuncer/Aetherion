// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// StepErrorLimits.h -- when the estimated error of one step is worth a warning
// (ADR-0024).
// ------------------------------------------------------------------------------

#pragma once

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <limits>

namespace Aetherion::ODE::RKMK::Core {

    /// @brief Largest estimated error of one step that is not reported as poor.
    ///
    /// The integrator compares and reports. It never changes, repeats or refuses a step for it.
    /// Each quantity has a limit in its own unit (ADR-0005). Infinity switches one off.
    struct StepErrorLimits
    {
        double rotation_rad{ 1e-6 };
        double position_m{ 1e-2 };
        double rate_rad_s{ 1e-6 };
        double velocity_m_s{ 1e-4 };
        double mass_kg{ std::numeric_limits<double>::infinity() };

        /// @brief Largest ratio of an error to its limit; above 1 the step is poor. Not finite if an error is not.
        /// @param pose   Rotation [rad] and translation [m].
        /// @param state  Body twist, mass and added states. The added ones have no limit.
        template <int N>
        [[nodiscard]] double ratio(const Eigen::Matrix<double, 6, 1>& pose, const Eigen::Matrix<double, N, 1>& state) const
        {
            static_assert(N >= 6);
            double most = std::max({ pose.template head<3>().norm() / rotation_rad, pose.template tail<3>().norm() / position_m,
                state.template head<3>().norm() / rate_rad_s, state.template segment<3>(3).norm() / velocity_m_s });
            if constexpr (N >= 7) most = std::max(most, std::abs(state(6)) / mass_kg);
            return pose.allFinite() && state.allFinite() ? most : std::numeric_limits<double>::infinity();
        }
    };

} // namespace Aetherion::ODE::RKMK::Core

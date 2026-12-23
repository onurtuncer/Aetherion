// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// File: Aetherion/ODE/RKMK/Core/NewtonOptions.h
//
// Options for damped Newton iterations used in implicit RK stage solves.
// (We keep tolerances as double: convergence decisions should be numeric.)
//
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace Aetherion::ODE::RKMK::Core {

    /// @brief Tuning parameters for the damped Newton solver used in implicit Runge-Kutta stage equations.
    ///
    /// Convergence is declared when either the residual criterion or the step-stagnation criterion
    /// (if enabled) is satisfied:
    /// - **Residual criterion**: @f$ \|r\| \leq \texttt{abs\_tol} + \texttt{rel\_tol} \cdot \|r_0\| @f$
    /// - **Stagnation criterion**: @f$ \|\Delta x\| \leq \texttt{step\_tol}(1 + \|x\|) @f$
    ///   AND the residual is within `stagnation_residual_factor` of the residual threshold.
    ///
    /// The norms are unweighted Euclidean norms unless `residual_scale` / `unknown_scale` are set, in which
    /// case they are the scaled norms described there.
    ///
    /// All convergence thresholds are stored as `double` because convergence decisions must be
    /// made in full precision regardless of the integrator's scalar type.
    struct NewtonOptions final
    {

        /// @name Iteration limits
        ///@{
        int max_iters = 20; ///< Maximum number of Newton iterations before declaring failure.
                            ///@}

        /// @name Convergence thresholds
        ///@{
        double abs_tol = 1e-12;  ///< Absolute residual tolerance; accept if @f$ \|r\| \leq \texttt{abs\_tol} + \texttt{rel\_tol}\|r_0\| @f$.
        double rel_tol = 1e-10;  ///< Relative residual tolerance (fraction of the initial residual).
        double step_tol = 1e-12; ///< Step-stagnation tolerance; set to 0 to disable the stagnation check.

        /// Residual slack of the stagnation stop, as a multiple of the residual threshold
        /// @f$ \texttt{abs\_tol} + \texttt{rel\_tol}\|r_0\| @f$.
        ///
        /// When the Newton step is below `step_tol (1 + |x|)` further iterations cannot move x by more than the
        /// step tolerance, and the residual has reached the floor set by rounding in its own evaluation, which
        /// can sit just above the residual threshold. The stop accepts such an iterate only if its residual is
        /// within this factor of the threshold, so a stalled iteration far from a root (a near-singular
        /// Jacobian, say) is still reported as unconverged. The Radau IIA integrators re-check the accepted
        /// stage vector on the un-taped residual with the same factor, so every iterate Newton accepts, by either
        /// criterion, passes that check unless the taped and direct residuals disagree beyond it. The default 10
        /// (one decade) is the value both sites used as a literal before it was named (ADR-0005 inventory,
        /// finding 2); it is a rounding allowance, not a physical accuracy bound.
        double stagnation_residual_factor = 10.0;
        ///@}

        /// @name Scaling of the convergence norms
        ///@{
        /// Characteristic magnitude of each residual component, in that component's own unit. When non-empty,
        /// every residual norm the solver judges by -- the residual criterion, the stagnation stop's residual
        /// test, the line search's decrease test, and the Radau IIA re-check -- is the scaled norm
        /// @f$ \|r\|_s = \sqrt{\sum_i (r_i / s_i)^2} @f$, which is dimensionless, so `abs_tol` becomes a
        /// tolerance relative to these magnitudes. Empty (the default) means the unweighted Euclidean norm, the
        /// solver's behaviour before this option existed.
        ///
        /// Why (ADR-0005, inventory finding 1): the stage residual of the RKMK integrators stacks components in
        /// different units (rotation and translation increments, and on SE(3) x R^n the Euclidean state), and an
        /// unweighted norm of it is a tolerance in no single unit. A component whose unit makes its values small
        /// can then be accepted far from its root, and one whose unit makes them large can hold the iteration
        /// at its rounding floor. Size must equal the number of unknowns; entries must be finite and positive.
        /// Use `repeat_block_scale` to build it for a stage system from one stage's block.
        std::vector<double> residual_scale;

        /// Characteristic magnitude of each unknown, in its own unit; scales @f$ \|\Delta x\| @f$ and
        /// @f$ \|x\| @f$ in the stagnation criterion in the same way. Empty means unweighted. In the RKMK stage
        /// systems each residual is in the unit of its unknown, so the two vectors are normally equal.
        std::vector<double> unknown_scale;
        ///@}

        /// @name Damping / line search
        ///@{
        bool use_damping = true;          ///< Enable the backtracking line search: @f$ x_{k+1} = x_k + \lambda\,\Delta x @f$.
        double damping_init = 1.0;        ///< Initial step length @f$ \lambda @f$.
        double damping_min = 1e-4;        ///< Smallest allowed @f$ \lambda @f$; iteration fails if @f$ \lambda @f$ would go below this.
        double damping_shrink = 0.5;      ///< Multiplicative reduction applied to @f$ \lambda @f$ on each backtrack: @f$ \lambda \mathrel{*}= \texttt{damping\_shrink} @f$.
        int max_line_search_iters = 10;   ///< Maximum number of backtracking steps per Newton iteration.
        double sufficient_decrease = 0.9; ///< Accept a damped step if @f$ \|r_\text{new}\| \leq \texttt{sufficient\_decrease} \cdot \|r_\text{old}\| @f$.
                                          ///@}

        /// @name Reporting
        ///@{
        /// If `true` (the default), every iterate is given a Newton step, so that
        /// `NewtonResult::dx_norm` is always reported. If `false`, an iterate that
        /// already meets the residual criterion is accepted without a Jacobian
        /// being evaluated there, and `dx_norm` is NaN for that solve. The
        /// iterates, the iteration count and `converged` are the same either
        /// way: the residual criterion alone decides in that case, and the step
        /// was computed only to report its norm.
        bool report_step_norm = true;
        ///@}

        /// @name Jacobian
        ///@{
        /// Read by the integrators that take the Jacobian from an AD tape. If
        /// `false` (the default) the tape's Jacobian is CppAD's dense driver:
        /// one first-order sweep of the tape per unknown. If `true` all
        /// directions are carried through a single sweep, which costs a
        /// fraction of the time and gives the same matrix (see
        /// `detail::tape_jacobian` in Newton.h for what "the same" rests on).
        bool jacobian_single_sweep = false;
        ///@}

        /// @name Failure behaviour
        ///@{
        bool throw_on_fail = false; ///< If `true`, throw `std::runtime_error` when the solver does not converge within `max_iters`; if `false`, return silently with the last iterate.
        ///@}
    };

    /// @brief The norm the solver judges by: @f$ \sqrt{\sum_i (v_i / s_i)^2} @f$, or @f$ \|v\|_2 @f$ when
    /// @p scale is empty. Allocates nothing.
    template <class Vec>
    [[nodiscard]] inline double scaled_norm(const Vec& v, const std::vector<double>& scale)
    {
        if (scale.empty()) return static_cast<double>(v.norm());
        double sum = 0.0;
        for (std::size_t i = 0; i < scale.size(); ++i) {
            const double q = static_cast<double>(v(static_cast<int>(i))) / scale[i];
            sum += q * q;
        }
        return std::sqrt(sum);
    }

    /// @brief Throws std::invalid_argument unless each non-empty scale has @p n finite, positive entries.
    inline void validate_scales(const NewtonOptions& opt, std::size_t n)
    {
        const auto check = [n](const std::vector<double>& s, const char* name) {
            if (s.empty()) return;
            if (s.size() != n)
                throw std::invalid_argument(std::string("NewtonOptions::") + name + " has " +
                                            std::to_string(s.size()) + " entries for " + std::to_string(n) +
                                            " unknowns");
            for (const double v : s)
                if (!(std::isfinite(v) && v > 0.0))
                    throw std::invalid_argument(std::string("NewtonOptions::") + name +
                                                " entries must be finite and positive");
        };
        check(opt.residual_scale, "residual_scale");
        check(opt.unknown_scale, "unknown_scale");
    }

    /// @brief Repeats one stage's block of characteristic magnitudes @p stages times, the layout of the stacked
    /// RKMK stage unknowns and residuals.
    ///
    /// For RadauIIA_RKMK_SE3 a block is the 6 algebra coordinates of one stage increment, (rotation [rad],
    /// translation [m]). For RadauIIA_RKMK_ProductSE3 it is those 6 followed by the EuclidDim components of
    /// the Euclidean stage increment, each in its own unit. The result fills both `residual_scale` and
    /// `unknown_scale`.
    [[nodiscard]] inline std::vector<double> repeat_block_scale(const std::vector<double>& block, int stages)
    {
        std::vector<double> s;
        s.reserve(block.size() * static_cast<std::size_t>(stages > 0 ? stages : 0));
        for (int i = 0; i < stages; ++i) s.insert(s.end(), block.begin(), block.end());
        return s;
    }

    /// @brief Checks whether the Newton iteration has converged given the current residual and step norms.
    ///
    /// Evaluates the residual criterion and, if `opt.step_tol > 0`, the stagnation criterion.
    /// @param r_norm  Current residual norm @f$ \|r_k\| @f$.
    /// @param r0_norm Initial residual norm @f$ \|r_0\| @f$ (used for the relative threshold).
    /// @param dx_norm Current Newton step norm @f$ \|\Delta x_k\| @f$.
    /// @param x_norm  Current iterate norm @f$ \|x_k\| @f$ (used for the stagnation threshold).
    /// @param opt     NewtonOptions containing all tolerance and flag settings.
    /// @return `true` if the residual or stagnation criterion is satisfied; `false` otherwise.
    [[nodiscard]] inline bool newton_converged(double r_norm,
        double r0_norm,
        double dx_norm,
        double x_norm,
        const NewtonOptions& opt) noexcept
    {
        const double r_thresh = opt.abs_tol + opt.rel_tol * r0_norm;
        if (r_norm <= r_thresh) return true;

        // Stagnation stop: only if residual is already "close-ish"
        if (opt.step_tol > 0.0) {
            const double dx_thresh = opt.step_tol * (1.0 + x_norm);
            if (dx_norm <= dx_thresh && r_norm <= opt.stagnation_residual_factor * r_thresh) return true;
        }
        return false;
    }


} // namespace Aetherion::ODE::RKMK::Core

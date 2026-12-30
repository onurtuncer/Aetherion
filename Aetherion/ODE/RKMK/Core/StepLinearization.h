// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// File: Aetherion/ODE/RKMK/Core/StepLinearization.h
//
// The derivative of one accepted step on SE(3) x R^n (ADR-0011):
//
//   D F = [A B P],  F(a, b, c) = Phi_h(X (+) a, u + b, p + c) (-) X_plus
//
// with right perturbations: (g, y) (+) (xi, eta) = (g Exp(xi), y + eta) and
// (g', y') (-) (g, y) = (Log(g^-1 g'), y' - y). Pose coordinates are body
// axes, rotation then translation. h is positive and held fixed.
//
// A StepLinearization owns everything it uses. It describes the step it was
// made from and no other; RadauIIA_RKMK_ProductSE3::describes() tells whether
// that is still the step at hand.
// ------------------------------------------------------------------------------
#pragma once

#include <Aetherion/ODE/RKMK/Core/ImplicitDerivative.h>
#include <Aetherion/ODE/RKMK/Core/TapeCoordinates.h>

#include <Eigen/Dense>

#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace Aetherion::ODE::RKMK::Core {

    /// @brief Whether a derivative is available, and why not. The step itself
    ///        may be valid in every case but the first two.
    enum class SensitivityStatus : std::uint8_t
    {
        Ok,
        PrimalNotConverged,    ///< The stage equations were not solved.
        InvalidChart,          ///< A stage or the step rotates by pi or more.
        UnsupportedEvent,      ///< The caller declared a reset or event in the step.
        NonsmoothPoint,        ///< A branch or kink lies at the step.
        DerivativeSolveFailed, ///< Non-finite partials, or a singular or inaccurate solve.
    };

    [[nodiscard]] inline const char* to_string(SensitivityStatus s) noexcept
    {
        switch (s) {
            case SensitivityStatus::Ok:
                return "ok";
            case SensitivityStatus::PrimalNotConverged:
                return "primal solve not converged";
            case SensitivityStatus::InvalidChart:
                return "rotation outside the chart";
            case SensitivityStatus::UnsupportedEvent:
                return "event inside the step";
            case SensitivityStatus::NonsmoothPoint:
                return "not differentiable at this step";
            case SensitivityStatus::DerivativeSolveFailed:
                return "derivative solve failed";
        }
        return "unknown";
    }

    /// @brief What to differentiate with respect to, besides the state.
    struct SensitivityRequest
    {
        std::vector<TapeCoordinate> controls;   ///< columns of B
        std::vector<TapeCoordinate> parameters; ///< columns of P
        /// The caller applies a reset or locates an event inside this step.
        bool event_in_step{ false };

        /// Distance from the step within which a branch or kink makes it
        /// nonsmooth: this times max(1, |value|) of each coordinate in SI, and
        /// for the position times max(1 m, |p| / 1000).
        double probe_radius{ 1e-6 };
        /// Smallest jump of a derivative that counts as a kink, relative to the
        /// size of the terms it is the sum of.
        double kink_tolerance{ 1e-6 };
        ImplicitSolveLimits solve;
    };

    /// @brief Names, order and units of the rows and columns.
    struct SensitivityLayout
    {
        std::vector<TapeCoordinate> state; ///< rows of all blocks, columns of A
        std::vector<TapeCoordinate> controls;
        std::vector<TapeCoordinate> parameters;
    };

    struct SensitivityDiagnostics
    {
        double rcond{ 0.0 };           ///< of the scaled stage Jacobian
        double primal_residual{ 0.0 }; ///< the step's residual_norm
        std::string detail;            ///< which coordinate or quantity failed; empty if Ok
    };

    /// @brief The three products of a reverse action.
    struct SensitivityCovector
    {
        Eigen::VectorXd state, controls, parameters;
    };

    /// @brief A step and its derivative.
    template <class StepResultT>
    class StepLinearization final
    {
    public:
        StepLinearization(StepResultT step, SensitivityLayout layout, SensitivityStatus status,
            SensitivityDiagnostics diagnostics, std::shared_ptr<const ImplicitDerivative> derivative)
            : m_step(std::move(step))
            , m_layout(std::move(layout))
            , m_status(status)
            , m_diagnostics(std::move(diagnostics))
            , m_derivative(std::move(derivative))
        {
        }

        [[nodiscard]] const StepResultT& step() const noexcept { return m_step; }
        [[nodiscard]] SensitivityStatus status() const noexcept { return m_status; }
        [[nodiscard]] bool ok() const noexcept { return m_status == SensitivityStatus::Ok; }
        [[nodiscard]] const SensitivityLayout& layout() const noexcept { return m_layout; }
        [[nodiscard]] const SensitivityDiagnostics& diagnostics() const noexcept { return m_diagnostics; }

        /// @name Blocks. @throws std::logic_error unless ok().
        ///@{
        [[nodiscard]] Eigen::MatrixXd A() const { return block(0, dim(m_layout.state)); }
        [[nodiscard]] Eigen::MatrixXd B() const { return block(dim(m_layout.state), dim(m_layout.controls)); }
        [[nodiscard]] Eigen::MatrixXd P() const
        {
            return block(dim(m_layout.state) + dim(m_layout.controls), dim(m_layout.parameters));
        }
        ///@}

        /// @brief A a + B b + P c, with one linear solve.
        /// @throws std::logic_error unless ok(); std::invalid_argument for wrong sizes.
        [[nodiscard]] Eigen::VectorXd forward(
            const Eigen::VectorXd& a, const Eigen::VectorXd& b = {}, const Eigen::VectorXd& c = {}) const
        {
            const auto n = dim(m_layout.state);
            const auto m = dim(m_layout.controls);
            const auto k = dim(m_layout.parameters);
            if (a.size() != n || (b.size() && b.size() != m) || (c.size() && c.size() != k))
                throw std::invalid_argument("StepLinearization::forward: seed of the wrong length");
            Eigen::VectorXd v = Eigen::VectorXd::Zero(n + m + k);
            v.head(n) = a;
            if (b.size()) v.segment(n, m) = b;
            if (c.size()) v.tail(k) = c;
            return checked(derivative().forward(v));
        }

        /// @brief A', B' and P' applied to one covector, with one transposed solve.
        [[nodiscard]] SensitivityCovector reverse(const Eigen::VectorXd& covector) const
        {
            const auto n = dim(m_layout.state);
            if (covector.size() != n) throw std::invalid_argument("StepLinearization::reverse: covector of the wrong length");
            const Eigen::VectorXd v = checked(derivative().reverse(covector));
            return { v.head(n), v.segment(n, dim(m_layout.controls)), v.tail(dim(m_layout.parameters)) };
        }

    private:
        static Eigen::Index dim(const std::vector<TapeCoordinate>& c) noexcept
        {
            return static_cast<Eigen::Index>(c.size());
        }
        [[nodiscard]] const ImplicitDerivative& derivative() const
        {
            if (!ok()) throw std::logic_error(std::string("StepLinearization: no derivative, ") + to_string(m_status));
            return *m_derivative;
        }
        static Eigen::MatrixXd checked(std::optional<Eigen::MatrixXd> m)
        {
            if (!m) throw std::runtime_error("StepLinearization: the linear solve is not accurate enough");
            return std::move(*m);
        }
        [[nodiscard]] Eigen::MatrixXd block(Eigen::Index first, Eigen::Index count) const
        {
            const auto& d = derivative();
            Eigen::MatrixXd v = Eigen::MatrixXd::Zero(d.partials().R_q.cols(), count);
            v.middleRows(first, count).setIdentity();
            return checked(d.forward(v));
        }

        StepResultT m_step;
        SensitivityLayout m_layout;
        SensitivityStatus m_status;
        SensitivityDiagnostics m_diagnostics;
        std::shared_ptr<const ImplicitDerivative> m_derivative;
    };

    /// @brief Coordinates of the pose block, then @p euclidean.
    [[nodiscard]] inline std::vector<TapeCoordinate> ProductStateCoordinates(std::vector<TapeCoordinate> euclidean)
    {
        std::vector<TapeCoordinate> all{
            { "rotation_x", "rad", "body", {} }, { "rotation_y", "rad", "body", {} },
            { "rotation_z", "rad", "body", {} }, { "translation_x", "m", "body", {} },
            { "translation_y", "m", "body", {} }, { "translation_z", "m", "body", {} }
        };
        for (auto& c : euclidean) all.push_back(std::move(c));
        return all;
    }

} // namespace Aetherion::ODE::RKMK::Core

// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// File: Aetherion/ODE/RKMK/Core/ImplicitDerivative.h
//
// Derivative of an output H(Z, q) along a root of R(Z, q) = 0 (ADR-0012).
//
//   forward:  K w = -R_q v,        D v         = H_q v + H_Z w
//   reverse:  K' mu = H_Z' lambda, D' lambda   = H_q' lambda - R_q' mu
//
// with K = R_Z. One LU factorization serves both; the inverse is never formed.
// Every solve is checked in the original equations.
// ------------------------------------------------------------------------------
#pragma once

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <utility>

namespace Aetherion::ODE::RKMK::Core {

    /// @brief First partial derivatives at the root.
    struct ImplicitPartials
    {
        Eigen::MatrixXd R_Z, R_q, H_Z, H_q;
    };

    /// @brief When a linear solve is refused.
    struct ImplicitSolveLimits
    {
        /// Smallest reciprocal condition estimate (1-norm, scaled matrix).
        double min_rcond{ 1e-12 };
        /// Largest backward error |K w - b| / (|K| |w| + |b|), max norm, scaled.
        double max_backward_error{ 1e-12 };
    };

    class ImplicitDerivative final
    {
    public:
        /// @param scale Characteristic magnitude of each unknown, also used for
        ///              the residual of the same row; empty for no scaling.
        ImplicitDerivative(ImplicitPartials partials, const Eigen::VectorXd& scale, ImplicitSolveLimits limits = {})
            : m_p(std::move(partials))
            , m_limits(limits)
            , m_scale(scale.size() ? scale : Eigen::VectorXd(Eigen::VectorXd::Ones(m_p.R_Z.rows())))
        {
            const auto n = m_p.R_Z.rows();
            if (m_p.R_Z.cols() != n || m_p.R_q.rows() != n || m_p.H_Z.cols() != n || m_p.H_q.rows() != m_p.H_Z.rows() ||
                m_p.H_q.cols() != m_p.R_q.cols() || m_scale.size() != n)
                throw std::invalid_argument("ImplicitDerivative: the partials do not fit together");
            m_K = m_scale.cwiseInverse().asDiagonal() * m_p.R_Z * m_scale.asDiagonal();
            if (!m_K.allFinite() || !m_p.R_q.allFinite() || !m_p.H_Z.allFinite() || !m_p.H_q.allFinite()) return;
            m_lu.compute(m_K);
            // An exactly singular matrix leaves a zero pivot, by which Eigen's condition estimate would divide.
            m_rcond = (m_lu.matrixLU().diagonal().array() == 0.0).any() ? 0.0 : m_lu.rcond();
            m_usable = std::isfinite(m_rcond) && m_rcond >= m_limits.min_rcond;
        }

        /// @brief False for a non-finite partial or a (nearly) singular R_Z.
        [[nodiscard]] bool usable() const noexcept { return m_usable; }
        [[nodiscard]] double rcond() const noexcept { return m_rcond; }
        [[nodiscard]] const ImplicitPartials& partials() const noexcept { return m_p; }

        /// @brief dZ/dq * v, or nothing if the solve is not accurate enough.
        [[nodiscard]] std::optional<Eigen::MatrixXd> unknowns(const Eigen::MatrixXd& v) const
        {
            if (!m_usable) return std::nullopt;
            if (v.cols() == 0) return Eigen::MatrixXd(m_p.R_Z.rows(), 0); // nothing asked for
            const Eigen::MatrixXd b = m_scale.cwiseInverse().asDiagonal() * (-(m_p.R_q * v));
            const Eigen::MatrixXd w = m_lu.solve(b);
            if (!accurate(m_K, w, b)) return std::nullopt;
            return Eigen::MatrixXd(m_scale.asDiagonal() * w);
        }

        /// @brief The derivative applied to each column of @p v.
        [[nodiscard]] std::optional<Eigen::MatrixXd> forward(const Eigen::MatrixXd& v) const
        {
            const auto w = unknowns(v);
            if (!w) return std::nullopt;
            return Eigen::MatrixXd(m_p.H_q * v + m_p.H_Z * *w);
        }

        /// @brief The transposed derivative applied to each column of @p lambda.
        [[nodiscard]] std::optional<Eigen::MatrixXd> reverse(const Eigen::MatrixXd& lambda) const
        {
            if (!m_usable) return std::nullopt;
            if (lambda.cols() == 0) return Eigen::MatrixXd(m_p.R_q.cols(), 0); // nothing asked for
            const Eigen::MatrixXd b = m_scale.asDiagonal() * (m_p.H_Z.transpose() * lambda);
            const Eigen::MatrixXd mu = m_lu.transpose().solve(b);
            if (!accurate(m_K.transpose(), mu, b)) return std::nullopt;
            return Eigen::MatrixXd(
                m_p.H_q.transpose() * lambda - m_p.R_q.transpose() * (m_scale.cwiseInverse().asDiagonal() * mu));
        }

        /// @brief Largest backward error over the columns of a solve.
        [[nodiscard]] static double backwardError(
            const Eigen::MatrixXd& K, const Eigen::MatrixXd& w, const Eigen::MatrixXd& b)
        {
            const double normK = K.cwiseAbs().rowwise().sum().maxCoeff();
            double worst = 0.0;
            for (Eigen::Index j = 0; j < b.cols(); ++j) {
                const double size = normK * w.col(j).cwiseAbs().maxCoeff() + b.col(j).cwiseAbs().maxCoeff();
                const double miss = (K * w.col(j) - b.col(j)).cwiseAbs().maxCoeff();
                if (miss > 0.0) worst = std::max(worst, miss / size);
            }
            return worst;
        }

    private:
        [[nodiscard]] bool accurate(const Eigen::MatrixXd& K, const Eigen::MatrixXd& w, const Eigen::MatrixXd& b) const
        {
            return w.allFinite() && backwardError(K, w, b) <= m_limits.max_backward_error;
        }

        ImplicitPartials m_p;
        ImplicitSolveLimits m_limits;
        Eigen::VectorXd m_scale;
        Eigen::MatrixXd m_K; ///< scaled R_Z
        Eigen::PartialPivLU<Eigen::MatrixXd> m_lu;
        double m_rcond{ 0.0 };
        bool m_usable{ false };
    };

} // namespace Aetherion::ODE::RKMK::Core

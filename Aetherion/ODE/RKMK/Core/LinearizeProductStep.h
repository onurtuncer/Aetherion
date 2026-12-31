// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// File: Aetherion/ODE/RKMK/Core/LinearizeProductStep.h
//
// Partials of the implicit product step at its accepted stages (ADR-0012).
//
// One tape is recorded with the stage unknowns Z and the input perturbation
// q = (state, controls, parameters) all independent. The residual is the
// integrator's own: it reads its start state and the field's inputs through
// TapeParameter<S>(), and here those addresses are bound to expressions in q
// instead of dynamic parameters. Newton's tape and factorization are not used;
// they may belong to another iterate.
//
// Only first derivatives at q = 0 are taken, so the retraction is applied to
// first order: the quaternion of Exp(xi) is (1, xi/2) and its translation the
// linear part. For the same reason the output chart is read from the
// antisymmetric part of the relative rotation, whose derivative at the
// identity is that of Log.
// ------------------------------------------------------------------------------
#pragma once

#include <Aetherion/Math/RequireAD.h>

#include <Aetherion/Math/Lie/SE3EigenInterop.h>
#include <Aetherion/ODE/RKMK/Core/StageResidualIRKProductSE3.h>
#include <Aetherion/ODE/RKMK/Core/StepLinearization.h>
#include <Aetherion/ODE/RKMK/Core/TapeParameters.h>

#include <Eigen/Dense>
#include <cppad/cppad.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace Aetherion::ODE::RKMK::Core {

    template <class Residual, class Tableau>
        requires TapeParameterised<Residual>
    class ProductStepLinearizer final
    {
    public:
        static constexpr int kUnknowns = Residual::TotalDim;
        static constexpr int kState = Residual::BlockDim; ///< 6 + EuclidDim
        static constexpr int kEuclid = kState - 6;
        static constexpr int kStages = kUnknowns / kState;
        /// Slots of the residual ahead of the field's: quaternion, position, Euclidean state, time, step.
        static constexpr std::size_t kFieldOffset = 4 + 3 + kEuclid + 2;

        struct Outcome
        {
            SensitivityStatus status{ SensitivityStatus::Ok };
            SensitivityDiagnostics diagnostics;
            std::shared_ptr<const ImplicitDerivative> derivative;
        };

        /// @param residual  The residual of the accepted step.
        /// @param Z         Its accepted stages.
        /// @param scale     Characteristic magnitude of each unknown, or empty.
        /// @param state     Names of the state coordinates, kState of them.
        ProductStepLinearizer(const Residual& residual, const Tableau& tableau, const Eigen::VectorXd& Z,
            const Eigen::VectorXd& scale, const std::vector<TapeCoordinate>& state, const SensitivityRequest& request)
            : m_residual(residual)
            , m_tableau(tableau)
            , m_Z(Z)
            , m_scale(scale)
            , m_request(request)
            , m_inputs(request.controls)
        {
            residual.forEachTapeParameter([this](const double& v) { m_addresses.push_back(&v); });
            for (const auto& c : state) m_names.push_back(c.name);
            m_inputs.insert(m_inputs.end(), request.parameters.begin(), request.parameters.end());
            for (const auto& c : m_inputs) {
                m_names.push_back(c.name);
                if (c.slots.empty() || !std::isfinite(c.storedPerSI) || c.storedPerSI == 0.0)
                    throw std::invalid_argument("linearize: '" + c.name + "' has no slot or no valid unit factor");
                for (const auto s : c.slots)
                    if (s + kFieldOffset >= m_addresses.size())
                        throw std::invalid_argument("linearize: '" + c.name + "' is not a tape parameter of the field");
            }
        }

        [[nodiscard]] Outcome run()
        {
            Outcome out;
            if (!insideChart()) return fail(out, SensitivityStatus::InvalidChart, "a stage rotates by pi or more");

            record();
            const Eigen::VectorXd x = nominal();
            const Eigen::VectorXd y = value(x);
            if (m_tape.compare_change_number() != 0)
                return fail(out, SensitivityStatus::NonsmoothPoint, "the step does not reproduce its own branches");
            const std::vector<double> flat = m_tape.Jacobian(std::vector<double>(x.data(), x.data() + x.size()));
            using RowMajor = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
            const Eigen::Map<const RowMajor> J(flat.data(), kUnknowns + kState, x.size());
            if (!y.allFinite() || !J.allFinite())
                return fail(out, SensitivityStatus::DerivativeSolveFailed, "a partial derivative is not finite");

            const auto nq = x.size() - kUnknowns;
            auto derivative = std::make_shared<ImplicitDerivative>(
                ImplicitPartials{ J.topLeftCorner(kUnknowns, kUnknowns), J.topRightCorner(kUnknowns, nq),
                    J.bottomLeftCorner(kState, kUnknowns), J.bottomRightCorner(kState, nq) },
                m_scale, m_request.solve);
            out.diagnostics.rcond = derivative->rcond();
            if (!derivative->usable())
                return fail(out, SensitivityStatus::DerivativeSolveFailed, "the stage Jacobian is singular or nearly so");
            const auto W = derivative->unknowns(Eigen::MatrixXd::Identity(nq, nq));
            if (!W) return fail(out, SensitivityStatus::DerivativeSolveFailed, "the stage solve is not accurate enough");

            if (const auto where = kinkAt(x, J, *W); !where.empty())
                return fail(out, SensitivityStatus::NonsmoothPoint, where);
            out.derivative = std::move(derivative);
            return out;
        }

    private:
        using AD = CppAD::AD<double>;
        template <class S>
        using Vec3 = Eigen::Matrix<S, 3, 1>;

        static Outcome& fail(Outcome& out, SensitivityStatus status, std::string detail)
        {
            out.status = status;
            out.diagnostics.detail = std::move(detail);
            return out;
        }

        /// The increment of the accepted step, sum of b_i Z_i.
        template <class S>
        [[nodiscard]] Eigen::Matrix<S, kState, 1> increment(const Eigen::Matrix<S, Eigen::Dynamic, 1>& Z) const
        {
            Eigen::Matrix<S, kState, 1> sum = Eigen::Matrix<S, kState, 1>::Zero();
            for (Eigen::Index i = 0; i < kStages; ++i)
                sum += S(m_tableau.b(static_cast<int>(i))) * Z.template segment<kState>(i * kState);
            return sum;
        }

        [[nodiscard]] bool insideChart() const
        {
            double largest = increment<double>(m_Z).template head<3>().norm();
            for (int i = 0; i < kStages; ++i) {
                Eigen::Vector3d eta = Eigen::Vector3d::Zero();
                for (int j = 0; j < kStages; ++j)
                    eta += m_tableau.A(i, j) * m_Z.template segment<3>(Eigen::Index{ j } * kState);
                largest = std::max(largest, eta.norm());
            }
            return largest < std::numbers::pi;
        }

        [[nodiscard]] Eigen::VectorXd nominal() const
        {
            Eigen::VectorXd x = Eigen::VectorXd::Zero(kUnknowns + kState + static_cast<Eigen::Index>(m_inputs.size()));
            x.head(kUnknowns) = m_Z;
            return x;
        }

        // y = [R(Z, q); H(Z, q)]
        void record()
        {
            const Eigen::VectorXd x = nominal();
            std::vector<AD> ax(static_cast<std::size_t>(x.size()));
            for (std::size_t i = 0; i < ax.size(); ++i) ax[i] = x(static_cast<Eigen::Index>(i));
            CppAD::Independent(ax);
            try {
                Eigen::Matrix<AD, Eigen::Dynamic, 1> Z(kUnknowns);
                for (int i = 0; i < kUnknowns; ++i) Z(i) = ax[static_cast<std::size_t>(i)];
                Eigen::Matrix<AD, Eigen::Dynamic, 1> q(x.size() - kUnknowns);
                for (Eigen::Index i = 0; i < q.size(); ++i) q(i) = ax[static_cast<std::size_t>(kUnknowns + i)];

                const auto binding = bind(q);
                Eigen::Matrix<AD, Eigen::Dynamic, 1> R;
                {
                    const TapeParameterScope scope(binding);
                    R = m_residual.template operator()<AD>(Z);
                }
                const auto H = output(Z, q);
                std::vector<AD> ay;
                for (Eigen::Index i = 0; i < R.size(); ++i) ay.push_back(R(i));
                for (Eigen::Index i = 0; i < H.size(); ++i) ay.push_back(H(i));
                m_tape.Dependent(ax, ay);
            } catch (...) {
                AD::abort_recording();
                throw;
            }
            // A probe is meant to find other branches; see kinkAt().
            m_tape.check_for_nan(false);
            m_tape.compare_change_count(1);
        }

        /// The residual's start state and inputs as functions of q.
        [[nodiscard]] detail::TapeParameterBinding bind(const Eigen::Matrix<AD, Eigen::Dynamic, 1>& q) const
        {
            detail::TapeParameterBinding b;
            b.addresses = m_addresses;
            b.values.resize(m_addresses.size());
            for (std::size_t i = 0; i < m_addresses.size(); ++i) b.values[i] = *m_addresses[i];

            const Eigen::Vector3d v0(*m_addresses[0], *m_addresses[1], *m_addresses[2]); // coefficients x, y, z, w
            const double w0 = *m_addresses[3];
            const Vec3<AD> half = q.template segment<3>(0) * AD(0.5);
            const Vec3<AD> cross = v0.cast<AD>().cross(half);
            const Eigen::Matrix3d R0 = Eigen::Quaterniond(w0, v0(0), v0(1), v0(2)).toRotationMatrix();
            const Vec3<AD> dp = R0.cast<AD>() * q.template segment<3>(3);
            for (int i = 0; i < 3; ++i) {
                const auto k = static_cast<std::size_t>(i);
                b.values[k] += AD(w0) * half(i) + cross(i);
                b.values[4 + k] += dp(i);
            }
            b.values[3] -= AD(v0(0)) * half(0) + AD(v0(1)) * half(1) + AD(v0(2)) * half(2);
            for (std::size_t i = 0; i < static_cast<std::size_t>(kEuclid); ++i)
                b.values[7 + i] += q(6 + static_cast<Eigen::Index>(i));
            for (std::size_t j = 0; j < m_inputs.size(); ++j)
                for (const auto s : m_inputs[j].slots)
                    b.values[kFieldOffset + s] += AD(m_inputs[j].storedPerSI) * q(kState + static_cast<Eigen::Index>(j));
            return b;
        }

        /// The new state in the chart of the nominal one:
        /// Log(Exp(-D) Exp(a) Exp(D(Z))) to first order, and the Euclidean difference.
        [[nodiscard]] Eigen::Matrix<AD, kState, 1> output(
            const Eigen::Matrix<AD, Eigen::Dynamic, 1>& Z, const Eigen::Matrix<AD, Eigen::Dynamic, 1>& q) const
        {
            using SE3d = Math::Lie::SE3<double>;
            using SE3a = Math::Lie::SE3<AD>;
            const auto D0 = increment<double>(m_Z);
            const auto D = increment<AD>(Z);
            const SE3d G0 = SE3d::Exp(Eigen::Matrix<double, 6, 1>(D0.template head<6>()));
            const SE3a G = SE3a::Exp(Eigen::Matrix<AD, 6, 1>(D.template head<6>()));

            const Vec3<AD> rot = q.template segment<3>(0);
            Eigen::Matrix<AD, 3, 3> moved = G.R;
            for (int k = 0; k < 3; ++k) moved.col(k) += rot.cross(Vec3<AD>(G.R.col(k)));
            const Vec3<AD> p = G.p + rot.cross(Vec3<AD>(G.p)) + q.template segment<3>(3) - G0.p.template cast<AD>();
            const Eigen::Matrix<AD, 3, 3> back = G0.R.transpose().template cast<AD>();
            const Eigen::Matrix<AD, 3, 3> E = back * moved;

            Eigen::Matrix<AD, kState, 1> out;
            out(0) = AD(0.5) * (E(2, 1) - E(1, 2));
            out(1) = AD(0.5) * (E(0, 2) - E(2, 0));
            out(2) = AD(0.5) * (E(1, 0) - E(0, 1));
            out.template segment<3>(3) = back * p;
            for (int i = 6; i < kState; ++i) out(i) = q(i) + D(i) - AD(D0(i));
            return out;
        }

        // ── Smoothness ───────────────────────────────────────────────────────────

        [[nodiscard]] Eigen::VectorXd value(const Eigen::VectorXd& x)
        {
            const auto y = m_tape.Forward(0, std::vector<double>(x.data(), x.data() + x.size()));
            return Eigen::Map<const Eigen::VectorXd>(y.data(), static_cast<Eigen::Index>(y.size()));
        }

        /// Difference of the directional derivatives at x + r d and x - r d.
        /// Sets @p branch if either point takes another recorded branch.
        [[nodiscard]] Eigen::VectorXd jump(const Eigen::VectorXd& x, const Eigen::VectorXd& d, double r, bool& branch)
        {
            const std::vector<double> dir(d.data(), d.data() + d.size());
            std::array<Eigen::VectorXd, 2> side;
            for (std::size_t k = 0; k < 2; ++k) {
                (void)value(x + (k == 0 ? r : -r) * d);
                branch = branch || m_tape.compare_change_number() != 0;
                const auto dy = m_tape.Forward(1, dir);
                side[k] = Eigen::Map<const Eigen::VectorXd>(dy.data(), static_cast<Eigen::Index>(dy.size()));
            }
            return (side[0] - side[1]).cwiseAbs();
        }

        /// Names the coordinate along which the step is not smooth; empty if none.
        ///
        /// Each coordinate is moved both ways along the solution. A comparison
        /// that changes is a branch. A conditional expression (a clamp, an
        /// atmosphere layer) records no comparison, so the derivative is compared
        /// across the point as well: at a kink the jump does not shrink with the
        /// distance, in a smooth function it does.
        [[nodiscard]] std::string kinkAt(const Eigen::VectorXd& x, const Eigen::MatrixXd& J, const Eigen::MatrixXd& W)
        {
            const auto nq = W.cols();
            Eigen::MatrixXd dir(x.size(), nq);
            dir.topRows(kUnknowns) = W;
            dir.bottomRows(nq) = Eigen::MatrixXd::Identity(nq, nq);
            for (Eigen::Index j = 0; j < nq; ++j) {
                const Eigen::VectorXd d = dir.col(j);
                const Eigen::VectorXd size = J.cwiseAbs() * d.cwiseAbs();
                const double r = m_request.probe_radius * std::max(1.0, magnitude(j));
                bool branch = false;
                const Eigen::VectorXd nearJump = jump(x, d, r, branch);
                if (branch) return "a branch changes with " + coordinateName(j);
                bool ignored = false;
                const Eigen::VectorXd nearerJump = jump(x, d, 0.1 * r, ignored);
                for (Eigen::Index i = 0; i < size.size(); ++i)
                    if (nearerJump(i) > 0.5 * nearJump(i) && nearerJump(i) > m_request.kink_tolerance * size(i) &&
                        nearerJump(i) > kNoise * size.maxCoeff())
                        return "the derivative jumps with " + coordinateName(j);
            }
            return {};
        }

        /// Size of coordinate j that its probe is relative to, in its SI unit.
        /// For the position it is a thousandth of the distance from the origin:
        /// that keeps the probe above rounding and, in Earth-centred axes,
        /// within millimetres, so that it does not reach a breakpoint metres away.
        [[nodiscard]] double magnitude(Eigen::Index j) const
        {
            if (j < 3) return 1.0;
            if (j < 6) return Eigen::Vector3d(*m_addresses[4], *m_addresses[5], *m_addresses[6]).norm() * 1e-3;
            if (j < kState) return std::abs(*m_addresses[static_cast<std::size_t>(7 + j - 6)]);
            const auto& c = m_inputs[static_cast<std::size_t>(j - kState)];
            return std::abs(*m_addresses[kFieldOffset + c.slots.front()] / c.storedPerSI);
        }

        [[nodiscard]] std::string coordinateName(Eigen::Index j) const
        {
            return "'" + m_names.at(static_cast<std::size_t>(j)) + "'";
        }

        /// Rounding in a derivative, relative to the largest term in its column.
        static constexpr double kNoise = 1e-13;

        const Residual& m_residual;          // NOLINT(cppcoreguidelines-avoid-const-or-ref-data-members)
        const Tableau& m_tableau;            // NOLINT(cppcoreguidelines-avoid-const-or-ref-data-members)
        const Eigen::VectorXd& m_Z;          // NOLINT(cppcoreguidelines-avoid-const-or-ref-data-members)
        const Eigen::VectorXd& m_scale;      // NOLINT(cppcoreguidelines-avoid-const-or-ref-data-members)
        const SensitivityRequest& m_request; // NOLINT(cppcoreguidelines-avoid-const-or-ref-data-members)
        std::vector<const double*> m_addresses;
        std::vector<TapeCoordinate> m_inputs; ///< controls, then parameters
        std::vector<std::string> m_names;     ///< state, controls, parameters
        CppAD::ADFun<double> m_tape;
    };

} // namespace Aetherion::ODE::RKMK::Core

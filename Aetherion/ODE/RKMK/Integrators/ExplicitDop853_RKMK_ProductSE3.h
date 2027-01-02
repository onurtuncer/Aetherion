// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// ExplicitDop853_RKMK_ProductSE3.h
//
// Explicit Runge-Kutta-Munthe-Kaas method of order 8 with 12 stages on
// SE(3) x R^n, with the coefficients of DOP853 (Hairer, Norsett and Wanner,
// Solving Ordinary Differential Equations I, 2nd ed., 1993, Section II.5).
//
// For smooth problems that are not stiff, orbits first of all. It has no Newton
// iteration and no tape, so it needs no automatic differentiation. The step is
// fixed. The error estimate of DOP853 is reported and a poor step is marked, and
// the step is never changed for it (ADR-0024). See doc/howto/choose_integrator.rst.
// ------------------------------------------------------------------------------

#pragma once

#include <Aetherion/Math/Lie/SE3.h>
#include <Aetherion/ODE/RKMK/Core/StepErrorLimits.h>

#include <Eigen/Dense>

#include <array>
#include <cmath>
#include <cstddef>
#include <utility>

namespace Aetherion::ODE::RKMK::Integrators {

    /// @brief Coefficients of DOP853, order 8.
    struct Dop853Tableau
    {
        static constexpr std::size_t kStages = 12;

        /// The strictly lower triangle of A by rows, starting at stage 2.
        // clang-format off
        static constexpr std::array<double, kStages * (kStages - 1) / 2> kA{
            0.05260015195876773, // 2
            0.0197250569845379, 0.0591751709536137, // 3
            0.02958758547680685, 0.0, 0.08876275643042054, // 4
            0.2413651341592667, 0.0, -0.8845494793282861, 0.924834003261792, // 5
            0.037037037037037035, 0.0, 0.0, 0.17082860872947386, 0.12546768756682242, // 6
            0.037109375, 0.0, 0.0, 0.17025221101954405, 0.06021653898045596, -0.017578125, // 7
            0.03709200011850479, 0.0, 0.0, 0.17038392571223998, 0.10726203044637328, -0.015319437748624402, 0.008273789163814023, // 8
            0.6241109587160757, 0.0, 0.0, -3.3608926294469414, -0.868219346841726, 27.59209969944671, 20.154067550477894, -43.48988418106996, // 9
            0.47766253643826434, 0.0, 0.0, -2.4881146199716677, -0.590290826836843, 21.230051448181193, 15.279233632882423, -33.28821096898486, -0.020331201708508627, // 10
            -0.9371424300859873, 0.0, 0.0, 5.186372428844064, 1.0914373489967295, -8.149787010746927, -18.52006565999696, 22.739487099350505, 2.4936055526796523, -3.0467644718982196, // 11
            2.273310147516538, 0.0, 0.0, -10.53449546673725, -2.0008720582248625, -17.9589318631188, 27.94888452941996, -2.8589982771350235, -8.87285693353063, 12.360567175794303, 0.6433927460157636, // 12
        };
        // clang-format on
        static constexpr std::array<double, kStages> kB{ 0.054293734116568765, 0.0, 0.0, 0.0, 0.0, 4.450312892752409, 1.8915178993145003, -5.801203960010585, 0.3111643669578199, -0.1521609496625161, 0.20136540080403034, 0.04471061572777259 };
        static constexpr std::array<double, kStages> kC{ 0.0, 0.05260015195876773, 0.0789002279381516, 0.1183503419072274, 0.2816496580927726, 0.3333333333333333, 0.25, 0.3076923076923077, 0.6512820512820513, 0.6, 0.8571428571428571, 1.0 };

        /// Differences to the two embedded methods, of order 5 and 3.
        static constexpr std::array<double, kStages> kE5{ 0.01312004499419488, 0.0, 0.0, 0.0, 0.0, -1.2251564463762044, -0.4957589496572502, 1.6643771824549864, -0.35032884874997366, 0.3341791187130175, 0.08192320648511571, -0.022355307863886294 };
        static constexpr std::array<double, kStages> kE3{ -0.18980075407240762, 0.0, 0.0, 0.0, 0.0, 4.450312892752409, 1.8915178993145003, -5.801203960010585, -0.4226823213237919, -0.1521609496625161, 0.20136540080403034, 0.02265179219836082 };

        /// a(i,j) for j < i, both from 0.
        [[nodiscard]] static constexpr double a(std::size_t i, std::size_t j) noexcept
        {
            return kA[(i * (i - 1) / 2) + j];
        }
    };

    /// @brief Explicit integrator of order 8 on SE(3) x R^EuclidDim, for SixDoFStepper.
    template <class XiField, class FField, int EuclidDim = 7>
    class ExplicitDop853_RKMK_ProductSE3 final
    {
    public:
        using Scalar = double;
        using SE3d = Math::Lie::SE3<double>;
        using Vec6 = Eigen::Matrix<double, 6, 1>;
        using VecE = Eigen::Matrix<double, EuclidDim, 1>;
        using Tableau = Dop853Tableau;

        using Options = Core::StepErrorLimits;

        struct StepResult
        {
            SE3d g1;
            VecE x1{ VecE::Zero() };
            bool converged{ true }; ///< Nothing is iterated; false only if the new state is not finite.

            /// Estimated error of this step: rotation [rad] and translation [m] in body axes, and that of x1. For a
            /// good step it is far too large, because the estimate is of lower order than the step.
            Vec6 pose_error{ Vec6::Zero() };
            VecE state_error{ VecE::Zero() };
            double error_over_limit{ 0.0 }; ///< The largest of them over its limit in the options.
            bool poor{ false };             ///< error_over_limit is above 1. The state may still be used.
        };

        explicit ExplicitDop853_RKMK_ProductSE3(XiField xi, FField f)
            : xi_field_(std::move(xi))
            , f_field_(std::move(f))
        {
        }

        /// @brief One step of length @p h.
        /// @param limits  When to call the step poor. They have no effect on the step.
        StepResult step(double t0, const SE3d& g0, const VecE& x0, double h,
            const Options& limits = Options{}) const
        {
            constexpr std::size_t s = Tableau::kStages;
            std::array<Vec6, s> K; // rates of the algebra coordinate of the pose
            std::array<VecE, s> k;

            for (std::size_t i = 0; i < s; ++i) {
                Vec6 eta = Vec6::Zero();
                VecE dx = VecE::Zero();
                for (std::size_t j = 0; j < i; ++j) {
                    const double a = Tableau::a(i, j);
                    if (a == 0.0) continue;
                    eta += a * K[j];
                    dx += a * k[j];
                }
                eta *= h;
                const VecE x = x0 + (h * dx);
                const SE3d g = g0 * SE3d::Exp(eta);
                const double t = t0 + (Tableau::kC[i] * h);
                K[i] = SE3d::dexp_inv_left(eta, xi_field_(t, g, x.template head<6>().eval()));
                k[i] = f_field_(t, g, x);
            }

            Vec6 eta = Vec6::Zero();
            VecE dx = VecE::Zero();
            Vec6 pose5 = Vec6::Zero(), pose3 = Vec6::Zero();
            VecE state5 = VecE::Zero(), state3 = VecE::Zero();
            for (std::size_t i = 0; i < s; ++i) {
                eta += Tableau::kB[i] * K[i];
                dx += Tableau::kB[i] * k[i];
                pose5 += Tableau::kE5[i] * K[i];
                pose3 += Tableau::kE3[i] * K[i];
                state5 += Tableau::kE5[i] * k[i];
                state3 += Tableau::kE3[i] * k[i];
            }
            StepResult out;
            out.g1 = g0 * SE3d::Exp((h * eta).eval());
            out.x1 = x0 + (h * dx);
            out.converged = out.x1.allFinite() && out.g1.p.allFinite() && out.g1.R.allFinite();

            // The combination of DOP853: |e5|^2 / sqrt(|e5|^2 + 0.01 |e3|^2), for each component.
            const auto estimate = [h](double e5, double e3) {
                const double n = (e5 * e5) + (0.01 * e3 * e3);
                return n == 0.0 ? 0.0 : std::abs(h) * e5 * e5 / std::sqrt(n);
            };
            out.pose_error = pose5.binaryExpr(pose3, estimate);
            out.state_error = state5.binaryExpr(state3, estimate);
            out.error_over_limit = limits.ratio(out.pose_error, out.state_error);
            out.poor = out.error_over_limit > 1.0;
            return out;
        }

    private:
        XiField xi_field_;
        FField f_field_;
    };

} // namespace Aetherion::ODE::RKMK::Integrators

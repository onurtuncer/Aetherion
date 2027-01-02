// ------------------------------------------------------------------------------
// Project: Aetherion
// SPDX-License-Identifier: MIT
// ------------------------------------------------------------------------------
//
// RadauIIA_RKMK_ProductSE3.h
//
// Radau IIA (3-stage, order 5) RKMK stepper on SE(3) x R^EuclidDim.
//
// Mirrors RadauIIA_RKMK_SE3 exactly; only difference is that the residual
// functor is StageResidualIRK_ProductSE3 and StepResult carries both g1
// and x1 (the Euclidean state after the step).
//
// The AD tape of the stage residual
// ---------------------------------
// Newton needs the residual's Jacobian, which comes from a CppAD tape of the
// residual. When the Euclidean field says which of its doubles change between
// steps (Core::TapeParameterised, TapeParameters.h) the integrator keeps that
// tape from one step() to the next and only sets the new start state, time,
// step length and field parameters on it; see
// Core::ParametricCppADResidualJacobian for when it is recorded again. A
// field that does not take part is recorded on every step, as before.
// The kept tape is a cache, not state: it is not copied with the integrator,
// and a step computes the same numbers with or without it. It does make
// step() unsafe to call on one integrator from two threads at once.
//
#pragma once

#include <Aetherion/Math/RequireAD.h>

#include <cassert>
#include <concepts>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#include <cppad/cppad.hpp>

#include <Aetherion/Math/Trace.h>

#include <Aetherion/ODE/RKMK/Core/Tableau.h>
#include <Aetherion/ODE/RKMK/Core/Newton.h>
#include <Aetherion/ODE/RKMK/Core/NewtonOptions.h>
//#include <Aetherion/ODE/RKMK/Core/CppADResidualJacobian.h>
#include <Aetherion/ODE/RKMK/Core/LinearizeProductStep.h>
#include <Aetherion/ODE/RKMK/Core/StageResidualIRKProductSE3.h>
#include <Aetherion/ODE/RKMK/Core/StepLinearization.h>
#include <Aetherion/Math/Lie/SE3.h>
#include <Aetherion/Math/Lie/SE3EigenInterop.h>

namespace Aetherion::ODE::RKMK::Integrators {

    namespace Lie = Aetherion::Math::Lie;
    namespace Core = Aetherion::ODE::RKMK::Core;

    template <class XiField, class FField, int EuclidDim = 7>
    class RadauIIA_RKMK_ProductSE3 final
    {
    public:
        using Scalar = double;
        static constexpr int Stages = 3;

        using Tableau = Core::ButcherTableau<Scalar, Stages>;
        using SE3d = Lie::SE3<Scalar>;
        using VecE = Eigen::Matrix<Scalar, EuclidDim, 1>;

        // Hoisted to class scope -- MSVC resolves constexpr members here
        // but not inside function-body using-declarations.
        using Residual = Core::StageResidualIRK_ProductSE3<Stages, EuclidDim, XiField, FField, Tableau>;

        static constexpr int BlockDim = 6 + EuclidDim;
        static constexpr int NewtonDim = Stages * BlockDim;

        /// True when the stage residual's tape is kept across steps.
        static constexpr bool kKeepsTape = Core::TapeParameterised<Residual>;

        using Options = Core::NewtonOptions;

        struct StepResult
        {
            SE3d g1;
            VecE x1{ VecE::Zero() };
            bool converged{ false };
            int iters{ 0 };
            double residual_norm{ 0.0 };
            int residual_evals{ 0 }; ///< Zero-order sweeps of the stage residual's tape in this step.
            int jacobian_evals{ 0 }; ///< Jacobians of the stage residual taken in this step.
            int tapes_recorded{ 0 }; ///< Times the stage residual was recorded on a tape in this step.
        };

        explicit RadauIIA_RKMK_ProductSE3(XiField xi, FField f)
            : xi_field_(std::move(xi))
            , f_field_(std::move(f))
            , tableau_(Tableau::radau_iia_3stage_order5())
        {
        }

        /// @brief Replace the Euclidean field (its controls, gust, ... have
        /// changed) without giving up the tape kept for it.
        void setVectorField(const FField& f)
            requires std::assignable_from<FField&, const FField&>
        {
            f_field_ = f;
        }

        StepResult step(
            double t0,
            const SE3d& g0,
            const VecE& x0,
            double h,
            const Core::NewtonOptions& opt = Core::NewtonOptions{}) const
        {
            Eigen::VectorXd sol(NewtonDim);
            return solve(t0, g0, x0, h, opt, sol);
        }

        /// @brief A step, what it was made from, and its derivative.
        class Linearization
        {
        public:
            [[nodiscard]] const Core::StepLinearization<StepResult>& operator*() const noexcept { return m_value; }
            [[nodiscard]] const Core::StepLinearization<StepResult>* operator->() const noexcept { return &m_value; }

        private:
            friend class RadauIIA_RKMK_ProductSE3;
            Linearization(Core::StepLinearization<StepResult> value, std::shared_ptr<const Residual> from)
                : m_value(std::move(value))
                , m_from(std::move(from))
            {
            }
            Core::StepLinearization<StepResult> m_value;
            std::shared_ptr<const Residual> m_from;
        };

        /// @brief Take the step and differentiate it (ADR-0011, ADR-0012).
        ///
        /// The step is that of step(), bit for bit. The derivative is taken at
        /// the accepted stages with a tape and factorization of its own. The
        /// inputs of @p request are tape parameters of the Euclidean field.
        /// @param euclidean Names and units of the Euclidean state; numbered
        ///                  names without units if empty.
        /// @throws std::invalid_argument for h <= 0 or a request that does not
        ///         fit the field. Every other failure is a status.
        [[nodiscard]] Linearization linearize(
            double t0,
            const SE3d& g0,
            const VecE& x0,
            double h,
            const Core::SensitivityRequest& request,
            const Core::NewtonOptions& opt = Core::NewtonOptions{},
            std::vector<Core::TapeCoordinate> euclidean = {}) const
            requires kKeepsTape
        {
            if (!(h > 0.0)) throw std::invalid_argument("linearize: the step length must be positive");
            if (euclidean.empty())
                for (int i = 0; i < EuclidDim; ++i) euclidean.push_back({ "y" + std::to_string(i), "", "", {} });
            if (euclidean.size() != static_cast<std::size_t>(EuclidDim))
                throw std::invalid_argument("linearize: one name per Euclidean component is needed");

            Eigen::VectorXd sol(NewtonDim);
            StepResult step = solve(t0, g0, x0, h, opt, sol);
            const auto from = residualOf(t0, g0, x0, h);
            const Eigen::VectorXd scale = opt.unknown_scale.empty()
                                              ? Eigen::VectorXd()
                                              : Eigen::VectorXd(Eigen::Map<const Eigen::VectorXd>(
                                                    opt.unknown_scale.data(), NewtonDim));
            auto state = Core::ProductStateCoordinates(std::move(euclidean));
            Core::ProductStepLinearizer<Residual, Tableau> linearizer(*from, tableau_, sol, scale, state, request);

            typename Core::ProductStepLinearizer<Residual, Tableau>::Outcome out;
            if (request.event_in_step)
                out.status = Core::SensitivityStatus::UnsupportedEvent;
            else if (!step.converged)
                out.status = Core::SensitivityStatus::PrimalNotConverged;
            else
                out = linearizer.run();
            out.diagnostics.primal_residual = step.residual_norm;
            return Linearization(
                Core::StepLinearization<StepResult>(std::move(step),
                    { std::move(state), request.controls, request.parameters },
                    out.status, std::move(out.diagnostics), std::move(out.derivative)),
                from);
        }

        /// @brief True if @p lin is the linearization of the step this
        ///        integrator would take now from these inputs: same start state,
        ///        time and step length, and a field with the same inputs and
        ///        constants, bit for bit.
        [[nodiscard]] bool describes(
            const Linearization& lin, double t0, const SE3d& g0, const VecE& x0, double h) const
            requires kKeepsTape
        {
            const auto now = residualOf(t0, g0, x0, h);
            if (!now->tapeConstantsIdentical(*lin.m_from)) return false;
            std::vector<double> a;
            std::vector<double> b;
            now->forEachTapeParameter([&a](const double& v) { a.push_back(v); });
            lin.m_from->forEachTapeParameter([&b](const double& v) { b.push_back(v); });
            if (a.size() != b.size()) return false;
            for (std::size_t i = 0; i < a.size(); ++i)
                if (!Core::BitIdentical(a[i], b[i])) return false;
            return true;
        }

    private:
        [[nodiscard]] std::shared_ptr<const Residual> residualOf(
            double t0, const SE3d& g0, const VecE& x0, double h) const
        {
            return std::make_shared<const Residual>(Lie::detail::extract_q_double(g0),
                Lie::detail::extract_p_double(g0), Eigen::VectorXd(x0), t0, h, tableau_, xi_field_, f_field_);
        }

        /// The step; @p sol is left at the accepted stages.
        StepResult solve(
            double t0,
            const SE3d& g0,
            const VecE& x0,
            double h,
            const Core::NewtonOptions& opt,
            Eigen::VectorXd& sol) const
        {
            AETHERION_ZONE("Radau IIA step");
            const Eigen::Quaterniond q0 = Lie::detail::extract_q_double(g0);
            const Eigen::Vector3d p0 = Lie::detail::extract_p_double(g0);

            Eigen::VectorXd x0d(EuclidDim);
            for (int i = 0; i < EuclidDim; ++i) x0d(i) = x0(i);

            sol.setZero();
            {
                // const Eigen::Matrix<double, 6, 1> v0 =
                //     xi_field_(t0, g0, x0).template head<6>();
                AETHERION_ZONE("initial guess");
                const Eigen::Matrix<double, 6, 1> xi0 = x0.template head<6>();
                const Eigen::Matrix<double, 6, 1> v0 = xi_field_(t0, g0, xi0);
                const VecE f0 = f_field_(t0, g0, x0);
                for (int i = 0; i < Stages; ++i) {
                    const int base = i * BlockDim;
                    sol.template segment<6>(base) = h * v0;
                    sol.template segment<EuclidDim>(base + 6) = h * f0;
                }
            }

            Residual residual(q0, p0, x0d, t0, h, tableau_, xi_field_, f_field_);

            StepResult out;
            Core::NewtonResult newton_res;
            if constexpr (kKeepsTape) {
                if (!kept_.eval) kept_.eval = std::make_unique<KeptEvaluator>(NewtonDim);
                KeptEvaluator& eval = *kept_.eval;
                const int residuals = eval.residual_count();
                const int jacobians = eval.jacobian_count();
                const int tapes = eval.tape_count();
                eval.bind(residual);
                eval.set_jacobian_single_sweep(opt.jacobian_single_sweep);
                newton_res = Core::NewtonSolve(eval, sol, opt);
                out.residual_evals = eval.residual_count() - residuals;
                out.jacobian_evals = eval.jacobian_count() - jacobians;
                out.tapes_recorded = eval.tape_count() - tapes;
            } else {
                Core::CppADResidualJacobian<Residual> eval(residual, NewtonDim);
                eval.set_jacobian_single_sweep(opt.jacobian_single_sweep);
                newton_res = Core::NewtonSolve(eval, sol, opt);
                out.residual_evals = eval.residual_count();
                out.jacobian_evals = eval.jacobian_count();
                out.tapes_recorded = eval.tape_count();
            }
            out.converged = newton_res.converged;
            out.iters = newton_res.iters;
            AETHERION_TRACE_COUNT("Newton iterations", out.iters);
            AETHERION_TRACE_COUNT("residual evaluations", out.residual_evals);
            AETHERION_TRACE_COUNT("Jacobian evaluations", out.jacobian_evals);
            AETHERION_TRACE_COUNT("tape recordings", out.tapes_recorded);

            {
                // Residual of the function itself (no tape) at the solution.
                // Newton judged convergence on the taped residual; the step is
                // judged here, with the solver's own tolerance, on the real one.
                // The evaluator re-records its tape whenever a branch changes,
                // so the two agree; this is the check that they did.
                AETHERION_ZONE("residual check");
                Residual residual_chk(q0, p0, x0d, t0, h, tableau_, xi_field_, f_field_);
                // In the norm Newton judged by (scaled per component when the options ask for it).
                out.residual_norm = Core::scaled_norm(residual_chk(sol), opt.residual_scale);
                const double thresh = opt.abs_tol + opt.rel_tol * newton_res.r0_norm;
                if (out.converged && !(out.residual_norm <= opt.stagnation_residual_factor * thresh))
                    out.converged = false;
            }

            Eigen::Matrix<double, 6, 1> Delta_xi = Eigen::Matrix<double, 6, 1>::Zero();
            VecE Delta_u = VecE::Zero();
            for (int i = 0; i < Stages; ++i) {
                const int base = i * BlockDim;
                const double bi = tableau_.b(i);
                Delta_xi.noalias() += bi * sol.template segment<6>(base);
                Delta_u.noalias() += bi * sol.template segment<EuclidDim>(base + 6);
            }

            out.g1 = g0 * SE3d::Exp(Delta_xi);
            out.x1 = x0 + Delta_u;
            return out;
        }

        // The evaluator holding the kept tape. A copy of the integrator starts
        // without one and records its own.
        struct NoKeptEvaluator
        {};
        template <class R>
        struct KeptEvaluatorOf
        {
            using type = NoKeptEvaluator;
        };
        template <class R>
            requires Core::TapeParameterised<R>
        struct KeptEvaluatorOf<R>
        {
            using type = Core::ParametricCppADResidualJacobian<R>;
        };
        using KeptEvaluator = typename KeptEvaluatorOf<Residual>::type;

        struct KeptTape
        {
            std::unique_ptr<KeptEvaluator> eval;

            KeptTape() = default;
            ~KeptTape() = default;
            KeptTape(const KeptTape& /*other*/) noexcept {}
            KeptTape& operator=(const KeptTape& other) noexcept
            {
                if (this != &other) eval.reset();
                return *this;
            }
            KeptTape(KeptTape&&) noexcept = default;
            KeptTape& operator=(KeptTape&&) noexcept = default;
        };

        XiField xi_field_;
        FField f_field_;
        Tableau tableau_;
        mutable KeptTape kept_;
    };

} // namespace Aetherion::ODE::RKMK::Integrators
//// ------------------------------------------------------------------------------
//// Project: Aetherion
//// SPDX-License-Identifier: MIT
//// ------------------------------------------------------------------------------
////
//// RadauIIA_RKMK_ProductSE3.h
////
//// Radau IIA (3-stage, order 5) RKMK stepper on SE(3) x R^EuclidDim.
////
//// Mirrors RadauIIA_RKMK_SE3 exactly; only difference is that the residual
//// functor is StageResidualIRK_ProductSE3 and StepResult carries both g1
//// and x1 (the Euclidean state after the step).
////
//#pragma once
//
//#include <cassert>
//#include <utility>
//#include <vector>
//
//#include <Eigen/Dense>
//#include <cppad/cppad.hpp>
//
//#include <Aetherion/ODE/RKMK/Core/Tableau.h>
//#include <Aetherion/ODE/RKMK/Core/Newton.h>
//#include <Aetherion/ODE/RKMK/Core/NewtonOptions.h>
//#include <Aetherion/ODE/RKMK/Core/StageResidualIRKProductSE3.h>
//#include <Aetherion/Math/Lie/SE3.h>
//#include <Aetherion/Math/Lie/SE3EigenInterop.h>
//
//namespace Aetherion::ODE::RKMK::Integrators {
//
//    namespace Lie = Aetherion::Math::Lie;
//
//    template<class XiField, class FField, int EuclidDim = 7>
//    class RadauIIA_RKMK_ProductSE3 final {
//    public:
//        using Scalar = double;
//        static constexpr int Stages = 3;
//
//        using Tableau = Aetherion::ODE::RKMK::Core::ButcherTableau<Scalar, Stages>;
//        using SE3d = Lie::SE3<Scalar>;
//        using VecE = Eigen::Matrix<Scalar, EuclidDim, 1>;
//
//        static constexpr int BlockDim = 6 + EuclidDim;
//        static constexpr int NewtonDim = Stages * BlockDim;
//
//        struct StepResult {
//            SE3d g1{};
//            VecE x1{ VecE::Zero() };      // [nu_B(6); m(1)] after step
//            bool   converged{ false };
//            int    iters{ 0 };
//            double residual_norm{ 0.0 };
//        };
//
//        explicit RadauIIA_RKMK_ProductSE3(XiField xi, FField f)
//            : xi_field_(std::move(xi))
//            , f_field_(std::move(f))
//            , tableau_(Tableau::radau_iia_3stage_order5())
//        {
//        }
//
//        // step(t0, g0, x0, h, opt) -> StepResult
//        StepResult step(double t0,
//            const SE3d& g0,
//            const VecE& x0,
//            double h,
//            const Aetherion::ODE::RKMK::Core::NewtonOptions& opt =
//            Aetherion::ODE::RKMK::Core::NewtonOptions{}) const
//        {
//            namespace Core = Aetherion::ODE::RKMK::Core;
//
//            const Eigen::Quaterniond q0 = Lie::detail::extract_q_double(g0);
//            const Eigen::Vector3d    p0 = Lie::detail::extract_p_double(g0);
//
//            // x0 as dynamic vector for residual constructor
//            Eigen::VectorXd x0d(EuclidDim);
//            for (int i = 0; i < EuclidDim; ++i) x0d(i) = x0(i);
//
//            using Residual = Core::StageResidualIRK_ProductSE3<
//                Stages, EuclidDim, XiField, FField, Tableau>;
//
//            Residual residual(q0, p0, x0d, t0, h, tableau_, xi_field_, f_field_);
//
//            // Initial guess: xi_i = h*xi_field(t0,g0,x0), u_i = h*f_field(t0,g0,x0)
//            Eigen::VectorXd sol(NewtonDim);
//            sol.setZero();
//            {
//                const Eigen::Matrix<double, EuclidDim, 1> v0 =
//                    xi_field_(static_cast<double>(t0), g0, x0);
//                const Eigen::Matrix<double, EuclidDim, 1> f0 =
//                    f_field_(static_cast<double>(t0), g0, x0);
//                for (int i = 0; i < Stages; ++i) {
//                    const int base = i * BlockDim;
//                    sol.segment<6>(base) = h * v0.template head<6>();
//                    sol.segment<EuclidDim>(base + 6) = h * f0;
//                }
//            }
//
//            // CppAD tape + Newton solve
//            detail::CppADResidualJacobian<Residual> eval(std::move(residual), NewtonDim);
//            const auto newton_res = Core::NewtonSolve(eval, sol, opt);
//
//            StepResult out;
//            if constexpr (requires { newton_res.converged; })
//                out.converged = newton_res.converged;
//            if constexpr (requires { newton_res.iters; })
//                out.iters = newton_res.iters;
//
//            // Residual norm check
//            {
//                Residual residual_chk(q0, p0, x0d, t0, h, tableau_, xi_field_, f_field_);
//                out.residual_norm =
//                    residual_chk.template operator() < double > (sol).norm();
//            }
//
//            // SE(3) update:  g1 = g0 * Exp(Delta_xi)
//            Eigen::Matrix<double, 6, 1> Delta_xi = Eigen::Matrix<double, 6, 1>::Zero();
//            VecE Delta_u = VecE::Zero();
//            for (int i = 0; i < Stages; ++i) {
//                const int base = i * BlockDim;
//                const double bi = tableau_.b(i);
//                Delta_xi.noalias() += bi * sol.template segment<6>(base);
//                Delta_u.noalias() += bi * sol.template segment<EuclidDim>(base + 6);
//            }
//
//            out.g1 = g0 * SE3d::Exp(Delta_xi);
//            out.x1 = x0 + Delta_u;
//            return out;
//        }
//
//    private:
//        XiField xi_field_;
//        FField  f_field_;
//        Tableau tableau_;
//    };
//
//} // namespace Aetherion::ODE::RKMK::Integrators
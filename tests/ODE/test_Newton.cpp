// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

//
// Catch2 tests for: Aetherion/ODE/RKMK/Core/Newton.h

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>

#include <Eigen/Dense>
#include <cppad/cppad.hpp>

#include <Aetherion/ODE/RKMK/Core/Newton.h>

namespace {
    using Catch::Approx;
    namespace Core = Aetherion::ODE::RKMK::Core;

    inline bool finite_vec(const Eigen::VectorXd& v)
    {
        for (int i = 0; i < v.size(); ++i) {
            if (!std::isfinite(v(i))) return false;
        }
        return true;
    }

    struct SqrtSystemFunctor
    {
        template <class S>
        Eigen::Matrix<S, Eigen::Dynamic, 1>
        operator()(const Eigen::Matrix<S, Eigen::Dynamic, 1>& x) const
        {
            Eigen::Matrix<S, Eigen::Dynamic, 1> r(2);
            r(0) = x(0) * x(0) - S(2);
            r(1) = x(1) * x(1) - S(3);
            return r;
        }
    };
} // namespace

TEST_CASE("NewtonSolve: solves scalar x^2 - 2 = 0", "[newton]")
{
    Eigen::VectorXd x(1);
    x(0) = 1.0;

    auto eval = [&](const Eigen::VectorXd& xin, Eigen::VectorXd& r, Eigen::MatrixXd& J) {
        r.resize(1);
        J.resize(1, 1);
        r(0) = xin(0) * xin(0) - 2.0;
        J(0, 0) = 2.0 * xin(0);
    };

    Core::NewtonOptions opt;
    opt.max_iters = 30;
    opt.abs_tol = 1e-14;
    opt.rel_tol = 1e-14;
    opt.step_tol = 1e-14;
    opt.use_damping = true;

    const auto res = Core::NewtonSolve(eval, x, opt);

    REQUIRE(res.converged);
    REQUIRE(std::isfinite(x(0)));
    REQUIRE(x(0) == Approx(std::sqrt(2.0)).margin(1e-12));
    REQUIRE(res.r_norm == Approx(0.0).margin(1e-12));
}

TEST_CASE("NewtonSolve: solves a linear 2x2 system in one Newton step", "[newton]")
{
    Eigen::Matrix2d A;
    A << 3.0, 1.0,
        1.0, 2.0;
    Eigen::Vector2d b;
    b << 1.0, 0.0;

    Eigen::VectorXd x(2);
    x << 0.0, 0.0;

    auto eval = [&](const Eigen::VectorXd& xin, Eigen::VectorXd& r, Eigen::MatrixXd& J) {
        r = A * xin - b;
        J = A;
    };

    Core::NewtonOptions opt;
    opt.max_iters = 5;
    opt.abs_tol = 1e-14;
    opt.rel_tol = 0.0;
    opt.use_damping = false;

    const auto res = Core::NewtonSolve(eval, x, opt);

    const Eigen::Vector2d x_ref = A.fullPivLu().solve(b);

    REQUIRE(res.converged);
    REQUIRE((x - x_ref).norm() == Approx(0.0).margin(1e-13));
}

TEST_CASE("NewtonSolveRJ: wrapper works (same linear system)", "[newton]")
{
    Eigen::Matrix2d A;
    A << 4.0, -1.0,
        -2.0, 3.0;

    Eigen::Vector2d b;
    b << 2.0, -1.0;

    Eigen::VectorXd x(2);
    x << 10.0, -10.0;

    auto residual = [&](const Eigen::VectorXd& xin, Eigen::VectorXd& r) { r = A * xin - b; };
    auto jacobian = [&](const Eigen::VectorXd&, Eigen::MatrixXd& J) { J = A; };

    Core::NewtonOptions opt;
    opt.max_iters = 10;
    opt.abs_tol = 1e-14;
    opt.rel_tol = 0.0;
    opt.use_damping = true;

    const auto res = Core::NewtonSolveRJ(residual, jacobian, x, opt);

    const Eigen::Vector2d x_ref = A.fullPivLu().solve(b);

    REQUIRE(res.converged);
    REQUIRE((x - x_ref).norm() == Approx(0.0).margin(1e-12));
}

TEST_CASE("NewtonSolve: line-search fails when residual cannot decrease", "[newton]")
{
    // r(x) = 1 (constant), J(x) = 1 -> ||r|| never decreases for any step.
    Eigen::VectorXd x(1);
    x(0) = 0.0;

    auto eval = [&](const Eigen::VectorXd&, Eigen::VectorXd& r, Eigen::MatrixXd& J) {
        r.resize(1);
        J.resize(1, 1);
        r(0) = 1.0;
        J(0, 0) = 1.0;
    };

    Core::NewtonOptions opt;
    opt.max_iters = 10;
    opt.use_damping = true;
    opt.sufficient_decrease = 0.9;
    opt.damping_init = 1.0;
    opt.damping_shrink = 0.5;

    // CRITICAL: make damping_min high so the line-search aborts immediately
    // after the first shrink (1.0 -> 0.5 < 0.9), triggering early failure.
    opt.damping_min = 0.9;
    opt.max_line_search_iters = 10;
    opt.throw_on_fail = false;

    const auto res = Core::NewtonSolve(eval, x, opt);

    REQUIRE_FALSE(res.converged);
    REQUIRE(res.iters == 1); // now matches the implementation's early-return path
}


TEST_CASE("NewtonSolve: reaches max_iters without throwing when throw_on_fail=false", "[newton]")
{
    // No real root: x^2 + 1 = 0
    Eigen::VectorXd x(1);
    x(0) = 0.1;

    auto eval = [&](const Eigen::VectorXd& xin, Eigen::VectorXd& r, Eigen::MatrixXd& J) {
        r.resize(1);
        J.resize(1, 1);
        r(0) = xin(0) * xin(0) + 1.0;
        J(0, 0) = 2.0 * xin(0);
    };

    Core::NewtonOptions opt;
    opt.max_iters = 3;
    opt.use_damping = false;
    opt.throw_on_fail = false;

    const auto res = Core::NewtonSolve(eval, x, opt);

    REQUIRE_FALSE(res.converged);
    REQUIRE(res.iters == opt.max_iters);
    REQUIRE(std::isfinite(res.r_norm));
}

TEST_CASE("NewtonSolve: throws on max_iters when throw_on_fail=true", "[newton]")
{
    Eigen::VectorXd x(1);
    x(0) = 0.1;

    auto eval = [&](const Eigen::VectorXd& xin, Eigen::VectorXd& r, Eigen::MatrixXd& J) {
        r.resize(1);
        J.resize(1, 1);
        r(0) = xin(0) * xin(0) + 1.0;
        J(0, 0) = 2.0 * xin(0);
    };

    Core::NewtonOptions opt;
    opt.max_iters = 2;
    opt.use_damping = false;
    opt.throw_on_fail = true;

    REQUIRE_THROWS_AS(Core::NewtonSolve(eval, x, opt), std::runtime_error);
}

TEST_CASE("CppADResidualJacobian: NewtonSolve converges using AD Jacobian", "[newton][cppad]")
{
    Core::CppADResidualJacobian eval(SqrtSystemFunctor{}, /*n=*/2);

    Eigen::VectorXd x(2);
    x << 1.4, 1.8;

    Core::NewtonOptions opt;
    opt.max_iters = 30;
    opt.abs_tol = 1e-14;
    opt.rel_tol = 1e-14;
    opt.step_tol = 1e-14;
    opt.use_damping = true;
    opt.throw_on_fail = false;

    const auto res = Core::NewtonSolve(eval, x, opt);

    REQUIRE(res.converged);
    REQUIRE(finite_vec(x));
    REQUIRE(x(0) == Approx(std::sqrt(2.0)).margin(1e-12));
    REQUIRE(x(1) == Approx(std::sqrt(3.0)).margin(1e-12));
}

TEST_CASE("NewtonSolve: line-search failure throws when throw_on_fail=true", "[newton]")
{
    Eigen::VectorXd x(1);
    x(0) = 0.0;

    auto eval = [&](const Eigen::VectorXd&, Eigen::VectorXd& r, Eigen::MatrixXd& J) {
        r.resize(1);
        J.resize(1, 1);
        r(0) = 1.0;
        J(0, 0) = 1.0;
    };

    Core::NewtonOptions opt;
    opt.max_iters = 10;
    opt.use_damping = true;
    opt.sufficient_decrease = 0.9;
    opt.damping_init = 1.0;
    opt.damping_shrink = 0.5;
    opt.damping_min = 0.9;
    opt.max_line_search_iters = 10;
    opt.throw_on_fail = true;

    REQUIRE_THROWS_AS(Core::NewtonSolve(eval, x, opt), std::runtime_error);
}

TEST_CASE("NewtonSolve: exhausted line search still takes the last damped step", "[newton]")
{
    // Constant residual: no step is ever accepted by the sufficient-decrease
    // test, but with a single line-search iteration lambda (0.5) stays above
    // damping_min, so the damped step is taken anyway and iteration goes on.
    Eigen::VectorXd x(1);
    x(0) = 0.0;

    auto eval = [&](const Eigen::VectorXd&, Eigen::VectorXd& r, Eigen::MatrixXd& J) {
        r.resize(1);
        J.resize(1, 1);
        r(0) = 1.0;
        J(0, 0) = 1.0;
    };

    Core::NewtonOptions opt;
    opt.max_iters = 3;
    opt.use_damping = true;
    opt.sufficient_decrease = 0.9;
    opt.damping_init = 1.0;
    opt.damping_shrink = 0.5;
    opt.damping_min = 1e-6;
    opt.max_line_search_iters = 1;
    opt.throw_on_fail = false;

    const auto res = Core::NewtonSolve(eval, x, opt);

    REQUIRE_FALSE(res.converged);
    REQUIRE(res.last_lambda == Approx(0.5));
    // Three damped steps of 0.5 * dx, dx = -1 each time.
    REQUIRE(x(0) == Approx(-1.5));
}

TEST_CASE("NewtonSolve: empty unknown vector", "[newton]")
{
    auto eval = [](const Eigen::VectorXd&, Eigen::VectorXd&, Eigen::MatrixXd&) {};
    Eigen::VectorXd x;

    Core::NewtonOptions opt;
    opt.throw_on_fail = true;
    REQUIRE_THROWS_AS(Core::NewtonSolve(eval, x, opt), std::invalid_argument);

    opt.throw_on_fail = false;
    const auto res = Core::NewtonSolve(eval, x, opt);
    REQUIRE_FALSE(res.converged);
    REQUIRE(res.iters == 0);
}

// -----------------------------------------------------------------------------
// Regression: the returned iterate is the one whose convergence is reported.
//
// The loop checks convergence before each correction and never after the last
// one it may take. With max_iters = 1 the single undamped step on a linear
// residual lands exactly on the root; the result used to say converged = false
// with r_norm of the previous iterate (1), and threw with throw_on_fail.
// -----------------------------------------------------------------------------

namespace {
    void linear_eval(const Eigen::VectorXd& xin, Eigen::VectorXd& r, Eigen::MatrixXd& J)
    {
        r.resize(1);
        J.resize(1, 1);
        r(0) = xin(0) - 1.0;
        J(0, 0) = 1.0;
    }
}

TEST_CASE("NewtonSolve: a root reached on the last permitted iteration is reported as converged",
    "[newton][regression]")
{
    Core::NewtonOptions opt;
    opt.max_iters = 1;

    SECTION("undamped")
    {
        opt.use_damping = false;
        Eigen::VectorXd x(1);
        x(0) = 0.0;
        const auto res = Core::NewtonSolve(linear_eval, x, opt);
        CHECK(x(0) == Approx(1.0));
        CHECK(res.converged);
        CHECK(res.iters == 1);
        CHECK(res.r_norm == Approx(0.0).margin(1e-15));
    }

    SECTION("damped")
    {
        opt.use_damping = true;
        Eigen::VectorXd x(1);
        x(0) = 0.0;
        const auto res = Core::NewtonSolve(linear_eval, x, opt);
        CHECK(x(0) == Approx(1.0));
        CHECK(res.converged);
        CHECK(res.r_norm == Approx(0.0).margin(1e-15));
    }

    SECTION("throw_on_fail does not throw for a converged final iterate")
    {
        opt.use_damping = false;
        opt.throw_on_fail = true;
        Eigen::VectorXd x(1);
        x(0) = 0.0;
        REQUIRE_NOTHROW(Core::NewtonSolve(linear_eval, x, opt));
    }
}

TEST_CASE("NewtonSolve: an unconverged result describes the returned iterate", "[newton][regression]")
{
    // x^2 - 2 from x = 1 with one step lands on 1.5, residual 0.25: still not
    // converged, and r_norm must be 0.25 (the returned x), not 1 (the start).
    auto eval = [](const Eigen::VectorXd& xin, Eigen::VectorXd& r, Eigen::MatrixXd& J) {
        r.resize(1);
        J.resize(1, 1);
        r(0) = xin(0) * xin(0) - 2.0;
        J(0, 0) = 2.0 * xin(0);
    };
    Core::NewtonOptions opt;
    opt.max_iters = 1;
    opt.use_damping = false;
    opt.abs_tol = 1e-12;
    opt.rel_tol = 0.0;
    opt.step_tol = 0.0;
    Eigen::VectorXd x(1);
    x(0) = 1.0;
    const auto res = Core::NewtonSolve(eval, x, opt);
    CHECK(x(0) == Approx(1.5));
    CHECK_FALSE(res.converged);
    CHECK(res.r_norm == Approx(0.25));
}

// -----------------------------------------------------------------------------
// Regression (audit F01): the taped evaluator follows the functor's branches.
//
// The tape used to be recorded once and reused for every point: a functor
// with a branch evaluated at a point on the other side of it returned the
// recorded branch's residual and Jacobian. CppAD records comparisons made on
// AD values and reports through compare_change_number() when one goes the
// other way; the evaluator now re-records its tape at that point.
// -----------------------------------------------------------------------------

namespace {
    struct BranchFunctor
    {
        template <class S>
        Eigen::Matrix<S, Eigen::Dynamic, 1>
        operator()(const Eigen::Matrix<S, Eigen::Dynamic, 1>& x) const
        {
            Eigen::Matrix<S, Eigen::Dynamic, 1> r(1);
            if (x(0) < S(1.0))
                r(0) = x(0) - S(2.0); // slope 1
            else
                r(0) = S(2.0) * x(0) - S(3.0); // slope 2
            return r;
        }
    };
    struct BranchFunctorFixed
    {
        template <class S>
        Eigen::Matrix<S, 1, 1> operator()(const Eigen::Matrix<S, 1, 1>& x) const
        {
            Eigen::Matrix<S, 1, 1> r;
            if (x(0) < S(1.0))
                r(0) = x(0) - S(2.0);
            else
                r(0) = S(2.0) * x(0) - S(3.0);
            return r;
        }
    };
}

TEST_CASE("CppADResidualJacobian: re-records the tape when a branch changes", "[newton][cppad][regression]")
{
    Core::CppADResidualJacobian<BranchFunctor> eval(BranchFunctor{}, 1);
    Eigen::VectorXd x(1), r;
    Eigen::MatrixXd J;

    x(0) = 0.0; // first branch: the tape is recorded here
    eval(x, r, J);
    CHECK(r(0) == Approx(-2.0));
    CHECK(J(0, 0) == Approx(1.0));
    CHECK(eval.retape_count() == 0);

    x(0) = 0.5; // same branch: no re-recording
    eval(x, r, J);
    CHECK(r(0) == Approx(-1.5));
    CHECK(eval.retape_count() == 0);

    x(0) = 2.0; // other branch: used to give 0 and slope 1
    eval(x, r, J);
    CHECK(r(0) == Approx(1.0));
    CHECK(J(0, 0) == Approx(2.0));
    CHECK(eval.retape_count() == 1);

    x(0) = 0.0; // and back
    eval(x, r, J);
    CHECK(r(0) == Approx(-2.0));
    CHECK(J(0, 0) == Approx(1.0));
    CHECK(eval.retape_count() == 2);
}

TEST_CASE("FixedCppADResidualJacobian: re-records the tape when a branch changes", "[newton][cppad][regression]")
{
    Core::FixedCppADResidualJacobian<1, BranchFunctorFixed> eval(BranchFunctorFixed{});
    Eigen::Matrix<double, 1, 1> x, r;
    Eigen::Matrix<double, 1, 1> J;

    x(0) = 0.0;
    eval(x, r, J);
    CHECK(r(0) == Approx(-2.0));
    CHECK(J(0, 0) == Approx(1.0));

    x(0) = 2.0;
    eval(x, r, J);
    CHECK(r(0) == Approx(1.0));
    CHECK(J(0, 0) == Approx(2.0));
    CHECK(eval.retape_count() == 1);
}

TEST_CASE("NewtonSolve on a taped functor converges on the branch the root lies in", "[newton][cppad][regression]")
{
    // Root of the branch functor: 2x - 3 = 0 -> x = 1.5 (second branch).
    // Starting in the first branch, the frozen tape solved x - 2 = 0 instead.
    Core::CppADResidualJacobian<BranchFunctor> eval(BranchFunctor{}, 1);
    Eigen::VectorXd x(1);
    x(0) = 0.0;
    Core::NewtonOptions opt;
    opt.max_iters = 20;
    opt.abs_tol = 1e-12;
    opt.rel_tol = 1e-12;
    const auto res = Core::NewtonSolve(eval, x, opt);
    REQUIRE(res.converged);
    CHECK(x(0) == Approx(1.5).margin(1e-10));
    CHECK(BranchFunctor{}.template operator()<double>(x)(0) == Approx(0.0).margin(1e-10));
}

// -----------------------------------------------------------------------------
// Second pre-DOI audit, finding N08: a stale tape whose arithmetic is invalid
// where it is asked about. sqrt(-x) for x < 0 and sqrt(x) otherwise is defined
// everywhere, but its tape recorded at x = -1 evaluates sqrt(-1) at x = +1.
// Without NDEBUG, CppAD's NaN check stopped that evaluation before
// compare_change_number() could report the stale branch, so the evaluator never
// re-recorded. These cases matter most in an assertion-enabled build (the
// sanitizer and Debug configurations); in Release they pinned the result
// already.
// -----------------------------------------------------------------------------
namespace {
    struct SqrtBranches
    {
        template <class S>
        Eigen::Matrix<S, Eigen::Dynamic, 1> operator()(const Eigen::Matrix<S, Eigen::Dynamic, 1>& x) const
        {
            using std::sqrt;
            Eigen::Matrix<S, Eigen::Dynamic, 1> r(1);
            r(0) = x(0) < S(0) ? S(sqrt(-x(0))) : S(sqrt(x(0)));
            return r;
        }
    };
    struct SqrtBranchesFixed
    {
        template <class S>
        Eigen::Matrix<S, 1, 1> operator()(const Eigen::Matrix<S, 1, 1>& x) const
        {
            using std::sqrt;
            Eigen::Matrix<S, 1, 1> r;
            r(0) = x(0) < S(0) ? S(sqrt(-x(0))) : S(sqrt(x(0)));
            return r;
        }
    };
    struct SqrtEverywhere
    {
        template <class S>
        Eigen::Matrix<S, 1, 1> operator()(const Eigen::Matrix<S, 1, 1>& x) const
        {
            using std::sqrt;
            Eigen::Matrix<S, 1, 1> r;
            r(0) = sqrt(x(0));
            return r;
        }
    };
}

TEST_CASE("CppADResidualJacobian: a stale branch that is not defined at x does not stop the re-recording",
    "[newton][cppad][regression]")
{
    Core::CppADResidualJacobian<SqrtBranches> eval(SqrtBranches{}, 1);
    Eigen::VectorXd x(1), r;
    Eigen::MatrixXd J;

    x(0) = -1.0; // recorded here: sqrt(-x)
    eval(x, r, J);
    CHECK(r(0) == Approx(1.0));
    CHECK(J(0, 0) == Approx(-0.5));

    x(0) = 1.0; // the stale tape evaluates sqrt(-1); the function is sqrt(1)
    eval(x, r, J);
    CHECK(r(0) == Approx(1.0));
    CHECK(J(0, 0) == Approx(0.5));
    CHECK(eval.retape_count() == 1);

    x(0) = 4.0; // same branch as the new tape
    eval(x, r, J);
    CHECK(r(0) == Approx(2.0));
    CHECK(eval.retape_count() == 1);
}

TEST_CASE("FixedCppADResidualJacobian: a stale branch that is not defined at x does not stop the re-recording",
    "[newton][cppad][regression]")
{
    // The audit's probe.
    Core::FixedCppADResidualJacobian<1, SqrtBranchesFixed> eval(SqrtBranchesFixed{});
    Eigen::Matrix<double, 1, 1> x, r, J;

    x(0) = -1.0;
    eval(x, r, J);
    CHECK(r(0) == Approx(1.0));

    x(0) = 1.0;
    eval(x, r, J);
    CHECK(r(0) == Approx(1.0));
    CHECK(J(0, 0) == Approx(0.5));
    CHECK(eval.retape_count() == 1);
}

#ifdef NDEBUG
TEST_CASE("FixedCppADResidualJacobian: a NaN of the function itself is still returned, not hidden",
    "[newton][cppad]")
{
    // No comparison, so no re-recording: sqrt(-1) is the function's own value.
    // With NDEBUG it comes back as NaN; without it CppAD's NaN check reports it
    // as it always did (the evaluator re-runs the evaluation with the check
    // on), which a test cannot catch -- hence Release only.
    Core::FixedCppADResidualJacobian<1, SqrtEverywhere> eval(SqrtEverywhere{});
    Eigen::Matrix<double, 1, 1> x, r, J;
    x(0) = 1.0;
    eval(x, r, J);
    CHECK(r(0) == Approx(1.0));
    x(0) = -1.0;
    eval(x, r, J);
    CHECK(std::isnan(r(0)));
    CHECK(eval.retape_count() == 0);
}
#endif


TEST_CASE("newton_converged: the stagnation stop's residual slack is the named option, default one decade",
    "[newton][tolerance][adr0005]")
{
    Core::NewtonOptions opt;
    REQUIRE(opt.stagnation_residual_factor == 10.0); // the literal both sites used before it was named

    const double r0 = 1.0;
    const double thresh = opt.abs_tol + opt.rel_tol * r0;
    const double tinyStep = 0.0; // the step has stagnated
    const double x_norm = 1.0;

    // Within the slack the stalled iterate is accepted; beyond it, not, and the residual criterion alone
    // still decides when the step has not stagnated.
    CHECK(Core::newton_converged(5.0 * thresh, r0, tinyStep, x_norm, opt));
    CHECK_FALSE(Core::newton_converged(20.0 * thresh, r0, tinyStep, x_norm, opt));
    CHECK_FALSE(Core::newton_converged(5.0 * thresh, r0, 1.0, x_norm, opt));
    CHECK(Core::newton_converged(0.5 * thresh, r0, 1.0, x_norm, opt));

    // The option is honoured, not a hidden literal.
    opt.stagnation_residual_factor = 2.0;
    CHECK_FALSE(Core::newton_converged(5.0 * thresh, r0, tinyStep, x_norm, opt));
    opt.stagnation_residual_factor = 50.0;
    CHECK(Core::newton_converged(20.0 * thresh, r0, tinyStep, x_norm, opt));
}

namespace {
    // Two decoupled equations in very different units (ADR-0005 inventory, finding 1): the first in metres,
    // the second in a unit in which a whole unit of error in x1 is a residual of only 1e-14 -- think of a
    // coefficient that is small in SI. Roots: x0 = 1000, x1 = 1.
    constexpr double kSmallUnit = 1e-14;
    const auto mixedUnitResidual = [](const Eigen::VectorXd& x, Eigen::VectorXd& r, Eigen::MatrixXd& J) {
        r.resize(2);
        r << x(0) - 1000.0, kSmallUnit * (x(1) - 1.0);
        J = Eigen::Matrix2d{ { 1.0, 0.0 }, { 0.0, kSmallUnit } };
    };
} // namespace

TEST_CASE("NewtonSolve: an unweighted norm accepts a small-unit equation far from its root; a scaled norm does not",
    "[newton][scaling][adr0005]")
{
    // Start on the root of the first equation and a whole unit away from the root of the second.
    Eigen::VectorXd x(2);
    x << 1000.0, 0.0;

    // Default (unweighted): |r| = 1e-14 <= abs_tol, so the start is accepted with x1 = 0 -- a 100 % error.
    // This is the documented default behaviour, pinned so that a change to it is deliberate.
    {
        Eigen::VectorXd xu = x;
        const auto res = Core::NewtonSolve(mixedUnitResidual, xu, Core::NewtonOptions{});
        CHECK(res.converged);
        CHECK(res.iters == 0);
        CHECK(xu(1) == 0.0);
    }

    // Scaled: each residual component divided by its characteristic magnitude, so both are judged in the
    // same dimensionless measure. The second equation is now seen to be far from its root and is solved.
    {
        Core::NewtonOptions opt;
        opt.residual_scale = { 1.0, kSmallUnit };
        opt.unknown_scale = { 1000.0, 1.0 };
        opt.throw_on_fail = true;
        Eigen::VectorXd xs = x;
        const auto res = Core::NewtonSolve(mixedUnitResidual, xs, opt);
        CHECK(res.converged);
        CHECK(res.iters >= 1);
        CHECK(xs(0) == Approx(1000.0).margin(1e-9));
        CHECK(xs(1) == Approx(1.0).margin(1e-9));
        // r0_norm is reported in the scaled norm: the second component contributed (1e-14 / 1e-14) = 1.
        CHECK(res.r0_norm == Approx(1.0).epsilon(1e-12));
    }
}

TEST_CASE("NewtonSolve: scaling with unit scales is the unweighted solve, iterate for iterate", "[newton][scaling]")
{
    Eigen::VectorXd xa(2), xb(2);
    xa << 1.0, 1.0;
    xb = xa;
    Core::NewtonOptions plain;
    Core::NewtonOptions unit = plain;
    unit.residual_scale = { 1.0, 1.0 };
    unit.unknown_scale = { 1.0, 1.0 };
    auto eval = [](const Eigen::VectorXd& x, Eigen::VectorXd& r, Eigen::MatrixXd& J) {
        r.resize(2);
        r << x(0) * x(0) - 2.0, x(1) * x(1) - 3.0;
        J = Eigen::Matrix2d{ { 2.0 * x(0), 0.0 }, { 0.0, 2.0 * x(1) } };
    };
    const auto ra = Core::NewtonSolve(eval, xa, plain);
    const auto rb = Core::NewtonSolve(eval, xb, unit);
    CHECK(ra.converged == rb.converged);
    CHECK(ra.iters == rb.iters);
    CHECK(ra.line_search_iters == rb.line_search_iters);
    CHECK(xa == xb); // bit for bit
    CHECK(ra.r_norm == Approx(rb.r_norm).epsilon(1e-15));
}

TEST_CASE("NewtonSolve: a scale of the wrong size or with a non-positive entry is refused", "[newton][scaling]")
{
    Eigen::VectorXd x(2);
    x << 1000.0, 0.0;
    for (const std::vector<double>& bad : { std::vector<double>{ 1.0 }, std::vector<double>{ 1.0, 0.0 },
             std::vector<double>{ 1.0, -1.0 },
             std::vector<double>{ 1.0, std::numeric_limits<double>::infinity() } })
    {
        Core::NewtonOptions r_opt;
        r_opt.residual_scale = bad;
        Eigen::VectorXd x1 = x;
        CHECK_THROWS_AS(Core::NewtonSolve(mixedUnitResidual, x1, r_opt), std::invalid_argument);
        Core::NewtonOptions x_opt;
        x_opt.unknown_scale = bad;
        Eigen::VectorXd x2 = x;
        CHECK_THROWS_AS(Core::NewtonSolve(mixedUnitResidual, x2, x_opt), std::invalid_argument);
    }
}

TEST_CASE("repeat_block_scale: one stage's block repeated in stage order", "[newton][scaling]")
{
    const std::vector<double> block{ 0.01, 0.01, 0.01, 10.0, 10.0, 10.0 };
    const auto s = Core::repeat_block_scale(block, 3);
    REQUIRE(s.size() == 18);
    for (std::size_t i = 0; i < s.size(); ++i) CHECK(s[i] == block[i % 6]);
    CHECK(Core::repeat_block_scale(block, 0).empty());
}
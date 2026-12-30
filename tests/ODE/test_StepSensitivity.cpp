// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// test_StepSensitivity.cpp
//
// The derivative of one implicit step on SE(3) x R^7 (ADR-0011, ADR-0012):
// against closed forms, against centred differences of complete steps, across
// two steps, along a short trajectory, and in every case where there is none.
// ------------------------------------------------------------------------------

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Aetherion/Math/Lie/SE3.h>
#include <Aetherion/ODE/RKMK/Core/ImplicitDerivative.h>
#include <Aetherion/ODE/RKMK/Core/StepLinearization.h>
#include <Aetherion/ODE/RKMK/Integrators/RadauIIA_RKMK_ProductSE3.h>
#include <Aetherion/RigidBody/KinematicsXiField.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

namespace {

    namespace Core = Aetherion::ODE::RKMK::Core;
    using Core::SensitivityStatus;
    using Core::TapeParameter;
    using SE3d = Aetherion::Math::Lie::SE3<double>;
    using Vec6 = Eigen::Matrix<double, 6, 1>;
    using Vec7 = Eigen::Matrix<double, 7, 1>;

    /// Coupled rates and velocities, pulled by the pose, driven by `drive`
    /// (kept in percent), damped by `damping`, with optional trouble.
    struct Field
    {
        double drive_pct = 40.0;
        double damping = 0.3;
        double knee = -1e9; ///< a recorded branch: x(6) at or below it feels a spring
        double limit = 1e9; ///< a clamp of the drive: a conditional expression, no branch

        template <class S>
        Eigen::Matrix<S, 7, 1> operator()(S t, const Aetherion::Math::Lie::SE3<S>& g, const Eigen::Matrix<S, 7, 1>& x) const
        {
            using CppAD::sin;
            using std::sin;
            S u = TapeParameter<S>(drive_pct) * S(0.01);
            const S c = TapeParameter<S>(damping);
            if constexpr (std::is_same_v<S, double>)
                u = std::min(u, limit);
            else
                u = CppAD::CondExpGt(u, S(limit), S(limit), u);
            Eigen::Matrix<S, 7, 1> f;
            f(0) = S(0.7) * x(1) * x(2) - c * x(0) + u;
            f(1) = S(-0.5) * x(2) * x(0) - c * x(1) + u * sin(t);
            f(2) = S(0.2) * x(0) * x(1) - c * x(2);
            f(3) = -c * x(3) + S(0.1) * g.p(1);
            f(4) = -c * x(4) + g.R(0, 1);
            f(5) = -c * x(5) + u * x(6);
            f(6) = S(0.1) * u - c * x(6) * x(6);
            if (x(6) > S(knee))
                f(6) += S(0.0);
            else
                f(6) += x(6) - S(knee);
            return f;
        }
        template <class Visitor>
        // Invoke the same visitor as an lvalue throughout the traversal.
        // NOLINTNEXTLINE(cppcoreguidelines-missing-std-forward)
        void forEachTapeParameter(Visitor&& visit) const
        {
            visit(drive_pct);
            visit(damping);
        }
        [[nodiscard]] bool tapeConstantsIdentical(const Field& o) const noexcept
        {
            return Core::BitIdentical(knee, o.knee) && Core::BitIdentical(limit, o.limit);
        }
    };

    /// No forces and no rates of change.
    struct Free
    {
        double unused = 0.0;
        template <class S>
        Eigen::Matrix<S, 7, 1> operator()(S, const Aetherion::Math::Lie::SE3<S>&, const Eigen::Matrix<S, 7, 1>& x) const
        {
            return x * S(0.0);
        }
        template <class V>
        // NOLINTNEXTLINE(cppcoreguidelines-missing-std-forward)
        void forEachTapeParameter(V&& visit) const
        {
            visit(unused);
        }
        [[nodiscard]] static bool tapeConstantsIdentical(const Free&) noexcept { return true; }
    };

    const Core::TapeCoordinate kDrive{ "drive", "1", "", { 0 }, 100.0 };
    const Core::TapeCoordinate kDamping{ "damping", "1/s", "", { 1 } };

    using Stepper =
        Aetherion::ODE::RKMK::Integrators::RadauIIA_RKMK_ProductSE3<Aetherion::RigidBody::KinematicsXiField, Field, 7>;

    struct State
    {
        SE3d g;
        Vec7 y;
    };

    State start()
    {
        Vec6 xi;
        xi << 0.4, -0.7, 0.3, 2.0, -1.0, 0.5;
        State s{ SE3d::Exp(xi), {} };
        s.y << 0.8, -0.5, 0.6, 3.0, 1.0, -2.0, 1.0;
        return s;
    }

    State moved(const State& s, const Eigen::VectorXd& a)
    {
        return { s.g * SE3d::Exp(Vec6(a.head<6>())), s.y + a.tail<7>() };
    }

    /// (b) (-) (a) for states close to each other, by the series of Log.
    Eigen::VectorXd difference(const State& a, const State& b)
    {
        const Eigen::Matrix3d E = a.g.R.transpose() * b.g.R;
        const Eigen::Vector3d w(0.5 * (E(2, 1) - E(1, 2)), 0.5 * (E(0, 2) - E(2, 0)), 0.5 * (E(1, 0) - E(0, 1)));
        const Eigen::Vector3d p = a.g.R.transpose() * (b.g.p - a.g.p);
        Eigen::VectorXd d(13);
        d << w, p - 0.5 * w.cross(p), b.y - a.y;
        return d;
    }

    Core::NewtonOptions tight()
    {
        Core::NewtonOptions opt;
        opt.abs_tol = 1e-14;
        opt.rel_tol = 1e-14;
        return opt;
    }

    State take(const Field& f, const State& s, double t, double h)
    {
        const auto r = Stepper({}, f).step(t, s.g, s.y, h, tight());
        REQUIRE(r.converged);
        return { r.g1, r.x1 };
    }

    /// Centred difference of complete steps along (a, drive, damping).
    Eigen::VectorXd stepDifference(const Field& f, const State& s, double h, const Eigen::VectorXd& v, double e)
    {
        const State mid = take(f, s, 0.2, h);
        std::array<Eigen::VectorXd, 2> side;
        for (std::size_t k = 0; k < 2; ++k) {
            const double d = k == 0 ? e : -e;
            Field g = f;
            g.drive_pct += 100.0 * d * v(13);
            g.damping += d * v(14);
            side[k] = difference(mid, take(g, moved(s, d * v.head(13)), 0.2, h));
        }
        return (side[0] - side[1]) / (2.0 * e);
    }

    Core::SensitivityRequest request() { return { { kDrive }, { kDamping } }; }

} // namespace

TEST_CASE("Implicit derivative: a linear system in closed form, both ways", "[sensitivity]")
{
    // R = M z - N q, H = C z + D q, M nonsymmetric with a zero pivot.
    Eigen::MatrixXd M(3, 3), N(3, 2), C(2, 3), D(2, 2);
    M << 0, 2, 1, 3, 0, -1, 1, 4, 0.5;
    N << 1, 2, 0, -1, 3, 0.5;
    C << 1, 0, 2, -1, 1, 0;
    D << 0.3, 0, 1, -2;
    const Eigen::MatrixXd exact = C * M.fullPivLu().solve(N) + D;
    Eigen::VectorXd scale(3);
    scale << 1.0, 1e3, 1e-2;

    for (const Eigen::VectorXd& s : { Eigen::VectorXd(), scale }) {
        const Core::ImplicitDerivative d({ M, -N, C, D }, s);
        REQUIRE(d.usable());
        const auto fwd = d.forward(Eigen::MatrixXd::Identity(2, 2));
        const auto rev = d.reverse(Eigen::MatrixXd::Identity(2, 2));
        const Eigen::MatrixXd none = Eigen::MatrixXd::Constant(2, 2, 1e9);
        CHECK((fwd.value_or(none) - exact).cwiseAbs().maxCoeff() < 1e-13);
        CHECK((rev.value_or(none) - exact.transpose()).cwiseAbs().maxCoeff() < 1e-13);
        CHECK(d.forward(Eigen::MatrixXd(2, 0)).value_or(none).cols() == 0); // no columns asked for, none solved
        CHECK(d.reverse(Eigen::MatrixXd(2, 0)).value_or(none).cols() == 0);
    }

    M.row(2) = M.row(0) + M.row(1);
    const Core::ImplicitDerivative singular({ M, -N, C, D }, {});
    CHECK_FALSE(singular.usable());
    CHECK_FALSE(singular.forward(Eigen::MatrixXd::Identity(2, 2)));
    CHECK_FALSE(singular.reverse(Eigen::MatrixXd::Identity(2, 2)));

    Core::ImplicitSolveLimits impossible;
    impossible.max_backward_error = -1.0;
    M.row(2) << 1, 4, 0.5;
    CHECK_FALSE(Core::ImplicitDerivative({ M, -N, C, D }, {}, impossible).forward(Eigen::MatrixXd::Identity(2, 2)));
}

TEST_CASE("Step sensitivity: constant body twist gives the adjoint", "[sensitivity]")
{
    // No forces: the twist is constant, so g+ = g Exp(h nu) and the pose block
    // is Ad of Exp(-h nu). Rotation and translation do not commute here.
    const Aetherion::ODE::RKMK::Integrators::RadauIIA_RKMK_ProductSE3<Aetherion::RigidBody::KinematicsXiField, Free, 7>
        stepper({}, {});
    const State s = start();
    const double h = 0.7;
    const auto lin = stepper.linearize(0.0, s.g, s.y, h, {}, tight());
    REQUIRE(lin->ok());

    const SE3d G = SE3d::Exp(Vec6(h * s.y.head<6>()));
    Eigen::Matrix3d px;
    px << 0, -G.p(2), G.p(1), G.p(2), 0, -G.p(0), -G.p(1), G.p(0), 0;
    Eigen::MatrixXd Ad = Eigen::MatrixXd::Zero(6, 6); // Ad(G^-1), rotation first
    Ad.topLeftCorner(3, 3) = G.R.transpose();
    Ad.bottomRightCorner(3, 3) = G.R.transpose();
    Ad.bottomLeftCorner(3, 3) = -G.R.transpose() * px;
    CHECK((lin->A().topLeftCorner(6, 6) - Ad).cwiseAbs().maxCoeff() < 1e-12);
    CHECK((lin->A().bottomRightCorner(7, 7) - Eigen::MatrixXd::Identity(7, 7)).cwiseAbs().maxCoeff() < 1e-12);
    CHECK(lin->B().cols() == 0);
}

TEST_CASE("Step sensitivity: every column agrees with differences of complete steps", "[sensitivity]")
{
    const double h = GENERATE(0.01, 0.1, 0.5);
    const State s = start();
    const Field f;
    const Stepper stepper({}, f);
    const auto lin = stepper.linearize(0.2, s.g, s.y, h, request(), tight());
    INFO("h = " << h << ", " << to_string(lin->status()) << ": " << lin->diagnostics().detail);
    REQUIRE(lin->ok());

    Eigen::MatrixXd D(13, 15);
    D << lin->A(), lin->B(), lin->P();
    // The error of a centred difference falls as e^2 and then rises as rounding / e.
    // Its smallest value over a range of e is what the derivative is held to.
    for (int j = 0; j < 15; ++j) {
        double best = 1.0;
        for (const double e : { 1e-3, 1e-4, 1e-5, 1e-6 })
            best = std::min(best,
                (stepDifference(f, s, h, Eigen::VectorXd::Unit(15, j), e) - D.col(j)).cwiseAbs().maxCoeff());
        INFO("column " << j << ", smallest difference " << best);
        CHECK(best < 2e-10);
    }
}

TEST_CASE("Step sensitivity: the step itself is unchanged", "[sensitivity]")
{
    State a = start();
    State b = a;
    const Stepper plain({}, Field{});
    const Stepper watched({}, Field{});
    for (int k = 0; k < 20; ++k) {
        const auto r = plain.step(0.05 * k, a.g, a.y, 0.05);
        const auto lin = watched.linearize(0.05 * k, b.g, b.y, 0.05, request());
        CHECK((Core::BitIdentical(r.g1.R, lin->step().g1.R) && Core::BitIdentical(r.g1.p, lin->step().g1.p) &&
               Core::BitIdentical(r.x1, lin->step().x1)));
        CHECK(r.iters == lin->step().iters);
        CHECK(r.tapes_recorded == lin->step().tapes_recorded);
        a = { r.g1, r.x1 };
        b = { lin->step().g1, lin->step().x1 };
    }
}

TEST_CASE("Step sensitivity: forward and reverse actions are dual", "[sensitivity]")
{
    const State s = start();
    const Stepper stepper({}, Field{});
    const auto lin = stepper.linearize(0.2, s.g, s.y, 0.1, request(), tight());
    REQUIRE(lin->ok());
    const Eigen::VectorXd a = Eigen::VectorXd::LinSpaced(13, -1.0, 2.0);
    const Eigen::VectorXd b = Eigen::VectorXd::Constant(1, 0.7);
    const Eigen::VectorXd c = Eigen::VectorXd::Constant(1, -0.4);
    const Eigen::VectorXd l = Eigen::VectorXd::LinSpaced(13, 3.0, -1.0);
    const auto back = lin->reverse(l);
    const double lhs = l.dot(lin->forward(a, b, c));
    const double rhs = a.dot(back.state) + b.dot(back.controls) + c.dot(back.parameters);
    CHECK(std::abs(lhs - rhs) < 1e-13 * std::abs(lhs));
    CHECK((lin->forward(a, b, c) - (lin->A() * a + lin->B() * b + lin->P() * c)).cwiseAbs().maxCoeff() < 1e-13);
    CHECK(lin->layout().state.at(3).name == "translation_x");
    CHECK(lin->layout().controls.at(0).unit == "1");
    CHECK_THROWS_AS(lin->forward(b), std::invalid_argument);
    CHECK_THROWS_AS(lin->reverse(b), std::invalid_argument);
}

TEST_CASE("Step sensitivity: two steps with a shared parameter compose", "[sensitivity]")
{
    const double h = 0.1;
    const State s0 = start();
    const Field f;
    const Stepper stepper({}, f);
    const auto one = stepper.linearize(0.2, s0.g, s0.y, h, request(), tight());
    const State s1{ one->step().g1, one->step().x1 };
    const auto two = stepper.linearize(0.2 + h, s1.g, s1.y, h, request(), tight());
    REQUIRE((one->ok() && two->ok()));
    const Eigen::MatrixXd A = two->A() * one->A();
    const Eigen::VectorXd P = two->A() * one->P() + two->P();

    const auto both = [&](const Eigen::VectorXd& a, double c) {
        Field g = f;
        g.damping += c;
        return take(g, take(g, moved(s0, a), 0.2, h), 0.2 + h, h);
    };
    const State mid = both(Eigen::VectorXd::Zero(13), 0.0);
    const double e = 1e-5;
    for (int j = 0; j < 13; ++j) {
        const Eigen::VectorXd a = e * Eigen::VectorXd::Unit(13, j);
        const Eigen::VectorXd d = (difference(mid, both(a, 0.0)) - difference(mid, both(-a, 0.0))) / (2 * e);
        CHECK((d - A.col(j)).cwiseAbs().maxCoeff() < 1e-9);
    }
    const Eigen::VectorXd z = Eigen::VectorXd::Zero(13);
    const Eigen::VectorXd d = (difference(mid, both(z, e)) - difference(mid, both(z, -e))) / (2 * e);
    CHECK((d - P).cwiseAbs().maxCoeff() < 1e-9);
}

TEST_CASE("Step sensitivity: an adjoint sweep gives the gradient of a trajectory cost", "[sensitivity]")
{
    // J = sum over steps of h |omega|^2 / 2 at the start of each, plus |v|^2 / 2
    // at the end, with respect to the start state and the shared damping.
    const int steps = 12;
    const double h = 0.05;
    const auto cost = [&](const Field& f, State s) {
        double J = 0.0;
        for (int k = 0; k < steps; ++k) {
            J += 0.5 * h * s.y.head<3>().squaredNorm();
            s = take(f, s, h * k, h);
        }
        return J + 0.5 * s.y.segment<3>(3).squaredNorm();
    };

    const State s0 = start();
    const Field f;
    const Stepper stepper({}, f);
    std::vector<Stepper::Linearization> tape;
    std::vector<State> states{ s0 };
    for (int k = 0; k < steps; ++k) {
        tape.push_back(stepper.linearize(h * k, states.back().g, states.back().y, h, request(), tight()));
        REQUIRE(tape.back()->ok());
        states.push_back({ tape.back()->step().g1, tape.back()->step().x1 });
    }
    Eigen::VectorXd l = Eigen::VectorXd::Zero(13);
    l.segment<3>(9) = states.back().y.segment<3>(3);
    double dDamping = 0.0;
    for (int k = steps - 1; k >= 0; --k) {
        const auto back = tape[static_cast<std::size_t>(k)]->reverse(l);
        l = back.state;
        l.segment<3>(6) += h * states[static_cast<std::size_t>(k)].y.head<3>();
        dDamping += back.parameters(0);
    }

    const Eigen::VectorXd v = Eigen::VectorXd::LinSpaced(13, 0.5, -0.8);
    const double e = 1e-5;
    const auto at = [&](double d) {
        Field g = f;
        g.damping += 0.3 * d;
        return cost(g, moved(s0, d * v));
    };
    const double fd = (at(e) - at(-e)) / (2 * e);
    CHECK(std::abs(l.dot(v) + 0.3 * dDamping - fd) < 1e-8 * std::abs(fd));
}

TEST_CASE("Step sensitivity: Newton's leftovers are not used", "[sensitivity]")
{
    // A loose tolerance stops Newton early, so its last Jacobian belongs to an
    // earlier iterate. The derivative is taken at the accepted stages, so its
    // error is of the size of the stage error, and a kept tape gives the same.
    const State s = start();
    const Stepper fresh({}, Field{});
    const auto exact = fresh.linearize(0.2, s.g, s.y, 0.5, request(), tight());
    double previous = 1.0;
    for (const double tol : { 1e-3, 1e-6, 1e-9 }) {
        Core::NewtonOptions loose;
        loose.abs_tol = tol;
        loose.rel_tol = 0.0;
        loose.step_tol = 0.0;
        const auto lin = fresh.linearize(0.2, s.g, s.y, 0.5, request(), loose);
        REQUIRE(lin->ok());
        const double error = (lin->A() - exact->A()).cwiseAbs().maxCoeff();
        CHECK(error <= 10.0 * tol);
        CHECK(error <= previous);
        previous = error;
    }

    const Stepper kept({}, Field{});
    (void)kept.step(0.0, s.g, s.y, 0.5);
    const auto after = kept.linearize(0.2, s.g, s.y, 0.5, request(), tight());
    CHECK((after->A() - exact->A()).cwiseAbs().maxCoeff() < 1e-14);

    // Changing an input after the tape was kept changes the derivative.
    Stepper changed({}, Field{});
    (void)changed.linearize(0.2, s.g, s.y, 0.5, request(), tight());
    Field damped;
    damped.damping = 0.9;
    changed.setVectorField(damped);
    const auto now = changed.linearize(0.2, s.g, s.y, 0.5, request(), tight());
    CHECK((now->A() - Stepper({}, damped).linearize(0.2, s.g, s.y, 0.5, request(), tight())->A()).cwiseAbs().maxCoeff() < 1e-14);
    CHECK((now->A() - exact->A()).cwiseAbs().maxCoeff() > 1e-2);
}

TEST_CASE("Step sensitivity: no derivative where there is none, and the step stays usable", "[sensitivity]")
{
    State s = start();
    const double h = 0.1;
    const auto status = [&](const Field& f, const Core::SensitivityRequest& r, const Core::NewtonOptions& opt = {}) {
        const auto lin = Stepper({}, f).linearize(0.2, s.g, s.y, h, r, opt);
        if (!lin->ok()) {
            CHECK_THROWS_AS(lin->A(), std::logic_error);
            CHECK_THROWS_AS(lin->forward(Eigen::VectorXd::Zero(13)), std::logic_error);
            CHECK_THROWS_AS(lin->reverse(Eigen::VectorXd::Zero(13)), std::logic_error);
        }
        return lin;
    };

    SECTION("not converged")
    {
        Core::NewtonOptions one;
        one.max_iters = 1;
        CHECK(status({}, request(), one)->status() == SensitivityStatus::PrimalNotConverged);
    }
    SECTION("event declared by the caller")
    {
        auto r = request();
        r.event_in_step = true;
        const auto lin = status({}, r);
        CHECK(lin->status() == SensitivityStatus::UnsupportedEvent);
        CHECK(lin->step().converged);
    }
    SECTION("rotation of pi or more in one step")
    {
        s.y.head<3>() << 40.0, 0.0, 0.0;
        CHECK(status({}, request())->status() == SensitivityStatus::InvalidChart);
    }
    SECTION("a clamp exactly at the drive, which records no branch")
    {
        Field f;
        f.limit = 0.4;
        const auto lin = status(f, request());
        CHECK(lin->status() == SensitivityStatus::NonsmoothPoint);
        CHECK(lin->diagnostics().detail.find("drive") != std::string::npos);
        CHECK(lin->step().converged);
        f.limit = 0.41; // clear of it
        CHECK(status(f, request())->ok());
    }
    SECTION("a branch met exactly by a stage")
    {
        // The last Radau stage is the end of the step, and x(6) falls towards it.
        Field f;
        f.knee = take(f, s, 0.2, h).y(6);
        const auto lin = status(f, request(), tight());
        CHECK(lin->status() == SensitivityStatus::NonsmoothPoint);
        f.knee -= 1e-3;
        CHECK(status(f, request(), tight())->ok());
    }
    SECTION("a solve that cannot meet its limit")
    {
        auto r = request();
        r.solve.min_rcond = 1.0;
        CHECK(status({}, r)->status() == SensitivityStatus::DerivativeSolveFailed);
    }
    SECTION("requests that make no sense")
    {
        const Stepper stepper({}, Field{});
        auto r = request();
        r.controls[0].slots = { 7 };
        CHECK_THROWS_AS(stepper.linearize(0.2, s.g, s.y, h, r), std::invalid_argument);
        CHECK_THROWS_AS(stepper.linearize(0.2, s.g, s.y, 0.0, request()), std::invalid_argument);
    }
}

TEST_CASE("Step sensitivity: a handle knows whether it is still current", "[sensitivity]")
{
    const State s = start();
    Stepper stepper({}, Field{});
    const auto lin = stepper.linearize(0.2, s.g, s.y, 0.1, request());
    CHECK(stepper.describes(lin, 0.2, s.g, s.y, 0.1));
    CHECK_FALSE(stepper.describes(lin, 0.3, s.g, s.y, 0.1));
    CHECK_FALSE(stepper.describes(lin, 0.2, s.g, s.y, 0.2));
    CHECK_FALSE(stepper.describes(lin, 0.2, s.g, Vec7(s.y * 1.01), 0.1));
    const Eigen::MatrixXd before = lin->A();
    Field f;
    f.drive_pct = 41.0;
    stepper.setVectorField(f);
    CHECK_FALSE(stepper.describes(lin, 0.2, s.g, s.y, 0.1));
    f.drive_pct = 40.0;
    f.limit = 2.0;
    stepper.setVectorField(f);
    CHECK_FALSE(stepper.describes(lin, 0.2, s.g, s.y, 0.1));
    CHECK(lin->A() == before); // its own data; nothing the stepper does reaches it
}

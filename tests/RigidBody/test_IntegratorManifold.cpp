// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// test_IntegratorManifold.cpp
//
// What the concept of an integrator cannot say (ADR-0024): that the pose stays on
// SE(3). A new integrator is added to the list of the two tests.
// ------------------------------------------------------------------------------

#include <Aetherion/Config.h>
#include <Aetherion/FlightDynamics/Policies/GravityPolicies.h>
#include <Aetherion/Math/Lie/SE3.h>
#include <Aetherion/ODE/RKMK/Concepts.h>
#include <Aetherion/ODE/RKMK/Integrators/ExplicitDop853_RKMK_ProductSE3.h>
#include <Aetherion/ODE/RKMK/Integrators/ExplicitRK4_RKMK_ProductSE3.h>
#include <Aetherion/RigidBody/InertialParameters.h>
#include <Aetherion/RigidBody/KinematicsXiField.h>
#include <Aetherion/RigidBody/SixDofStepper.h>
#include <Aetherion/RigidBody/State.h>
#include <Aetherion/RigidBody/VectorField.h>

#include <catch2/catch_template_test_macros.hpp>
#include <catch2/catch_test_macros.hpp>

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <limits>

using namespace Aetherion;
using namespace Aetherion::ODE::RKMK;
using Eigen::Matrix3d;
using Eigen::Vector3d;

namespace {

    using Free = RigidBody::VectorField<FlightDynamics::ZeroGravityPolicy>;
    using Central = RigidBody::VectorField<FlightDynamics::CentralGravityPolicy>;
    template <class F>
    using Dop853 = Integrators::ExplicitDop853_RKMK_ProductSE3<RigidBody::KinematicsXiField, F, 7>;
    using RK4 = Integrators::ExplicitRK4_RKMK_ProductSE3<RigidBody::KinematicsXiField, Free, 7>;

    static_assert(RKMKIntegratorOnProductSE3<Dop853<Free>, 7> && RKMKIntegratorOnProductSE3<RK4, 7>);
    static_assert(!ImplicitIntegrator<Dop853<Free>, 7> && !ImplicitIntegrator<RK4, 7>);
    static_assert(!DifferentiableIntegrator<Dop853<Free>, 7> && !DifferentiableIntegrator<RK4, 7>);

    RigidBody::InertialParameters brick()
    {
        RigidBody::InertialParameters ip{};
        ip.mass_kg = 1.0;
        ip.Ixx = 0.1;
        ip.Iyy = 0.3;
        ip.Izz = 0.7;
        return ip;
    }

    RigidBody::StateD tumbling()
    {
        RigidBody::StateD s{};
        s.nu_B << 0.3, 0.2, 0.5, 1.0, -2.0, 0.5;
        s.m = 1.0;
        return s;
    }

} // namespace

#if AETHERION_HAS_AD
TEMPLATE_TEST_CASE("Integrators: the attitude stays a rotation without being made one", "[RigidBody][manifold]",
    Dop853<Free>, RK4, (Integrators::RadauIIA_RKMK_ProductSE3<RigidBody::KinematicsXiField, Free, 7>))
#else
TEMPLATE_TEST_CASE("Integrators: the attitude stays a rotation without being made one", "[RigidBody][manifold]", Dop853<Free>, RK4)
#endif
{
    using Stepper = RigidBody::SixDoFStepper<Free, 7, TestType>;
    const Stepper stepper(brick());
    constexpr int steps = ImplicitIntegrator<TestType, 7> ? 2000 : 100000;
    auto s = tumbling();
    double off = 0.0;
    for (int k = 0; k < steps; ++k) {
        const auto r = stepper.step(k * 0.1, s, 0.1);
        REQUIRE(r.converged);
        s = Stepper::unpack(r);
        off = std::max(off, (s.g.R.transpose() * s.g.R - Matrix3d::Identity()).norm());
    }
    CHECK(off < 1e-11);
    CHECK(std::abs(s.g.R.determinant() - 1.0) < 1e-11);

    // Without forces the laws do not depend on the pose: start turned and shifted, and end turned and shifted.
    const Math::Lie::SE3<double> a(Eigen::AngleAxisd(2.1, Vector3d(0.3, -0.8, 0.5).normalized()).toRotationMatrix(), Vector3d(7.0, -3.0, 2.0));
    const auto s0 = tumbling();
    auto moved = s0;
    moved.g = a * s0.g;
    const auto r = stepper.step(0.0, s0, 0.7), q = stepper.step(0.0, moved, 0.7);
    const auto expected = a * r.g1;
    CHECK((q.g1.R - expected.R).norm() < 1e-13);
    CHECK((q.g1.p - expected.p).norm() < 1e-12);
    CHECK((q.x1 - r.x1).norm() < 1e-13);
}

TEST_CASE("DOP853: the estimate is above the error of a good step, and a poor one is marked", "[RigidBody][dop853]")
{
    using Stepper = RigidBody::SixDoFStepper<Free, 7, Dop853<Free>>;
    const Stepper stepper(brick());
    const auto s0 = tumbling();
    const auto rotationError = [&](double h) {
        auto s = s0;
        for (int i = 0; i < 64; ++i) s = Stepper::unpack(stepper.step(0.0, s, h / 64));
        return (s.g.R - stepper.step(0.0, s0, h).g1.R).norm() / std::numbers::sqrt2;
    };
    for (const double h : { 0.25, 0.5, 1.0, 2.0 }) {
        const auto r = stepper.step(0.0, s0, h);
        const double estimate = r.pose_error.template head<3>().norm();
        CAPTURE(h, estimate, rotationError(h));
        CHECK(estimate > rotationError(h));
        CHECK(estimate < 1e5 * rotationError(h));
        CHECK(r.poor == (h > 0.75));
        CHECK(r.poor == (ErrorOverLimit(r) > 1.0));
        CHECK(ResidualNorm(r) == 0.0);
    }
    // Lost in the third step, and told in the first.
    const auto lost = stepper.step(0.0, s0, 4.0);
    CHECK(lost.converged);
    CHECK(lost.poor);
    CHECK(lost.error_over_limit > 1e5);
}

TEST_CASE("DOP853: limits are in their own units and change nothing but the mark", "[RigidBody][dop853]")
{
    using Stepper = RigidBody::SixDoFStepper<Central, 7, Dop853<Central>>;
    RigidBody::StateD s{};
    s.g.p = { -4292653.41, 955168.47, 5139356.57 };
    s.nu_B << 0.0, 0.0, 0.0, 109.649663, -7527.726490, 1484.521489;
    s.m = 1.0;
    Stepper stepper(brick());
    const auto good = stepper.step(0.0, s, 60.0);
    CHECK_FALSE(good.poor);
    const double position = good.pose_error.tail<3>().norm();
    CHECK(position > 0.0);
    CHECK(stepper.step(0.0, s, 480.0).poor);

    stepper.options().position_m = 0.5 * position;
    const auto strict = stepper.step(0.0, s, 60.0);
    CHECK(strict.poor);
    CHECK(strict.error_over_limit == 2.0);
    CHECK(strict.g1.p == good.g1.p);
    CHECK(strict.g1.R == good.g1.R);
    CHECK(strict.x1 == good.x1);

    Eigen::Matrix<double, 6, 1> pose = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 8, 1> state = Eigen::Matrix<double, 8, 1>::Zero();
    Core::StepErrorLimits limits;
    state(6) = 5.0; // mass and added states have no limit of their own accord
    state(7) = 5.0;
    CHECK(limits.ratio(pose, state) == 0.0);
    limits.mass_kg = 2.0;
    CHECK(limits.ratio(pose, state) == 2.5);
    pose(1) = std::numeric_limits<double>::quiet_NaN();
    CHECK(limits.ratio(pose, state) == std::numeric_limits<double>::infinity());
}

// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// test_SpaceDragPolicies.cpp
//
// Drag in orbit in the stepper (ADR-0020).
// ------------------------------------------------------------------------------

#include <Aetherion/Environment/Thermosphere.h>
#include <Aetherion/FlightDynamics/Policies/GravityPolicies.h>
#include <Aetherion/FlightDynamics/Policies/SpaceDragPolicies.h>
#include <Aetherion/ODE/RKMK/Integrators/ExplicitDop853_RKMK_ProductSE3.h>
#include <Aetherion/RigidBody/InertialParameters.h>
#include <Aetherion/RigidBody/SixDofStepper.h>
#include <Aetherion/RigidBody/VectorField.h>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Dense>

#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <type_traits>

using namespace Aetherion;
using namespace Aetherion::FlightDynamics;
using Eigen::Matrix3d;
using Eigen::Vector3d;

namespace {

    using Air = Environment::MarshallThermosphere;
    using VF = RigidBody::VectorField<CentralGravityPolicy, ThermosphereDragPolicy>;

    const Vector3d kPosition(-4292653.41, 955168.47, 5139356.57);
    const Vector3d kVelocity(109.649663, -7527.726490, 1484.521489);
    const std::chrono::sys_time<std::chrono::milliseconds> kEpoch =
        std::chrono::sys_days{ std::chrono::year{ 2007 } / 11 / 20 };

    Matrix3d someAttitude()
    {
        return Eigen::AngleAxisd(0.7, Vector3d(1.0, -2.0, 0.5).normalized()).toRotationMatrix();
    }

    std::shared_ptr<const Air> air()
    {
        return std::make_shared<const Air>(Environment::SolarActivity{ .f107 = 128.8, .f107Mean = 128.8, .ap = 15.7 }, kEpoch);
    }

    BodyOrientation earth()
    {
        return BodyOrientation::Earth(kEpoch, 33, { .ut1MinusUtc_s = -0.469 });
    }

    RigidBody::InertialParameters satellite()
    {
        RigidBody::InertialParameters ip{};
        ip.mass_kg = 1000.0;
        ip.Ixx = ip.Iyy = ip.Izz = 500.0;
        return ip;
    }

    RigidBody::StateD start(const Vector3d& p, const Vector3d& v)
    {
        RigidBody::StateD s{};
        s.g = Math::Lie::SE3<double>{ someAttitude(), p };
        s.nu_B << 0.0, 0.0, 0.0, s.g.R.transpose() * v;
        s.m = 1000.0;
        return s;
    }

} // namespace

TEST_CASE("ThermosphereDragPolicy: against the air that turns with the Earth", "[drag][policy]")
{
    const ThermosphereDragPolicy policy(air(), 2.0, 3.5, earth());
    const auto s = start(kPosition, kVelocity);
    const auto w = policy(s.g, s.nu_B, 1000.0, 60.0);

    const auto e = earth();
    const Vector3d fixed = e.fixedFromInertial(60.0) * kPosition;
    const double rho = air()->evaluate(Environment::Vec3<double>{ fixed.x(), fixed.y(), fixed.z() }, 60.0).density_kg_m3;
    const Vector3d relative = kVelocity - (e.rate_rad_s * Vector3d(e.poleFromInertial.row(2)).cross(kPosition));
    const Vector3d expected = s.g.R.transpose() * (-0.5 * rho * 7.0 * relative.norm() * relative);
    CHECK((w.f.tail<3>() - expected).norm() < 1e-12 * expected.norm());
    CHECK(w.f.head<3>().norm() == 0.0);

    // Standing still in the turning air is no drag.
    const auto still = start(kPosition, kVelocity - relative);
    CHECK(policy(still.g, still.nu_B, 1000.0, 60.0).f.norm() < 1e-20);
    CHECK_THROWS_AS(ThermosphereDragPolicy(nullptr, 2.0, 3.5, earth()), std::invalid_argument);
}

TEST_CASE("ThermosphereDragPolicy: eight hours of the ISS end where an independent integration does", "[drag][stepper]")
{
    // tests/Environment/data/drag_reference.py: SciPy and ERFA. The drag moves the end by 1270 m.
    const Vector3d expected(-1023477.9946, -6151551.4872, 2599096.4099);
    const VF field(satellite(), CentralGravityPolicy{ .mu = 3.98600436e14 }, ThermosphereDragPolicy(air(), 2.0, 3.5, earth()));

    int tapes = 0;
    const auto fly = [&](const auto& stepper, double h) {
        auto s = start(kPosition, kVelocity);
        for (int k = 0; k * h < 28800.0; ++k) {
            const auto res = stepper.step(k * h, s, h);
            REQUIRE(res.converged);
            if constexpr (requires { res.tapes_recorded; }) tapes += res.tapes_recorded;
            s = std::decay_t<decltype(stepper)>::unpack(res);
        }
        return (s.g.p - expected).norm();
    };
    using Explicit = RigidBody::SixDoFStepper<VF, 7,
        ODE::RKMK::Integrators::ExplicitDop853_RKMK_ProductSE3<RigidBody::KinematicsXiField, VF, 7>>;
    const double withDop853 = fly(Explicit(field), 30.0);
    const double withRadau = fly(RigidBody::SixDoFStepper<VF>(field), 10.0);
    CAPTURE(withDop853, withRadau, tapes);
    CHECK(withDop853 < 0.01);
    CHECK(withRadau < 0.02);
    CHECK(tapes == 1);
}

TEST_CASE("ThermosphereDragPolicy: one tape from 250 km down to the 90 km where the model ends", "[drag][stepper]")
{
    using Stepper = RigidBody::SixDoFStepper<VF>;
    const Stepper stepper(VF(satellite(), CentralGravityPolicy{}, ThermosphereDragPolicy(air(), 2.0, 3.5, earth())));
    auto s = start(Vector3d(6628137.0, 0.0, 0.0), Vector3d(-700.0, 0.0, 7700.0));
    int tapes = 0;
    const auto down = [&] {
        for (int k = 0; k < 500; ++k) {
            const auto res = stepper.step(2.0 * k, s, 2.0);
            REQUIRE(res.converged);
            tapes += res.tapes_recorded;
            s = Stepper::unpack(res);
        }
    };
    CHECK_THROWS_AS(down(), std::out_of_range);
    CHECK(s.g.p.norm() - 6378137.0 < 95e3);
    CHECK(tapes == 1);
}

TEST_CASE("ThermosphereDragPolicy: other air, area or Earth is another tape", "[drag]")
{
    const auto shared = air();
    const ThermosphereDragPolicy a(shared, 2.0, 3.5, earth());
    CHECK(a.tapeConstantsIdentical(ThermosphereDragPolicy(shared, 2.0, 3.5, earth())));
    CHECK_FALSE(a.tapeConstantsIdentical(ThermosphereDragPolicy(air(), 2.0, 3.5, earth())));
    CHECK_FALSE(a.tapeConstantsIdentical(ThermosphereDragPolicy(shared, 2.1, 3.5, earth())));
    CHECK_FALSE(a.tapeConstantsIdentical(ThermosphereDragPolicy(shared, 2.0, 3.5, BodyOrientation{})));
}

// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// test_SolarRadiationPolicies.cpp
//
// The pressure of sunlight in the stepper (ADR-0021).
// ------------------------------------------------------------------------------

#include <Aetherion/Environment/Ephemeris.h>
#include <Aetherion/FlightDynamics/Policies/AeroPolicies.h>
#include <Aetherion/FlightDynamics/Policies/GravityPolicies.h>
#include <Aetherion/FlightDynamics/Policies/SolarRadiationPolicies.h>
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
#include <type_traits>

using namespace Aetherion;
using namespace Aetherion::FlightDynamics;
using Eigen::Matrix3d;
using Eigen::Vector3d;

namespace {

    using Light = WithSolarRadiation<ZeroAeroPolicy>;
    using VF = RigidBody::VectorField<CentralGravityPolicy, Light>;
    static_assert(AeroPolicy<Light>);
    static_assert(AeroPolicy<WithSolarRadiation<ThermosphereDragPolicy>>);

    Light light()
    {
        const auto arcs = Environment::ReadEphemerisArcs(EPHEMERIS_DATA_DIR "/de405_2007-11-19.txt");
        return { .base = {},
            .sun = std::make_shared<const Environment::EphemerisArc>(arcs.at(0)),
            .epoch_s = Environment::EphemerisTime(std::chrono::sys_days{ std::chrono::year{ 2007 } / 11 / 20 }, 33),
            .cr = 1.3,
            .area_m2 = 20.0 };
    }

    RigidBody::StateD start()
    {
        RigidBody::StateD s{};
        s.g = Math::Lie::SE3<double>{ Eigen::AngleAxisd(0.7, Vector3d(1.0, -2.0, 0.5).normalized()).toRotationMatrix(),
            Vector3d(7178137.0, 0.0, 0.0) };
        s.nu_B << 0.0, 0.0, 0.0, s.g.R.transpose() * Vector3d(0.0, 7450.0 * std::cos(0.4), 7450.0 * std::sin(0.4));
        s.m = 1000.0;
        return s;
    }

} // namespace

TEST_CASE("WithSolarRadiation: pushes away from the Sun, in body axes", "[sunlight][policy]")
{
    const auto policy = light();
    auto s = start();
    CHECK(policy(s.g, s.nu_B, 1000.0, 100.0).f.norm() < 1e-15); // it starts in the shadow
    s.g.p = -s.g.p;
    const auto w = policy(s.g, s.nu_B, 1000.0, 100.0);
    const auto sun = policy.sun->position(policy.epoch_s, 100.0);
    const Vector3d away = (s.g.p - Vector3d(sun[0], sun[1], sun[2])).normalized();
    const Vector3d force = s.g.R * w.f.tail<3>();
    CHECK(force.cross(away).norm() < 1e-15);
    CHECK((force.dot(away) > 1.1e-4 && force.dot(away) < 1.3e-4)); // 26 m^2 at 4.6e-6 N/m^2
    CHECK(w.f.head<3>().norm() == 0.0);
}

TEST_CASE("WithSolarRadiation: five revolutions through the shadow end where an independent integration does", "[sunlight][stepper]")
{
    // tests/Environment/data/solar_radiation_reference.py: rays for the shadow, and SciPy. The light moves the end by
    // 3.2 m.
    const Vector3d expected(544794.462588, -6589419.175807, -2785961.737229);
    RigidBody::InertialParameters ip{};
    ip.mass_kg = 1000.0;
    ip.Ixx = ip.Iyy = ip.Izz = 500.0;
    const VF field(ip, CentralGravityPolicy{ .mu = 3.98600436e14 }, light());

    int tapes = 0;
    const auto fly = [&](const auto& stepper, double h) {
        auto s = start();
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
    const double withDop853 = fly(Explicit(field), 10.0);
    const double withLongSteps = fly(Explicit(field), 30.0);
    const double withRadau = fly(RigidBody::SixDoFStepper<VF>(field), 10.0);
    CAPTURE(withDop853, withLongSteps, withRadau, tapes);
    CHECK(withDop853 < 0.002);
    CHECK(withLongSteps < 0.04); // longer than the edge of the shadow
    CHECK(withRadau < 0.03);
    CHECK(tapes == 1);
}

TEST_CASE("WithSolarRadiation: another area, Sun or epoch is another tape", "[sunlight]")
{
    const auto a = light();
    auto b = a;
    CHECK(a.tapeConstantsIdentical(b));
    b.area_m2 = 21.0;
    CHECK_FALSE(a.tapeConstantsIdentical(b));
    b = a;
    b.cr = 1.4;
    CHECK_FALSE(a.tapeConstantsIdentical(b));
    b = a;
    b.epoch_s += 1.0;
    CHECK_FALSE(a.tapeConstantsIdentical(b));
    b = a;
    b.sun = light().sun;
    CHECK_FALSE(a.tapeConstantsIdentical(b));
}

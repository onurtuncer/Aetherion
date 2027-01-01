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
    b.point_m.x() = 1.0;
    CHECK_FALSE(a.tapeConstantsIdentical(b));
    b = a;
    b.epoch_s += 1.0;
    CHECK_FALSE(a.tapeConstantsIdentical(b));
    b = a;
    b.sun = light().sun;
    CHECK_FALSE(a.tapeConstantsIdentical(b));
}

TEST_CASE("Drag and sunlight: a moment about the origin from where they act", "[sunlight][drag][point]")
{
    const Vector3d point(0.5, -1.5, 2.0);
    auto s = start();
    s.g.p = -s.g.p; // in the Sun
    s.nu_B.head<3>() << 0.001, 0.002, -0.001;

    auto lit = light();
    lit.point_m = point;
    const auto air = std::make_shared<const Environment::MarshallThermosphere>(
        Environment::SolarActivity{ .f107 = 128.8, .f107Mean = 128.8, .ap = 15.7 },
        std::chrono::sys_days{ std::chrono::year{ 2007 } / 11 / 20 });
    const auto check = [&](const auto& policy) {
        const auto w = policy(s.g, s.nu_B, 1000.0, 100.0);
        const Vector3d force = w.f.template tail<3>();
        CHECK(force.norm() > 1e-7);
        CHECK((w.f.template head<3>() - point.cross(force)).norm() < 1e-15 * point.norm());
    };
    check(lit);
    check(ThermosphereDragPolicy(air, 2.0, 20.0, BodyOrientation{}, point));
}

TEST_CASE("Drag and sunlight: the flight does not depend on where the body origin is", "[sunlight][drag][point][stepper]")
{
    // A satellite whose panels are 2 m from its centre of mass, with its origin at the centre of mass and elsewhere.
    // Air and light turn it, and the two runs must turn alike.
    using Surface = WithSolarRadiation<ThermosphereDragPolicy>;
    using Field = RigidBody::VectorField<CentralGravityPolicy, Surface>;
    using Stepper = RigidBody::SixDoFStepper<Field, 7,
        ODE::RKMK::Integrators::ExplicitDop853_RKMK_ProductSE3<RigidBody::KinematicsXiField, Field, 7>>;
    const auto air = std::make_shared<const Environment::MarshallThermosphere>(
        Environment::SolarActivity{ .f107 = 128.8, .f107Mean = 128.8, .ap = 15.7 },
        std::chrono::sys_days{ std::chrono::year{ 2007 } / 11 / 20 });
    const Vector3d panels(0.3, 2.0, -0.2);

    const auto fly = [&](const Vector3d& c, double strength) {
        RigidBody::InertialParameters ip{};
        ip.mass_kg = 1000.0;
        ip.Ixx = 500.0;
        ip.Iyy = 700.0;
        ip.Izz = 900.0;
        ip.xbar_m = c.x();
        ip.ybar_m = c.y();
        ip.zbar_m = c.z();
        const auto sun = light();
        const Surface surface{ .base = ThermosphereDragPolicy(air, 2.2, 20.0 * strength, BodyOrientation{}, panels + c),
            .sun = sun.sun,
            .epoch_s = sun.epoch_s,
            .cr = 1.3,
            .area_m2 = 20.0 * strength,
            .point_m = panels + c };
        const Stepper stepper(Field(ip, CentralGravityPolicy{}, surface));
        auto s = start();
        s.g.p = Vector3d(-6778137.0, 0.0, 0.0) - (s.g.R * c);
        s.nu_B.head<3>() << 0.0, 0.001, 0.0;
        s.nu_B.tail<3>() = (s.g.R.transpose() * Vector3d(0.0, -7668.0, 0.0)) - Vector3d(s.nu_B.head<3>()).cross(c);
        for (int k = 0; k < 360; ++k) s = Stepper::unpack(stepper.step(k * 10.0, s, 10.0));
        s.g.p += s.g.R * c;
        return s;
    };
    const auto at = fly(Vector3d::Zero(), 1.0);
    const auto away = fly(Vector3d(1.0, -0.7, 0.4), 1.0);
    const auto none = fly(Vector3d::Zero(), 0.0);
    CAPTURE((at.g.p - away.g.p).norm(), (at.g.R - away.g.R).norm(), (at.g.R - none.g.R).norm());
    CHECK((at.g.p - away.g.p).norm() < 1e-5);
    CHECK((at.g.R - away.g.R).norm() < 1e-7);
    CHECK((at.g.R - none.g.R).norm() > 0.1); // the torque matters
}

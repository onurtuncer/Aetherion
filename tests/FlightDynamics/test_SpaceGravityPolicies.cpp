// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// test_SpaceGravityPolicies.cpp
//
// Gravity for orbital flight in the vector field and the stepper (ADR-0019).
// ------------------------------------------------------------------------------

#include <Aetherion/Environment/Ephemeris.h>
#include <Aetherion/Environment/SphericalHarmonicGravity.h>
#include <Aetherion/FlightDynamics/Policies/GravityPolicies.h>
#include <Aetherion/FlightDynamics/Policies/SpaceGravityPolicies.h>
#include <Aetherion/ODE/RKMK/Integrators/ExplicitDop853_RKMK_ProductSE3.h>
#include <Aetherion/RigidBody/InertialParameters.h>
#include <Aetherion/RigidBody/SixDofStepper.h>
#include <Aetherion/RigidBody/VectorField.h>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Dense>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

using namespace Aetherion;
using namespace Aetherion::FlightDynamics;

namespace {

    using Field = Environment::SphericalHarmonicField;
    using Eigen::Matrix3d;
    using Eigen::Vector3d;

    Math::Lie::SE3<double> pose(const Matrix3d& R, const Vector3d& p)
    {
        return { R, p };
    }

    const Vector3d kPosition(-4292653.41, 955168.47, 5139356.57);
    const Vector3d kVelocity(109.649663, -7527.726490, 1484.521489);

    Matrix3d someAttitude()
    {
        return Eigen::AngleAxisd(0.7, Vector3d(1.0, -2.0, 0.5).normalized()).toRotationMatrix();
    }

    using WithSunAndMoon = WithThirdBodies<CentralGravityPolicy>;

    /// NASA's orbital check case 4: point-mass Earth, Sun and Moon, from 2007-11-20 0 h UTC.
    WithSunAndMoon sunAndMoon()
    {
        const auto arcs = Environment::ReadEphemerisArcs(EPHEMERIS_DATA_DIR "/de405_2007-11-19.txt");
        using std::chrono::year;
        WithSunAndMoon policy{ .base = { .mu = 3.98600436e14 } };
        policy.bodies = { { std::make_shared<const Environment::EphemerisArc>(arcs.at(0)), 1.3271244e20 },
            { std::make_shared<const Environment::EphemerisArc>(arcs.at(1)), 4.90266e12 } };
        policy.epoch_s = Environment::EphemerisTime(std::chrono::sys_days{ year{ 2007 } / 11 / 20 }, 33);
        return policy;
    }

} // namespace

TEST_CASE("SphericalHarmonicGravityPolicy: the field turns with the Earth", "[gravity][policy]")
{
    const auto field = std::make_shared<const Field>(Field::GemT1());
    const BodyOrientation spin{ .angle0_rad = 0.4, .rate_rad_s = 7.3e-5 };
    const SphericalHarmonicGravityPolicy policy(field, spin);

    const double t = 5000.0, mass = 3.0;
    const Matrix3d R = someAttitude();
    const auto w = policy(pose(R, kPosition), mass, t);

    const double angle = 0.4 + (7.3e-5 * t);
    const Vector3d fixed = Eigen::AngleAxisd(-angle, Vector3d::UnitZ()) * kPosition;
    const auto a = field->acceleration(Environment::Vec3<double>{ fixed.x(), fixed.y(), fixed.z() });
    const Vector3d expected = mass * (R.transpose() * (Eigen::AngleAxisd(angle, Vector3d::UnitZ()) * Vector3d(a[0], a[1], a[2])));
    CHECK((w.f.tail<3>() - expected).norm() < 1e-13);
    CHECK(w.f.head<3>().norm() == 0.0);

    // At another time the same place feels another field: the tesseral terms, about 1e-5 of g.
    const auto later = policy(pose(R, kPosition), mass, t + 20000.0);
    const double change = (later.f.tail<3>() - w.f.tail<3>()).norm() / mass;
    CHECK((change > 1e-6 && change < 1e-3));
    CHECK_THROWS_AS(SphericalHarmonicGravityPolicy(nullptr), std::invalid_argument);
}

TEST_CASE("SphericalHarmonicGravityPolicy: a tilted pole tilts the field", "[gravity][policy]")
{
    // The zonal part alone does not depend on the angle, so only the tilt can matter.
    const auto field = std::make_shared<const Field>("J2", 3.986004418e14, 6378137.0, 2,
        std::vector<Field::Coefficient>{ { 2, 0, -4.84165e-4, 0.0 } });
    const Matrix3d tilt = Eigen::AngleAxisd(0.3, Vector3d::UnitX()).toRotationMatrix();
    const SphericalHarmonicGravityPolicy straight(field);
    const SphericalHarmonicGravityPolicy tilted(field, BodyOrientation{ .poleFromInertial = tilt });

    const auto a = tilted(pose(Matrix3d::Identity(), kPosition), 1.0, 777.0).f.tail<3>().eval();
    const auto b = straight(pose(Matrix3d::Identity(), tilt * kPosition), 1.0, 777.0).f.tail<3>().eval();
    CHECK((a - (tilt.transpose() * b)).norm() < 1e-13);
}

TEST_CASE("GravityWrench: a policy without time is called as before", "[gravity][policy]")
{
    const auto g = pose(someAttitude(), kPosition);
    const J2GravityPolicy j2;
    CHECK(GravityWrench(j2, g, 2.0, 99.0).f == j2(g, 2.0).f);
}

TEST_CASE("WithGravityGradient: torque of a dumbbell from its two weights", "[gravity][gradient]")
{
    // Two masses of m/2 at +-d on an axis: the torque can be summed directly.
    const double m = 100.0, d = 5.0;
    const Vector3d axis = Vector3d(0.6, -0.3, 0.8).normalized();
    const Matrix3d inertia = m * d * d * (Matrix3d::Identity() - (axis * axis.transpose()));
    const WithGravityGradient<CentralGravityPolicy> policy{ .base = {}, .inertia_kg_m2 = inertia };

    const Matrix3d R = someAttitude();
    const Vector3d torque = policy(pose(R, kPosition), m, 0.0).f.head<3>();

    // In long double, because the two weights cancel to 1e-6.
    using V = Eigen::Matrix<long double, 3, 1>;
    const V r = (R.transpose() * kPosition).cast<long double>(), arm = (d * axis).cast<long double>();
    V sum = V::Zero();
    for (const long double sign : { 1.0L, -1.0L }) {
        const V at = r + (sign * arm);
        const long double n = at.norm();
        sum += (sign * arm).cross(V(at * (-0.5L * m * static_cast<long double>(policy.mu) / (n * n * n))));
    }
    CHECK(torque.norm() > 1e-3);
    CHECK((torque - sum.cast<double>()).norm() < 1e-8 * torque.norm());
}

TEST_CASE("WithGravityGradient: zero on a principal axis, inverse cube of the distance", "[gravity][gradient]")
{
    const Matrix3d inertia = Vector3d(100.0, 250.0, 300.0).asDiagonal();
    const WithGravityGradient<CentralGravityPolicy> policy{ .base = {}, .inertia_kg_m2 = inertia };
    CHECK(policy(pose(Matrix3d::Identity(), Vector3d(0.0, 7e6, 0.0)), 1.0, 0.0).f.head<3>().norm() == 0.0);

    const Vector3d near = policy(pose(someAttitude(), kPosition), 1.0, 0.0).f.head<3>();
    const Vector3d far = policy(pose(someAttitude(), 2.0 * kPosition), 1.0, 0.0).f.head<3>();
    CHECK((near - (8.0 * far)).norm() < 1e-14 * near.norm());

    // The long axis (least inertia, x) turned a little off the vertical is pulled back.
    const Vector3d vertical(7e6, 0.0, 0.0);
    const Matrix3d off = Eigen::AngleAxisd(0.1, Vector3d::UnitZ()).toRotationMatrix();
    CHECK(policy(pose(off, vertical), 1.0, 0.0).f(2) < 0.0);
}

TEST_CASE("Implicit stepper: every step of an orbit converges, on one tape", "[gravity][stepper]")
{
    using Gravity = WithGravityGradient<CentralGravityPolicy>;
    using VF = RigidBody::VectorField<Gravity>;
    using Stepper = RigidBody::SixDoFStepper<VF>;
    static_assert(Stepper::Integrator::kKeepsTape);

    RigidBody::InertialParameters ip{};
    ip.mass_kg = 1000.0;
    ip.Ixx = 500.0;
    ip.Iyy = 12250.0;
    ip.Izz = 12250.0;
    const Gravity gravity{ .base = {}, .inertia_kg_m2 = Vector3d(500.0, 12250.0, 12250.0).asDiagonal() };
    const Stepper stepper(VF(ip, gravity));
    int tapes = 0;
    for (const double h : { 0.01, 0.1, 1.0, 10.0 }) {
        RigidBody::StateD s{};
        s.g = pose(someAttitude(), kPosition);
        s.nu_B << 0.0, -0.00113, 0.0, s.g.R.transpose() * kVelocity;
        s.m = ip.mass_kg;
        for (int k = 0; k < 200; ++k) {
            const auto res = stepper.step(k * h, s, h);
            CAPTURE(h, k, res.residual_norm);
            REQUIRE(res.converged);
            REQUIRE(res.iters <= 4);
            tapes += res.tapes_recorded;
            s = Stepper::unpack(res);
        }
    }
    CHECK(tapes == 1);
}

TEST_CASE("SphericalHarmonicGravityPolicy: an orbit keeps its Jacobi integral", "[gravity][stepper]")
{
    // In a field that turns at a constant rate, energy is not conserved but
    // v^2/2 - U - omega . (r x v) is. A wrong time, sign or frame breaks it.
    using VF = RigidBody::VectorField<WithGravityGradient<SphericalHarmonicGravityPolicy>>;
    using Stepper = RigidBody::SixDoFStepper<VF>;

    RigidBody::InertialParameters ip{};
    ip.mass_kg = 500.0;
    ip.Ixx = 100.0;
    ip.Iyy = 250.0;
    ip.Izz = 300.0;
    const auto field = std::make_shared<const Field>(Field::GemT1());
    const BodyOrientation spin{ .angle0_rad = 1.1 };
    const SphericalHarmonicGravityPolicy gravity(field, spin);
    const Matrix3d inertia = Vector3d(100.0, 250.0, 300.0).asDiagonal();
    const Stepper stepper(VF(ip, { .base = gravity, .inertia_kg_m2 = inertia }));

    RigidBody::StateD s{};
    s.g = pose(someAttitude(), kPosition);
    s.nu_B << 0.0, -0.001, 0.0005, s.g.R.transpose() * kVelocity;
    s.m = ip.mass_kg;

    const auto integrals = [&](double t) {
        const Vector3d v = s.g.R * s.nu_B.tail<3>();
        const Vector3d fixed = spin.fixedFromInertial(t) * s.g.p;
        const double energy = (0.5 * v.squaredNorm()) - field->potential(Environment::Vec3<double>{ fixed.x(), fixed.y(), fixed.z() });
        return std::pair(energy - (spin.rate_rad_s * s.g.p.cross(v).z()), energy);
    };
    const auto [jacobi0, energy0] = integrals(0.0);
    double jacobiDrift = 0.0, energyChange = 0.0;
    const double h = 20.0;
    for (int k = 0; k < 280; ++k) { // about one revolution
        const auto res = stepper.step(k * h, s, h);
        REQUIRE(res.converged);
        s = Stepper::unpack(res);
        const auto [jacobi, energy] = integrals((k + 1) * h);
        jacobiDrift = std::max(jacobiDrift, std::abs(jacobi - jacobi0));
        energyChange = std::max(energyChange, std::abs(energy - energy0));
    }
    CAPTURE(jacobiDrift, energyChange);
    CHECK(jacobiDrift < 0.01 * energyChange);
    CHECK(energyChange > 10.0); // [m^2/s^2] the field does turn
}

TEST_CASE("WithThirdBodies: adds to the base, in body axes", "[gravity][policy][thirdbody]")
{
    const auto policy = sunAndMoon();
    const auto g = pose(someAttitude(), kPosition);
    const double mass = 400.0, t = 7000.0;
    const Vector3d extra = (policy(g, mass, t).f - policy.base(g, mass).f).tail<3>();

    Vector3d expected = Vector3d::Zero();
    for (const auto& b : policy.bodies) {
        const auto a = Environment::ThirdBodyGravity(Environment::Vec3<double>{ kPosition.x(), kPosition.y(), kPosition.z() },
            b.path->position(policy.epoch_s + t, 0.0), b.mu_m3_s2);
        expected += Vector3d(a[0], a[1], a[2]);
    }
    CHECK((extra - (mass * (g.R.transpose() * expected))).norm() < 1e-11);
    CHECK((expected.norm() > 1e-7 && expected.norm() < 2e-6)); // [m/s^2] in low Earth orbit
}

TEST_CASE("WithThirdBodies: eight hours of the ISS end where an independent integration does", "[gravity][stepper][thirdbody]")
{
    // tests/Environment/data/third_body_reference.py: jplephem and SciPy, none of this code. The bodies move the
    // end by 26 m.
    const Vector3d position(-1024259.614391, -6151102.123095, 2599955.982613);
    const Vector3d velocity(4736.656568865, -3000.727683356, -5251.725091811);

    using VF = RigidBody::VectorField<WithSunAndMoon>;
    RigidBody::InertialParameters ip{};
    ip.mass_kg = 1000.0;
    ip.Ixx = 500.0;
    ip.Iyy = 12250.0;
    ip.Izz = 12250.0;
    const VF field(ip, sunAndMoon());

    const auto fly = [&](const auto& stepper, double h, int& tapes) {
        RigidBody::StateD s{};
        s.g = pose(someAttitude(), kPosition);
        s.nu_B << 0.0, -0.00113, 0.0, s.g.R.transpose() * kVelocity;
        s.m = ip.mass_kg;
        for (int k = 0; k * h < 28800.0; ++k) {
            const auto res = stepper.step(k * h, s, h);
            REQUIRE(res.converged);
            if constexpr (requires { res.tapes_recorded; }) tapes += res.tapes_recorded;
            s = std::decay_t<decltype(stepper)>::unpack(res);
        }
        return s;
    };

    int tapes = 0;
    using Implicit = RigidBody::SixDoFStepper<VF>;
    static_assert(Implicit::Integrator::kKeepsTape);
    const auto a = fly(Implicit(field), 10.0, tapes);
    CAPTURE((a.g.p - position).norm());
    CHECK((a.g.p - position).norm() < 0.02);
    CHECK(tapes == 1);

    using Explicit = RigidBody::SixDoFStepper<VF, 7,
        ODE::RKMK::Integrators::ExplicitDop853_RKMK_ProductSE3<RigidBody::KinematicsXiField, VF, 7>>;
    const auto b = fly(Explicit(field), 30.0, tapes);
    CAPTURE((b.g.p - position).norm(), ((b.g.R * b.nu_B.tail<3>()) - velocity).norm());
    CHECK((b.g.p - position).norm() < 1e-4);
    CHECK(((b.g.R * b.nu_B.tail<3>()) - velocity).norm() < 1e-7);
}

TEST_CASE("WithThirdBodies: a run past the end of the ephemeris stops, on a kept tape too", "[gravity][stepper][thirdbody]")
{
    using VF = RigidBody::VectorField<WithSunAndMoon>;
    using Stepper = RigidBody::SixDoFStepper<VF>;
    RigidBody::InertialParameters ip{};
    ip.mass_kg = 1000.0;
    ip.Ixx = ip.Iyy = ip.Izz = 500.0;
    const auto policy = sunAndMoon();
    const Stepper stepper(VF(ip, policy));
    RigidBody::StateD s{};
    s.g = pose(someAttitude(), kPosition);
    s.nu_B << 0.0, 0.0, 0.0, s.g.R.transpose() * kVelocity;
    s.m = ip.mass_kg;

    const double last = policy.bodies.front().path->end() - policy.epoch_s;
    REQUIRE(stepper.step(last - 20.0, s, 10.0).converged);
    CHECK_THROWS_AS(stepper.step(last + 10.0, s, 10.0), std::out_of_range);
}

TEST_CASE("WithThirdBodies: another Moon or epoch is another tape", "[gravity][thirdbody]")
{
    const auto policy = sunAndMoon();
    auto copy = policy;
    CHECK(policy.tapeConstantsIdentical(copy));
    copy.epoch_s += 1.0;
    CHECK_FALSE(policy.tapeConstantsIdentical(copy));
    copy = policy;
    copy.bodies.pop_back();
    CHECK_FALSE(policy.tapeConstantsIdentical(copy));
    copy = policy;
    copy.bodies.back().mu_m3_s2 *= 2.0;
    CHECK_FALSE(policy.tapeConstantsIdentical(copy));
}

TEST_CASE("BodyOrientation::Earth: eight hours with every model end where an independent integration does", "[gravity][stepper][orientation]")
{
    // tests/Environment/data/earth_orientation_reference.py: GEM-T1, the Sun and the Moon, and a new matrix from
    // ERFA at every evaluation. Here the Earth turns at a constant rate from the matrix of the start; the script
    // gives 13 mm for that.
    const Vector3d expected(-1255255.530756, -6089440.014718, 2656913.813528);
    using Gravity = WithThirdBodies<SphericalHarmonicGravityPolicy>;
    using VF = RigidBody::VectorField<Gravity>;
    using std::chrono::year;
    const auto bodies = sunAndMoon();
    const auto orientation =
        BodyOrientation::Earth(std::chrono::sys_days{ year{ 2007 } / 11 / 20 }, 33, { -0.469, 0.1, 0.2 });
    const Gravity gravity{ .base = SphericalHarmonicGravityPolicy(std::make_shared<const Field>(Field::GemT1()), orientation),
        .bodies = bodies.bodies,
        .epoch_s = bodies.epoch_s };

    RigidBody::InertialParameters ip{};
    ip.mass_kg = 1000.0;
    ip.Ixx = ip.Iyy = ip.Izz = 500.0;
    const auto fly = [&](const auto& stepper, double h) {
        RigidBody::StateD s{};
        s.g = pose(someAttitude(), kPosition);
        s.nu_B << 0.0, 0.0, 0.0, s.g.R.transpose() * kVelocity;
        s.m = ip.mass_kg;
        for (int k = 0; k * h < 28800.0; ++k) {
            const auto res = stepper.step(k * h, s, h);
            REQUIRE(res.converged);
            s = std::decay_t<decltype(stepper)>::unpack(res);
        }
        return (s.g.p - expected).norm();
    };
    using Explicit = RigidBody::SixDoFStepper<VF, 7,
        ODE::RKMK::Integrators::ExplicitDop853_RKMK_ProductSE3<RigidBody::KinematicsXiField, VF, 7>>;
    const double withDop853 = fly(Explicit(VF(ip, gravity)), 30.0);
    const double withRadau = fly(RigidBody::SixDoFStepper<VF>(VF(ip, gravity)), 10.0);
    CAPTURE(withDop853, withRadau);
    CHECK((withDop853 > 0.010 && withDop853 < 0.016));
    CHECK(withRadau < 0.03);
}

TEST_CASE("BodyOrientation: polar motion is part of the tape", "[gravity][orientation]")
{
    const BodyOrientation a{};
    BodyOrientation b{};
    CHECK(a.identical(b));
    b.fixedFromPole = Eigen::AngleAxisd(1e-6, Vector3d::UnitX()).toRotationMatrix();
    CHECK_FALSE(a.identical(b));
    CHECK((b.fixedFromInertial(100.0) - (b.fixedFromPole * a.fixedFromInertial(100.0))).norm() == 0.0);
}

TEST_CASE("VectorField: the orbit does not depend on where the body origin is", "[gravity][stepper][com]")
{
    // The same tumbling body twice, once with its origin at the centre of mass and once 5 m away, as in NASA's model
    // of the ISS. With gravity taken at the origin the two are 52 m apart after two hours.
    using Gravity = WithGravityGradient<J2GravityPolicy>;
    using VF = RigidBody::VectorField<Gravity>;
    using Stepper = RigidBody::SixDoFStepper<VF, 7,
        ODE::RKMK::Integrators::ExplicitDop853_RKMK_ProductSE3<RigidBody::KinematicsXiField, VF, 7>>;
    const Vector3d offset(3.0, -2.0, 3.5);
    const Vector3d inertia(1.0e6, 2.5e6, 3.0e6);

    const auto fly = [&](const Vector3d& c) {
        RigidBody::InertialParameters ip{};
        ip.mass_kg = 4.0e5;
        ip.Ixx = inertia.x();
        ip.Iyy = inertia.y();
        ip.Izz = inertia.z();
        ip.xbar_m = c.x();
        ip.ybar_m = c.y();
        ip.zbar_m = c.z();
        const Stepper stepper(VF(ip, { .base = {}, .inertia_kg_m2 = inertia.asDiagonal() }));
        const Vector3d w(0.0005, -0.00113, 0.0003);
        RigidBody::StateD s{};
        s.g = pose(someAttitude(), kPosition - (someAttitude() * c));
        s.nu_B << w, (s.g.R.transpose() * kVelocity) - w.cross(c);
        s.m = ip.mass_kg;
        for (int k = 0; k < 360; ++k) s = Stepper::unpack(stepper.step(k * 20.0, s, 20.0));
        s.g.p += s.g.R * c; // the centre of mass
        return s;
    };
    const auto at = fly(Vector3d::Zero());
    const auto away = fly(offset);
    CAPTURE((at.g.p - away.g.p).norm(), (at.g.R - away.g.R).norm());
    CHECK((at.g.p - away.g.p).norm() < 1e-4);
    CHECK((at.g.R - away.g.R).norm() < 1e-7); // rounding of the momentum terms, 2e-8
}

// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// test_SolarPanelPolicies.cpp
// ------------------------------------------------------------------------------

#include <Aetherion/Environment/GroundToSpaceAtmosphere.h>
#include <Aetherion/FlightDynamics/Policies/SolarPanelPolicies.h>
#include <Aetherion/FlightDynamics/Policies/SolarRadiationPolicies.h>
#include <Aetherion/FlightDynamics/Policies/SpaceDragPolicies.h>
#include <Aetherion/ODE/RKMK/Integrators/ExplicitDop853_RKMK_ProductSE3.h>
#include <Aetherion/FlightDynamics/Policies/AeroPolicies.h>
#include <Aetherion/FlightDynamics/Policies/GravityPolicies.h>
#include <Aetherion/RigidBody/InertialParameters.h>
#include <Aetherion/RigidBody/SixDofStepper.h>
#include <Aetherion/RigidBody/VectorField.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <cppad/cppad.hpp>

#include <Eigen/Dense>

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

using namespace Aetherion;
using namespace Aetherion::FlightDynamics;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
using Eigen::Vector3d;

namespace {

    using Body = WithSolarRadiation<ThermosphereDragPolicy>;
    using Satellite = WithSolarPanels<Body>;
    static_assert(AeroPolicy<Satellite>);
    static_assert(AeroPolicy<WithSolarPanels<ZeroAeroPolicy, Environment::GroundToSpaceAtmosphere>>);

    constexpr double kDegree = std::numbers::pi / 180.0;
    const std::chrono::sys_time<std::chrono::milliseconds> kEpoch = std::chrono::sys_days{ std::chrono::year{ 2007 } / 11 / 20 };
    const double kEpoch_s = Environment::EphemerisTime(kEpoch, 33);

    std::shared_ptr<const Environment::EphemerisArc> sun()
    {
        static const auto arc = std::make_shared<const Environment::EphemerisArc>(
            Environment::ReadEphemerisArcs(EPHEMERIS_DATA_DIR "/de405_2007-11-19.txt").at(0));
        return arc;
    }

    std::shared_ptr<const Environment::MarshallThermosphere> air()
    {
        static const auto model = std::make_shared<const Environment::MarshallThermosphere>(
            Environment::SolarActivity{ .f107 = 128.8, .f107Mean = 128.8, .ap = 15.7 }, kEpoch);
        return model;
    }

    /// 1000 kg with two wings of 10 m^2 that turn about the y axis.
    Satellite satellite(double offset_rad = 0.0)
    {
        const SolarPanel left{ .area_m2 = 10.0, .centre_m = { 0.1, 4.0, 0.0 }, .angle_rad = offset_rad };
        auto right = left;
        right.centre_m.y() = -4.0;
        return { Body{ .base = ThermosphereDragPolicy(air(), 2.2, 2.0, BodyOrientation{}), .sun = sun(), .epoch_s = kEpoch_s, .cr = 1.3, .area_m2 = 2.0 },
            { left, right }, air(), BodyOrientation{}, sun(), kEpoch_s };
    }

    RigidBody::StateD start(double altitude_m)
    {
        const double r = 6378137.0 + altitude_m;
        RigidBody::StateD s{};
        s.g = Math::Lie::SE3<double>{ Eigen::AngleAxisd(0.7, Vector3d(1.0, -2.0, 0.5).normalized()).toRotationMatrix(), Vector3d(-r, 0.0, 0.0) };
        const double v = std::sqrt(3.986004418e14 / r);
        s.nu_B << 0.0, 0.001, 0.0, s.g.R.transpose() * Vector3d(0.0, -v * std::cos(0.9), v * std::sin(0.9));
        s.m = 1000.0;
        return s;
    }

    Vector3d toSun(const RigidBody::StateD& s, double t)
    {
        const auto p = sun()->position(kEpoch_s, t);
        return s.g.R.transpose() * (Vector3d(p[0], p[1], p[2]) - s.g.p).normalized();
    }

} // namespace

TEST_CASE("PlateInAir: the momentum of the molecules, side by side", "[panels]")
{
    struct Row
    {
        double speed, degrees, specular, plate_K, across, along;
    };
    // tests/Environment/data/plate_in_air_reference.py, at 1000 K.
    constexpr double rho = 4.0e-12, p = 1.2e-6;
    constexpr std::array rows{
        Row{ 7600.0, 90.0, 0, 300.0, -2.436702249323e-04, 0.0 },
        Row{ 7600.0, 30.0, 0, 300.0, -6.467511246616e-05, -1.000432546452e-04 },
        Row{ 7600.0, 30.0, 0.4, 350.0, -8.624781619554e-05, -6.002595278711e-05 },
        Row{ 7600.0, 1.0, 0.1, 300.0, -6.946038977913e-07, -1.230386556558e-05 },
        Row{ 7600.0, 0.0, 0, 300.0, 0.0, -1.328538891600e-05 },
        Row{ 300.0, 50.0, 0.2, 300.0, -1.268706367376e-06, -2.930697001189e-07 },
    };
    for (const auto& r : rows) {
        const Vector3d v(r.speed * std::cos(r.degrees * kDegree), 0.0, r.speed * std::sin(r.degrees * kDegree));
        for (const double sign : { 1.0, -1.0 }) {
            const Vector3d f = PlateInAir<double>(sign * Vector3d::UnitZ(), v, 3.0, rho, p, 1000.0, r.specular, r.plate_K) / 3.0;
            CAPTURE(r.speed, r.degrees, sign);
            CHECK_THAT(f.z(), WithinAbs(r.across, 1e-10 * std::abs(r.across + r.along)));
            CHECK_THAT(f.x(), WithinAbs(r.along, 1e-10 * std::abs(r.across + r.along)));
            CHECK(f.y() == 0.0);
        }
    }
    CHECK(PlateInAir<double>(Vector3d::UnitZ(), Vector3d::Zero(), 3.0, rho, p, 1000.0, 0.0, 300.0).norm() == 0.0);
}

TEST_CASE("PlateInLight: black, mirror, white, and a sphere made of plates", "[panels]")
{
    const Vector3d n = Vector3d::UnitZ(), s = Vector3d(std::sin(0.8), 0.0, std::cos(0.8));
    const auto near = [](const Vector3d& a, const Vector3d& b) { return (a - b).norm() < 1e-11; };
    CHECK(near(PlateInLight<double>(n, n, 0.0, 0.0), -n));
    CHECK(near(PlateInLight<double>(n, n, 1.0, 0.0), -2.0 * n));
    CHECK(near(PlateInLight<double>(n, n, 0.0, 1.0), (-5.0 / 3.0) * n));
    CHECK(near(PlateInLight<double>(n, s, 0.0, 0.0), -std::cos(0.8) * s));
    CHECK(near(PlateInLight<double>(n, s, 1.0, 0.0), -2.0 * std::pow(std::cos(0.8), 2) * n));
    CHECK(near(PlateInLight<double>(-n, s, 0.3, 0.2), PlateInLight<double>(n, s, 0.3, 0.2)));
    CHECK(PlateInLight<double>(n, Vector3d::UnitX(), 0.3, 0.2).norm() < 1e-11);

    // A sphere has 1 if it is black or a mirror and 1 + 4/9 if it is white. Each plate has two sides, the sphere one.
    for (const auto& [specular, diffuse, expected] : { std::array{ 0.0, 0.0, 1.0 }, { 1.0, 0.0, 1.0 }, { 0.0, 1.0, 13.0 / 9.0 } }) {
        Vector3d sum = Vector3d::Zero();
        constexpr int rings = 400;
        for (int i = 0; i < rings; ++i) {
            const double z = ((2.0 * i) + 1.0) / rings - 1.0, rho = std::sqrt(1.0 - (z * z));
            for (int j = 0; j < 8; ++j) {
                const double a = j * std::numbers::pi / 4.0;
                sum += PlateInLight<double>({ rho * std::cos(a), rho * std::sin(a), z }, n, specular, diffuse) * (4.0 / (8.0 * rings));
            }
        }
        CAPTURE(specular, diffuse);
        CHECK_THAT(-0.5 * sum.z(), WithinRel(expected, 1e-4));
    }
}

TEST_CASE("WithSolarPanels: a panel turns to the Sun about its hinge", "[panels]")
{
    const Vector3d s = Vector3d(0.4, 0.6, -0.7).normalized();
    SolarPanel panel{ .hinge = Vector3d(0.0, 1.0, 0.0), .normal = Vector3d::UnitZ() };
    const Vector3d n = Satellite::normal<double>(panel, s);
    CHECK_THAT(n.norm(), WithinAbs(1.0, 1e-12));
    CHECK_THAT(n.y(), WithinAbs(0.0, 1e-12));
    CHECK_THAT(n.dot(s), WithinAbs(std::hypot(s.x(), s.z()), 1e-9)); // no angle faces it better
    panel.angle_rad = 0.3;
    CHECK_THAT(Satellite::normal<double>(panel, s).dot(n), WithinAbs(std::cos(0.3), 1e-12));
    CHECK(Satellite::normal<double>(panel, s).cross(n).y() < 0.0); // right-handed about the hinge
    panel.angle_rad = 0.0;
    CHECK((Satellite::normal<double>(panel, Vector3d::UnitY()) - Vector3d::UnitZ()).norm() < 1e-12); // the Sun on the hinge
    panel.followsSun = false;
    CHECK((Satellite::normal<double>(panel, s) - Vector3d::UnitZ()).norm() < 1e-15);
}

TEST_CASE("WithSolarPanels: the forces of the body and of every panel, at its centre", "[panels]")
{
    auto s = start(500e3);
    s.nu_B.head<3>() << 0.01, -0.02, 0.03;
    const auto with = satellite(0.2);
    const auto total = with(s.g, s.nu_B, 1000.0, 100.0);
    const auto body = with.base()(s.g, s.nu_B, 1000.0, 100.0);

    Vector3d force = Vector3d::Zero(), moment = Vector3d::Zero();
    const Vector3d sunward = toSun(s, 100.0);
    const Vector3d fixed = BodyOrientation{}.fixedFromInertial(100.0) * s.g.p;
    const auto state = air()->evaluate(Environment::Vec3<double>{ fixed.x(), fixed.y(), fixed.z() }, 100.0);
    const auto p = sun()->position(kEpoch_s, 100.0);
    const double lit = 1361.0 / 299792458.0 * std::pow(149597870700.0 / (Vector3d(p[0], p[1], p[2]) - s.g.p).norm(), 2);
    for (const auto& panel : with.panels()) {
        // The plate by itself in the inertial frame.
        const Vector3d n = Satellite::normal<double>(panel, sunward);
        const Vector3d at = s.g.p + (s.g.R * panel.centre_m);
        const Vector3d velocity = (s.g.R * (s.nu_B.tail<3>() + s.nu_B.head<3>().cross(panel.centre_m))) -
                                  Vector3d(0.0, 0.0, BodyOrientation{}.rate_rad_s).cross(at);
        const Vector3d f = (PlateInLight<double>(n, sunward, 0.05, 0.15) * (10.0 * lit)) +
                           PlateInAir<double>(n, s.g.R.transpose() * velocity, 10.0, state.density_kg_m3, state.pressure_Pa, state.temperature_K, 0.0, 300.0);
        force += f;
        moment += panel.centre_m.cross(f);
    }
    CHECK((Vector3d(total.f.tail<3>() - body.f.tail<3>()) - force).norm() < 2e-4 * force.norm());
    CHECK((Vector3d(total.f.head<3>() - body.f.head<3>()) - moment).norm() < 2e-4 * force.norm());
    CHECK(force.norm() > 1e-5);

    const Satellite dark(with.base(), with.panels(), nullptr, BodyOrientation{}, sun(), kEpoch_s);
    s.g.p = -s.g.p; // behind the Earth
    CHECK(Vector3d(dark(s.g, s.nu_B, 1000.0, 100.0).f.tail<3>() - with.base()(s.g, s.nu_B, 1000.0, 100.0).f.tail<3>()).norm() < 1e-15);
}

TEST_CASE("WithSolarPanels: refuses what is no panel", "[panels]")
{
    const auto make = [](const SolarPanel& p) { return WithSolarPanels<ZeroAeroPolicy>({}, { p }, air(), BodyOrientation{}, sun(), kEpoch_s); };
    CHECK_NOTHROW(make({ .area_m2 = 1.0, .hinge = Vector3d(0.0, 3.0, 0.0), .normal = Vector3d(0.0, 1.0, 2.0) }));
    CHECK_THROWS_AS(make({ .hinge = Vector3d::Zero() }), std::invalid_argument);
    CHECK_THROWS_AS(make({ .normal = Vector3d::UnitY() }), std::invalid_argument);
    CHECK_THROWS_AS(make({ .lightSpecular = 0.7, .lightDiffuse = 0.4 }), std::invalid_argument);
    CHECK_THROWS_AS(make({ .airSpecular = -0.1 }), std::invalid_argument);
    CHECK_THROWS_AS(make({ .area_m2 = -1.0 }), std::invalid_argument);
    CHECK_THROWS_AS(make({ .temperature_K = 0.0 }), std::invalid_argument);
    CHECK_THROWS_AS(WithSolarPanels<ZeroAeroPolicy>({}, {}, air(), BodyOrientation{}, nullptr, kEpoch_s), std::invalid_argument);
}

TEST_CASE("WithSolarPanels: the derivative by the attitude, edge-on too", "[panels][cppad]")
{
    using AD = CppAD::AD<double>;
    const auto with = satellite();
    auto fixed = with.panels();
    for (auto& p : fixed) p.followsSun = false;
    const Satellite still(with.base(), fixed, air(), BodyOrientation{}, sun(), kEpoch_s);
    const auto s = start(500e3);

    // Turned by a small angle about each body axis.
    const auto turned = [&]<class S>(const Satellite& policy, const Eigen::Matrix3d& R, const std::vector<S>& a) {
        Math::Lie::SE3<S> g{};
        Eigen::Matrix<S, 3, 3> small;
        small << S(1.0), -a[2], a[1], a[2], S(1.0), -a[0], -a[1], a[0], S(1.0);
        g.R = R.template cast<S>() * small;
        g.p = s.g.p.template cast<S>();
        const Eigen::Matrix<S, 6, 1> nu = s.nu_B.template cast<S>();
        const auto w = policy(g, nu, S(1000.0), S(100.0));
        std::vector<S> out(6);
        for (std::size_t i = 0; i < 6; ++i) out[i] = w.f(static_cast<Eigen::Index>(i)) * 1e6;
        return out;
    };
    // The normal of the fixed panels across the flight: the air sees their edge.
    Eigen::Matrix3d edge;
    const Vector3d v = (s.g.R * s.nu_B.tail<3>()).normalized();
    edge.col(0) = v;
    edge.col(2) = v.cross(Vector3d(0.3, 0.2, 0.9)).normalized();
    edge.col(1) = edge.col(2).cross(edge.col(0));
    for (const auto& [policy, R] : { std::pair{ &with, s.g.R }, std::pair{ &still, edge } }) {
        std::vector<AD> x(3, 0.0);
        CppAD::Independent(x);
        CppAD::ADFun<double> f(x, turned(*policy, R, x));
        const auto J = f.Jacobian(std::vector<double>(3, 0.0));
        for (std::size_t j = 0; j < 3; ++j) {
            std::vector<double> up(3, 0.0), down(3, 0.0);
            up[j] = 1e-5;
            down[j] = -1e-5;
            const auto a = turned(*policy, R, up), b = turned(*policy, R, down);
            for (std::size_t i = 0; i < 6; ++i) {
                CAPTURE(i, j);
                CHECK_THAT(J[(3 * i) + j], WithinAbs((a[i] - b[i]) / 2e-5, 1e-3));
            }
        }
    }
}

TEST_CASE("WithSolarPanels: both integrators fly the same, on one tape", "[panels][stepper]")
{
    using Field = RigidBody::VectorField<CentralGravityPolicy, Satellite>;
    using Explicit = RigidBody::SixDoFStepper<Field, 7,
        ODE::RKMK::Integrators::ExplicitDop853_RKMK_ProductSE3<RigidBody::KinematicsXiField, Field, 7>>;
    RigidBody::InertialParameters ip{};
    ip.mass_kg = 1000.0;
    ip.Ixx = 900.0;
    ip.Iyy = 500.0;
    ip.Izz = 1100.0;
    int tapes = 0;
    const auto fly = [&](const auto& stepper, double h) {
        auto s = start(500e3);
        for (int k = 0; k * h < 6000.0; ++k) { // a little more than one revolution, through the shadow
            const auto res = stepper.step(k * h, s, h);
            REQUIRE(res.converged);
            if constexpr (requires { res.tapes_recorded; }) tapes += res.tapes_recorded;
            s = std::decay_t<decltype(stepper)>::unpack(res);
        }
        return s;
    };
    const Field field(ip, CentralGravityPolicy{}, satellite());
    const auto a = fly(Explicit(field), 2.5), b = fly(Explicit(field), 5.0);
    const auto c = fly(RigidBody::SixDoFStepper<Field>(field), 5.0);
    const auto none = fly(Explicit(Field(ip, CentralGravityPolicy{}, Satellite(satellite().base(), {}, air(), BodyOrientation{}, sun(), kEpoch_s))), 5.0);
    CAPTURE((a.g.p - b.g.p).norm(), (a.g.p - c.g.p).norm(), (a.g.R - c.g.R).norm(), (a.g.p - none.g.p).norm(), tapes);
    CHECK((a.g.p - b.g.p).norm() < 1e-3);
    CHECK((a.g.p - c.g.p).norm() < 1e-3);
    CHECK((a.g.R - c.g.R).norm() < 1e-5);
    CHECK((a.g.p - none.g.p).norm() > 1.0); // the panels matter
    CHECK(tapes == 1);
}

TEST_CASE("WithSolarPanels: another panel, Sun or air is another tape", "[panels]")
{
    const auto a = satellite();
    CHECK(a.tapeConstantsIdentical(satellite()));
    CHECK_FALSE(a.tapeConstantsIdentical(satellite(0.1)));
    auto fewer = a.panels();
    fewer.pop_back();
    CHECK_FALSE(a.tapeConstantsIdentical(Satellite(a.base(), fewer, air(), BodyOrientation{}, sun(), kEpoch_s)));
    CHECK_FALSE(a.tapeConstantsIdentical(Satellite(a.base(), a.panels(), nullptr, BodyOrientation{}, sun(), kEpoch_s)));
    CHECK_FALSE(a.tapeConstantsIdentical(Satellite(a.base(), a.panels(), air(), BodyOrientation{}, sun(), kEpoch_s + 1.0)));
}

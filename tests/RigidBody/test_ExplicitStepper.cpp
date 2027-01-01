// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// SixDoFStepper with the explicit integrator. It needs no automatic
// differentiation, so these cases run in builds with and without it (ADR-0007).

#include <catch2/catch_test_macros.hpp>

#include <Aetherion/FlightDynamics/Policies/GravityPolicies.h>
#include <Aetherion/ODE/RKMK/Integrators/ExplicitDop853_RKMK_ProductSE3.h>
#include <Aetherion/ODE/RKMK/Integrators/ExplicitRK4_RKMK_ProductSE3.h>
#include <Aetherion/RigidBody/SixDofStepper.h>

#include <Eigen/Geometry>

#include <array>
#include <cmath>
#include <cstddef>

using namespace Aetherion;

namespace {

    using VF = RigidBody::VectorField<FlightDynamics::ZeroGravityPolicy>;
    using RK4 = ODE::RKMK::Integrators::ExplicitRK4_RKMK_ProductSE3<RigidBody::KinematicsXiField, VF, 7>;
    using Stepper = RigidBody::SixDoFStepper<VF, 7, RK4>;
    template <class F>
    using Dop853Stepper = RigidBody::SixDoFStepper<F, 7,
        ODE::RKMK::Integrators::ExplicitDop853_RKMK_ProductSE3<RigidBody::KinematicsXiField, F, 7>>;

    template <class Stepper = ::Stepper>
    RigidBody::StateD fly(const RigidBody::InertialParameters& ip, RigidBody::StateD s, double h, int steps)
    {
        const Stepper stepper(ip);
        for (int k = 0; k < steps; ++k) {
            const auto r = stepper.step(k * h, s, h);
            REQUIRE(r.converged);
            s = Stepper::unpack(r);
        }
        return s;
    }

    RigidBody::StateD start()
    {
        RigidBody::StateD s{};
        s.nu_B << 0.3, 0.2, 0.5, 1.0, -2.0, 0.5;
        s.m = 1.0;
        return s;
    }

    RigidBody::InertialParameters body(double Ixx, double Iyy, double Izz)
    {
        RigidBody::InertialParameters ip{};
        ip.mass_kg = 1.0;
        ip.Ixx = Ixx;
        ip.Iyy = Iyy;
        ip.Izz = Izz;
        return ip;
    }

} // namespace

TEST_CASE("Explicit stepper: a free sphere spins about a fixed axis and drifts in a straight line", "[RigidBody][rk4]")
{
    const auto s0 = start();
    const auto s1 = fly(body(0.4, 0.4, 0.4), s0, 0.01, 100);

    const Eigen::Vector3d w = s0.nu_B.head<3>();
    const Eigen::Matrix3d R = Eigen::AngleAxisd(w.norm() * 1.0, w.normalized()).toRotationMatrix();
    CHECK((s1.g.R - R).norm() < 1e-9);
    CHECK((s1.g.p - Eigen::Vector3d(s0.nu_B.tail<3>())).norm() < 1e-8);
    CHECK((s1.nu_B.head<3>() - w).norm() < 1e-14);
}

TEST_CASE("Explicit stepper: a tumbling brick keeps its angular momentum, at fourth order", "[RigidBody][rk4]")
{
    const auto ip = body(0.1, 0.3, 0.7);
    const auto s0 = start();
    const Eigen::Matrix3d I = Eigen::Vector3d(ip.Ixx, ip.Iyy, ip.Izz).asDiagonal();
    const auto error = [&](double h, int n) {
        const auto s = fly(ip, s0, h, n);
        return (s.g.R * I * s.nu_B.head<3>() - s0.g.R * I * s0.nu_B.head<3>()).norm();
    };
    const double coarse = error(0.4, 10);
    const double fine = error(0.2, 20);
    CHECK(fine < 1e-3);
    CHECK(std::log2(coarse / fine) > 3.5);
}

TEST_CASE("DOP853: the coefficients satisfy the quadrature conditions to order 8", "[RigidBody][dop853]")
{
    using T = ODE::RKMK::Integrators::Dop853Tableau;
    for (std::size_t i = 0; i < T::kStages; ++i) {
        double row = 0.0;
        for (std::size_t j = 0; j < i; ++j) row += T::a(i, j);
        CAPTURE(i);
        CHECK(std::abs(row - T::kC.at(i)) < 1e-13);
    }
    for (int q = 0; q < 8; ++q) {
        double sum = 0.0;
        for (std::size_t i = 0; i < T::kStages; ++i) sum += T::kB.at(i) * std::pow(T::kC.at(i), q);
        CAPTURE(q);
        CHECK(std::abs(sum - (1.0 / (q + 1))) < 1e-14);
    }
}

TEST_CASE("DOP853: a tumbling brick converges at eighth order", "[RigidBody][dop853]")
{
    const auto ip = body(0.1, 0.3, 0.7);
    const auto s0 = start();
    const Eigen::Matrix3d I = Eigen::Vector3d(ip.Ixx, ip.Iyy, ip.Izz).asDiagonal();
    const auto error = [&](double h, int n) {
        const auto s = fly<Dop853Stepper<VF>>(ip, s0, h, n);
        return (s.g.R * I * s.nu_B.head<3>() - s0.g.R * I * s0.nu_B.head<3>()).norm();
    };
    const double coarse = error(1.0, 16);
    const double fine = error(0.5, 32);
    CAPTURE(coarse, fine);
    CHECK(fine < 1e-6);
    CHECK(std::log2(coarse / fine) > 7.0);
}

TEST_CASE("DOP853: eight hours in a low orbit end where Kepler's equation says", "[RigidBody][dop853]")
{
    using F = RigidBody::VectorField<FlightDynamics::CentralGravityPolicy>;
    const double T = 28800.0, h = 60.0;
    const double mu = FlightDynamics::CentralGravityPolicy{}.mu;
    const Eigen::Vector3d r0(-4292653.41, 955168.47, 5139356.57);
    const Eigen::Vector3d v0(109.649663, -7527.726490, 1484.521489);

    // Kepler's equation in the change of eccentric anomaly.
    const double r = r0.norm();
    const double a = 1.0 / ((2.0 / r) - (v0.squaredNorm() / mu));
    const double n = std::sqrt(mu / (a * a * a));
    const double es = r0.dot(v0) / std::sqrt(mu * a), ec = 1.0 - (r / a);
    double E = n * T;
    for (int i = 0; i < 20; ++i)
        E -= (E - (ec * std::sin(E)) + (es * (1.0 - std::cos(E))) - (n * T)) / (1.0 - (ec * std::cos(E)) + (es * std::sin(E)));
    const double f = 1.0 - (a / r * (1.0 - std::cos(E))), g = T + ((std::sin(E) - E) / n);

    auto s = start();
    s.g.p = r0;
    s.g.R = Eigen::AngleAxisd(0.7, Eigen::Vector3d(1.0, -2.0, 0.5).normalized()).toRotationMatrix();
    s.nu_B << 0.0, -0.001, 0.0005, s.g.R.transpose() * v0;
    const auto end = fly<Dop853Stepper<F>>(body(0.4, 0.4, 0.4), s, h, static_cast<int>(T / h));
    CHECK((end.g.p - ((f * r0) + (g * v0))).norm() < 1e-3); // [m]
}

TEST_CASE("Vector field: speed alone makes no torque", "[RigidBody]")
{
    // v x m v is zero. Formed from m v it is not in floating point: 1e-5 N m at orbital speed.
    const VF field(body(0.1, 0.3, 0.7));
    Eigen::Matrix<double, 7, 1> x;
    x << 0.0, 0.0, 0.0, 5123.4, -3456.7, 4321.9, 1.0;
    const auto rate = field(0.0, Math::Lie::SE3<double>::Identity(), x);
    CHECK(rate.head<6>().norm() == 0.0);
}

TEST_CASE("Vector field: with a centre of mass off the origin the bias is that of the spatial inertia", "[RigidBody]")
{
    auto ip = body(0.1, 0.3, 0.7);
    ip.xbar_m = 0.2;
    ip.ybar_m = -0.1;
    ip.zbar_m = 0.3;
    const VF field(ip);
    Eigen::Matrix<double, 7, 1> x;
    x << 0.3, -0.4, 0.5, 3.0, -2.0, 1.0, 1.0;
    Spatial::Twist<double> nu;
    nu.v = x.head<6>();
    const Eigen::Matrix<double, 6, 1> expected =
        -field.M_inv * Spatial::ad_star_times(nu, Eigen::Matrix<double, 6, 1>(field.M * nu.v));
    CHECK((field(0.0, Math::Lie::SE3<double>::Identity(), x).head<6>() - expected).norm() < 1e-13);
}

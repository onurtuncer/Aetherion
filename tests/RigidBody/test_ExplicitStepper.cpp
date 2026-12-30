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
#include <Aetherion/ODE/RKMK/Integrators/ExplicitRK4_RKMK_ProductSE3.h>
#include <Aetherion/RigidBody/SixDofStepper.h>

#include <Eigen/Geometry>

#include <cmath>

using namespace Aetherion;

namespace {

    using VF = RigidBody::VectorField<FlightDynamics::ZeroGravityPolicy>;
    using RK4 = ODE::RKMK::Integrators::ExplicitRK4_RKMK_ProductSE3<RigidBody::KinematicsXiField, VF, 7>;
    using Stepper = RigidBody::SixDoFStepper<VF, 7, RK4>;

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

// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// Flies one second with the explicit integrator from an AD-free installation
// (ADR-0007) and prints the result bit for bit, so that it can be compared with
// the same program built against an installation with AD.

#include <cstdio>

#include <Aetherion/Aerodynamics/AerodynamicForces.h>
#include <Aetherion/Environment/Atmosphere.h>
#include <Aetherion/FlightDynamics/Policies/GravityPolicies.h>
#include <Aetherion/ODE/RKMK/Integrators/ExplicitRK4_RKMK_ProductSE3.h>
#include <Aetherion/RigidBody/SixDofStepper.h>

int main()
{
    using namespace Aetherion;
    using VF = RigidBody::VectorField<FlightDynamics::J2GravityPolicy>;
    using RK4 = ODE::RKMK::Integrators::ExplicitRK4_RKMK_ProductSE3<RigidBody::KinematicsXiField, VF, 7>;
    using Stepper = RigidBody::SixDoFStepper<VF, 7, RK4>;

    RigidBody::InertialParameters ip{};
    ip.mass_kg = 10.0;
    ip.Ixx = 0.1;
    ip.Iyy = 0.3;
    ip.Izz = 0.7;
    RigidBody::StateD s{};
    s.g.p << 6.5e6, 1.0e5, 2.0e5;
    s.nu_B << 0.3, 0.2, 0.5, 100.0, 7000.0, -50.0;
    s.m = ip.mass_kg;

    const Stepper stepper(ip);
    for (int k = 0; k < 100; ++k) s = Stepper::unpack(stepper.step(0.01 * k, s, 0.01));

    const auto air = Environment::US1976Atmosphere(11'500.0);
    const auto f = Aerodynamics::AerodynamicForceBodyFromCxyz<double>({ 200.0, 5.0, 20.0 }, air.rho, 27.0, -0.03, 0.01, -0.4);
    for (int i = 0; i < 3; ++i) std::printf("%a %a %a\n", s.g.p[i], s.nu_B[i], f[static_cast<std::size_t>(i)]);
    for (int i = 0; i < 9; ++i) std::printf("%a\n", s.g.R(i / 3, i % 3));
    return 0;
}

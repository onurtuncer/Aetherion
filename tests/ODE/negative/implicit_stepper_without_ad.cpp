// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// Must not compile in a build with AETHERION_WITH_AD=OFF (ADR-0007): the
// default integrator is implicit, and the message has to name the option.

#include <Aetherion/FlightDynamics/Policies/GravityPolicies.h>
#include <Aetherion/RigidBody/SixDofStepper.h>

namespace RB = Aetherion::RigidBody;

int main()
{
    RB::SixDoFStepper<RB::VectorField<Aetherion::FlightDynamics::ZeroGravityPolicy>> stepper(RB::InertialParameters{});
    return static_cast<int>(sizeof(stepper) > 0);
}

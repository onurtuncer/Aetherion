// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#pragma once

#include <Aetherion/Environment/WGS84.h>
#include <Aetherion/Examples/DraglessSphere/DraglessSphereTypes.h>
#include <Aetherion/Simulation/ISimulator.h>
#include <Aetherion/FlightDynamics/Observation/MakeSnapshot1.h>
#include <Aetherion/FlightDynamics/Observation/Snapshot1.h>
#include <Aetherion/RigidBody/InertialParameters.h>
#include <Aetherion/ODE/RKMK/Core/NewtonOptions.h>

namespace Aetherion::Examples::DraglessSphere {

    // -------------------------------------------------------------------------
    // DraglessSphereSimulator
    //
    // Concrete simulator for NASA TM-2015-218675 Atmospheric Scenario 1.
    // Inherits ISimulator<DraglessSphereVF, Simulation::Snapshot1>:
    //   - VectorField  = DraglessSphereVF  (J2 gravity, no aero, constant mass)
    //   - SnapshotType = Simulation::Snapshot1
    //
    // The Earth Rotation Angle is propagated linearly:
    //   theta(t) = theta_0 + omega_E * t
    //
    // The gravity policy instance is forwarded from the vector field to
    // MakeSnapshot1 so that localGravity_m_s2 is always computed with the
    // same model and constants as the integrator.
    // -------------------------------------------------------------------------
    class DraglessSphereSimulator
        : public Simulation::ISimulator<DraglessSphereVF, Simulation::Snapshot1>
    {
    public:
        static constexpr double kOmegaEarth_rad_s = Aetherion::Environment::WGS84::kRotationRate_rad_s;

        explicit DraglessSphereSimulator(
            const RigidBody::InertialParameters& ip,
            RigidBody::StateD initialState,
            double theta0_rad = 0.0,
            ODE::RKMK::Core::NewtonOptions opt = {})
            : ISimulator<DraglessSphereVF, Simulation::Snapshot1>(
                  ip, std::move(initialState), std::move(opt))
            , m_Theta0(theta0_rad)
        {
        }

        [[nodiscard]]
        Simulation::Snapshot1 snapshot() const noexcept override
        {
            return Simulation::MakeSnapshot1(
                time(),
                state(),
                currentTheta(),
                vectorField().gravity); // forward the policy the integrator uses
        }

        [[nodiscard]]
        double currentTheta() const noexcept
        {
            return m_Theta0 + kOmegaEarth_rad_s * time();
        }

    protected:
        void validate() const override {}

    private:
        double m_Theta0;
    };

} // namespace Aetherion::Examples::DraglessSphere

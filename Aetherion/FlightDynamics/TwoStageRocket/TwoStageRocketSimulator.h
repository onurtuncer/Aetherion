// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// TwoStageRocketSimulator.h
//
// Six-DoF open-loop simulator for the NASA TM-2015-218675 Atmospheric
// Scenario 17 two-stage rocket.
//
// Architecture
// ────────────
// This simulator intentionally does NOT inherit ISimulator.  ISimulator stores
// m_State as private, making it impossible to apply the discontinuous mass drop
// (Δm = 35 000 kg) that occurs when Stage 1 separates.  Owning the StateD
// directly removes this restriction.
//
// VectorField type
// ────────────────
//   TwoStageRocketVF = VectorField<
//       J2GravityPolicy,     – J₂ gravity at the CG; VectorField moves it to the MRC
//       RocketAeroPolicy,    – DAVE-ML CL/CD/CY/Cm/Cn with wind-to-body transform
//       AxialThrustPolicy,   – body +x thrust (bodyThrustForce_X from DML)
//       LinearBurnPolicy     – variable mdot updated each step (ZOH)
//   >
//
// Per-step loop (ZOH)
// ───────────────────
//   0. split the step at S1 burnout / S2 ignition / S2 burnout (located exactly)
//   1. query RocketStageModel.propulsion()        → update thrust_N, mdot_kgs in VF
//   2. query RocketStageModel.inertialParameters() at the mid-step fuel state
//                                                  → rebuild M / M_inv (and DXCG) in VF
//   3. integrate one sub-step with SixDoFStepper
//   4. advance RocketStageModel fuel state
//   5. on staging event: subtract kStg1DryMass_kg from m_state.m, rebuild M
//
// Integrator template parameter
// ──────────────────────────────
// The flight is not stiff, so the default is the explicit method of order 8,
// ExplicitDop853_RKMK_ProductSE3: the end of the implicit one to 1 mm in 1/47 of
// the time. Any integrator that satisfies IntegratorFor<> can take its place.
// ------------------------------------------------------------------------------

#pragma once

#include <Aetherion/FlightDynamics/TwoStageRocket/RocketStageModel.h>
#include <Aetherion/FlightDynamics/TwoStageRocket/RocketAeroPolicy.h>

#include <Aetherion/RigidBody/SixDofStepper.h>
#include <Aetherion/RigidBody/State.h>
#include <Aetherion/RigidBody/VectorField.h>
#include <Aetherion/RigidBody/InertialParameters.h>
#include <Aetherion/FlightDynamics/Policies/GravityPolicies.h>
#include <Aetherion/FlightDynamics/Policies/AeroPolicies.h>
#include <Aetherion/FlightDynamics/Policies/PropulsionPolicies.h>
#include <Aetherion/FlightDynamics/Policies/MassPolicies.h>
#include <Aetherion/FlightDynamics/Observation/Snapshot2.h>
#include <Aetherion/FlightDynamics/Observation/MakeSnapshot2.h>
#include <Aetherion/FlightDynamics/Observation/BodySpecificForce.h>
#include <Aetherion/Serialization/DAVEML/DAVEMLModel.h>
#include <Aetherion/Environment/GroundToSpaceAtmosphere.h>
#include <Aetherion/Environment/WGS84.h>
#include <Aetherion/ODE/RKMK/Concepts.h>
#include <Aetherion/ODE/RKMK/Integrators/ExplicitDop853_RKMK_ProductSE3.h>

#include <algorithm>
#include <chrono>
#include <memory>
#include <utility>

namespace Aetherion::Examples::TwoStageRocket {

    // ── Concrete VectorField for this simulator ───────────────────────────────────
    //
    // Defined at namespace scope so it can be referenced in the default template
    // argument for IntegratorPolicy below.
    using TwoStageRocketVF = RigidBody::VectorField<
        FlightDynamics::J2GravityPolicy,
        RocketAeroPolicy,
        FlightDynamics::AxialThrustPolicy,
        FlightDynamics::LinearBurnPolicy>;

    // ── TwoStageRocketSimulator<IntegratorPolicy> ─────────────────────────────────

    template <int EuclidDim = RigidBody::RigidBody6DoFEuclidDim,
        class IntegratorPolicy =
            ODE::RKMK::Integrators::ExplicitDop853_RKMK_ProductSE3<
                RigidBody::KinematicsXiField,
                TwoStageRocketVF,
                EuclidDim>>
        requires ODE::RKMK::IntegratorFor<IntegratorPolicy,
            RigidBody::KinematicsXiField,
            TwoStageRocketVF,
            EuclidDim>
    class TwoStageRocketSimulator
    {
    public:
        // ── Type aliases ──────────────────────────────────────────────────────────
        using VF = TwoStageRocketVF;
        using Integrator = IntegratorPolicy;
        using Stepper = RigidBody::SixDoFStepper<VF, EuclidDim, Integrator>;
        using StepResult = typename Stepper::StepResult;

        // ── Step observation ──────────────────────────────────────────────────────
        struct StepObservation
        {
            bool converged = true;
            double residual_norm = 0.0;
            double error_over_limit = 0.0; ///< Largest of its sub-steps; above 1 the step is poor (ADR-0024).
        };

        // ── Atmosphere ────────────────────────────────────────────────────────────

        /// @brief The air of a simulator that is not given another: from the ground to space (ADR-0022), at the
        ///        average solar activity and the epoch of NASA's orbital check cases.
        ///
        /// Scenario 17 has no date. Below 90 km, where the air matters, there is none in it.
        [[nodiscard]] static std::shared_ptr<const Environment::GroundToSpaceAtmosphere> defaultAtmosphere()
        {
            using namespace std::chrono;
            return std::make_shared<const Environment::GroundToSpaceAtmosphere>(Environment::MarshallThermosphere(
                { .f107 = 128.8, .f107Mean = 128.8, .ap = 15.7 }, sys_days{ year{ 2007 } / 11 / 20 }));
        }

        /// @brief Another air before stepping; nullptr for US1976Atmosphere alone.
        void setAtmosphere(std::shared_ptr<const Environment::GroundToSpaceAtmosphere> air) noexcept
        {
            aero().setSpaceAtmosphere(std::move(air), m_theta0);
        }

        // ── Construction ──────────────────────────────────────────────────────────

        /// @brief Construct the simulator.
        ///
        /// @param ip         Initial inertial parameters (liftoff mass / inertia).
        /// @param x0         Initial 6-DoF state (ECI position, attitude, body rates, mass).
        /// @param theta0     Earth Rotation Angle at t=0 [rad].
        /// @param inertiaDml Parsed @c twostage_inertia.dml engine.
        /// @param propDml    Parsed @c twostage_prop.dml engine.
        /// @param aeroDml            Parsed @c twostage_aero.dml engine.
        /// @param stg2IgnitionTime_s Absolute sim time at which S2 may ignite [s].
        ///                           Pass (endTime − S2_burn_duration) to match the
        ///                           NASA TM reference coast-then-fire sequencing.
        explicit TwoStageRocketSimulator(
            const RigidBody::InertialParameters& ip,
            RigidBody::StateD x0,
            double theta0,
            std::shared_ptr<Serialization::DAVEMLModel> inertiaDml,
            std::shared_ptr<Serialization::DAVEMLModel> propDml,
            const std::shared_ptr<const Serialization::DAVEMLModel>& aeroDml,
            double stg2IgnitionTime_s = 0.0)
            : m_stepper(VF{ ip, FlightDynamics::J2GravityPolicy{}, RocketAeroPolicy{ aeroDml } })
            , m_state(std::move(x0))
            , m_theta0(theta0)
            , m_stageModel(std::move(inertiaDml), std::move(propDml))
        {
            m_stageModel.stg2IgnitionTime_s = stg2IgnitionTime_s;
            setAtmosphere(defaultAtmosphere());
            updateVectorField();
        }

        // ── Step ──────────────────────────────────────────────────────────────────

        /// @brief Advance the simulation by @p h seconds.
        ///
        /// Performs the ZOH pre-step update (inertia, thrust, mdot), integrates,
        /// advances the fuel tracker, and applies any staging event.
        StepObservation step(double h)
        {
            // Thrust and mdot jump at S1 burnout, S2 ignition and S2 burnout. Split the
            // step at each one so no integrated sub-step straddles a discontinuity:
            // burnout is not seen one step late, the last sub-step of a burn does not
            // carry full thrust past the end of the propellant, and S2 ignites at its
            // gate time rather than at the next step boundary.
            StepObservation obs{};
            double error = 0.0;
            double remaining = h;
            // The loop runs until the whole of h is consumed, however small the
            // remainder: the caller's own clock advances by what step() reports, so a
            // skipped sliver would leave it short of its end time and spin.
            while (remaining > 0.0) {
                const double toEvent = m_stageModel.timeToNextEvent(m_time);
                const double hs = std::max((toEvent < remaining) ? toEvent : remaining, 1.0e-12);
                obs = subStep(hs);
                error = std::max(error, obs.error_over_limit);
                obs.error_over_limit = error;
                if (!obs.converged)
                    return obs;
                remaining -= hs;
            }
            return obs;
        }

        // ── Snapshot ──────────────────────────────────────────────────────────────

        /// @brief Build a 31-column NASA-compatible snapshot of the current state.
        [[nodiscard]] Simulation::Snapshot2 snapshot2() const
        {
            constexpr double kOmegaE = Environment::WGS84::kRotationRate_rad_s;
            const double theta_gst = m_theta0 + m_time * kOmegaE;

            const auto& vf = m_stepper.vectorField();
            return Simulation::MakeSnapshot2(m_time, m_state, theta_gst,
                vf.gravity, vf.aero);
        }

        // ── Derived quantities ────────────────────────────────────────────────────

        /// @brief Propulsive force in body axes at the current state [N].
        ///
        /// Read from the AxialThrustPolicy instance the integrator holds, so the
        /// thrust axis comes from the vehicle model rather than from an assumption
        /// made by the caller.  The value is the zero-order-hold thrust applied over
        /// the step just taken; on a step in which staging occurred, @c step() has
        /// already refreshed it to the post-separation stage, pairing correctly with
        /// the post-separation @c state().m.
        [[nodiscard]] Eigen::Vector3d thrustBodyForce_N() const
        {
            return Simulation::PolicyBodyForce_N(m_time, m_state,
                m_stepper.vectorField().thrust);
        }

        // ── Accessors ─────────────────────────────────────────────────────────────
        [[nodiscard]] double time() const noexcept { return m_time; }
        [[nodiscard]] const RigidBody::StateD& state() const noexcept { return m_state; }
        [[nodiscard]] const RocketStageModel& stageModel() const noexcept { return m_stageModel; }

        /// @brief Mutable accessor — used by callers (e.g. an FMU wrapper) that need
        /// to mutate stage-model tuning (e.g. @c stg2IgnitionTime_s) or restore a
        /// previously-saved fuel/staging checkpoint.
        [[nodiscard]] RocketStageModel& stageModel() noexcept { return m_stageModel; }

        /// @brief The aero policy the integrator holds, for setting the steady wind
        /// and the atmosphere offsets (see RocketAeroPolicy) before stepping.
        [[nodiscard]] RocketAeroPolicy& aero() noexcept { return m_stepper.vectorField().aero; }
        [[nodiscard]] const RocketAeroPolicy& aero() const noexcept { return m_stepper.vectorField().aero; }

        /// @brief Directly overwrite the integration state and elapsed time.
        ///
        /// Used by an FMU wrapper's @c setFmuState to restore a checkpoint. Bypasses
        /// the normal @c step() ZOH sequence entirely -- callers are responsible for
        /// also restoring @c stageModel().fuelState() so that propulsion/inertia
        /// queries remain consistent with @p x.
        void setState(const RigidBody::StateD& x, double t) noexcept
        {
            m_state = x;
            m_time = t;
        }

    private:
        /// One integration sub-step of length @p h across which thrust and mdot are
        /// constant (step() guarantees it by splitting at the propulsion events).
        StepObservation subStep(double h)
        {
            updateVectorField(h);
            const double mdot_kgs = m_stageModel.propulsion(m_time).mdot_kgs;

            auto res = m_stepper.step(m_time, m_state, h);
            const double residual = ODE::RKMK::ResidualNorm(res);
            const double error = ODE::RKMK::ErrorOverLimit(res);

            if (!res.converged)
                return { false, residual, error };

            m_state = Stepper::unpack(res);
            m_time += h;

            const bool staged = m_stageModel.advance(h, mdot_kgs);

            if (staged) {
                m_state.m -= RocketStageModel::kStg1DryMass_kg;
                updateVectorField();
            }

            return { true, residual, error };
        }

        /// Thrust and mdot are those of the current firing phase. The spatial inertia
        /// is evaluated at the fuel state half-way through the sub-step of length @p h
        /// (midpoint rule, O(h^2)); with h = 0 it is the current state, which is what
        /// the constructor and a staging event need.
        void updateVectorField(double h = 0.0)
        {
            auto& vf = m_stepper.vectorField();

            const auto prop = m_stageModel.propulsion(m_time);
            vf.thrust.thrust_N = prop.thrust_N;
            vf.mass_model.mdot_kgs = -prop.mdot_kgs;

            rebuildSpatialInertia(m_stageModel.inertialParameters(
                m_stageModel.midStepFuel(h, prop.mdot_kgs)));
        }

        /// The DML inertia is about the centre of mass (AIAA S-119 standard
        /// variables) and DXCG is the centre of mass forward of the MRC, the body
        /// origin; VectorField shifts the tensor to the origin (parallel-axis term
        /// m DXCG^2 in Iyy and Izz), builds the m[c]x coupling, and moves the
        /// gravity wrench from the CG to the MRC (moment DXCG x F, once added by
        /// the example's own RocketGravityPolicy). Zero-order hold over the step;
        /// omega is kept through the rebuild (see "Known Modelling Differences" in
        /// doc/examples.rst for what that means and what the NASA sims do).
        void rebuildSpatialInertia(const RigidBody::InertialParameters& ip)
        {
            m_stepper.vectorField().setInertialParameters(ip);
        }

        Stepper m_stepper;
        RigidBody::StateD m_state;
        double m_time = 0.0;
        double m_theta0 = 0.0; ///< ERA at t=0 [rad].

        RocketStageModel m_stageModel;
    };

} // namespace Aetherion::Examples::TwoStageRocket

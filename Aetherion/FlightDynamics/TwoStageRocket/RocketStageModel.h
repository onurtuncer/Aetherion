// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// RocketStageModel.h
//
// Manages the multi-stage propulsion and variable-inertia state for the
// NASA TM-2015-218675 Scenario 17 two-stage rocket.
//
// This is the key abstraction that the framework was missing for multi-stage
// flight vehicles:
//
//   - Wraps the two DAVE-ML engines (twostage_prop.dml, twostage_inertia.dml).
//   - Tracks cumulative fuel consumed per stage (stg1FuelUsed_kg,
//     stg2FuelUsed_kg) and the binary staged flag.
//   - Provides propulsion() → {thrust_N, mdot_kgs} for the current firing phase.
//   - Provides inertialParameters() → RigidBody::InertialParameters for the
//     current fuel / staging state (XMASS, XIXX, XIYY, DXCG etc.).
//   - advance(dt, mdot) advances fuel state and detects the S1-burnout staging
//     event, returning true on the step in which staging occurs.
//
// The simulator calls this model once before each integration step (ZOH) to
// update the VectorField's spatial inertia matrix M / M_inv and the
// AxialThrustPolicy.thrust_N / LinearBurnPolicy.mdot_kgs members.  On a
// staging event the simulator additionally subtracts kStg1DryMass_kg from the
// ODE state mass and rebuilds M.
//
// DAVE-ML variable IDs used:
//   Prop inputs : stg1firing, stg2firing (nd, >0 = firing)
//   Prop outputs: thrust [N], mdot [kg/s]
//
//   Inertia inputs : stagedFlag (nd), stg1fuelUsed [kg], stg2fuelUsed [kg]
//   Inertia outputs: XMASS [kg], XIXX [kg·m²], XIYY [kg·m²], XIZZ [kg·m²],
//                    XIZX, XIXY, XIYZ [kg·m²] (all zero for this vehicle),
//                    DXCG [m, sign=+FWD] (CG forward of MRC → xbar_m = DXCG)
//
// Units: the rocket DML files use SI units throughout (m, kg, kgm2, N, kg/s).
// evaluateRaw() returns values without conversion, which is correct here.
// ------------------------------------------------------------------------------

#pragma once

#include <Aetherion/RigidBody/InertialParameters.h>
#include <Aetherion/Serialization/DAVEML/DAVEMLAeroModel.h>

#include <memory>
#include <string>

namespace Aetherion::Examples::TwoStageRocket {

    // ─────────────────────────────────────────────────────────────────────────────
    // RocketFuelState
    // ─────────────────────────────────────────────────────────────────────────────

    /// @brief Cumulative fuel-consumption and staging state for the two-stage rocket.
    struct RocketFuelState
    {
        double stg1FuelUsed_kg = 0.0; ///< Stage-1 propellant consumed so far [kg].
        double stg2FuelUsed_kg = 0.0; ///< Stage-2 propellant consumed so far [kg].
        bool staged = false;          ///< True once S1 dry stage has been jettisoned.
    };

    // ─────────────────────────────────────────────────────────────────────────────
    // RocketPropulsionResult
    // ─────────────────────────────────────────────────────────────────────────────

    /// @brief Instantaneous propulsion output for one integration step.
    struct RocketPropulsionResult
    {
        double thrust_N = 0.0; ///< Total axial thrust [N, body +x].
        double mdot_kgs = 0.0; ///< Propellant consumption rate [kg/s, positive = burn].
    };

    // ─────────────────────────────────────────────────────────────────────────────
    // RocketStageModel
    // ─────────────────────────────────────────────────────────────────────────────

    /// @brief Multi-stage rocket propulsion and inertia manager.
    ///
    /// Owns the DAVE-ML evaluation engines for @c twostage_prop.dml and
    /// @c twostage_inertia.dml, tracks the cumulative fuel state, and exposes
    /// the per-step propulsion result and inertial parameters that the simulator
    /// uses to update the VectorField between integration steps.
    ///
    /// **Staging event**: when @c advance() detects that S1 propellant is exhausted,
    /// it sets @c staged = true and returns @c true.  The caller (simulator) must
    /// then subtract @c kStg1DryMass_kg from the ODE state mass to model the
    /// stage-separation mass drop.
    class RocketStageModel
    {
    public:
        // ── Rocket constants (from twostage_inertia.dml) ──────────────────────────
        static constexpr double kStg1MaxFuel_kg = 180000.0; ///< S1 propellant capacity [kg].
        static constexpr double kStg2MaxFuel_kg = 80000.0;  ///< S2 propellant capacity [kg].
                                                            /// Dry mass of stage-1 hardware jettisoned at staging [kg].
                                                            /// Derived from stg1burnoutMass(134 000) − stg2igniteMass(99 000).
        static constexpr double kStg1DryMass_kg = 35000.0;

        // ── Construction ──────────────────────────────────────────────────────────

        /// @brief Construct from pre-loaded DAVE-ML engine instances.
        /// @param inertiaDml  Parsed @c twostage_inertia.dml engine.
        /// @param propDml     Parsed @c twostage_prop.dml engine.
        /// @throws std::invalid_argument if either is null.
        /// @throws Serialization::DAVEMLImportError if a file lacks a variable this
        ///         model exchanges with it, or declares it in other units.
        explicit RocketStageModel(
            std::shared_ptr<Serialization::DAVEMLAeroModel> inertiaDml,
            std::shared_ptr<Serialization::DAVEMLAeroModel> propDml);

        // ── S2 ignition gate ──────────────────────────────────────────────────────

        /// Absolute simulation time at which Stage 2 is allowed to ignite [s].
        /// Default 0 = ignite immediately after staging.
        /// Set to (endTime − S2_burn_duration) to match the NASA TM reference,
        /// where S2 fires late enough to burn exactly until the simulation end.
        double stg2IgnitionTime_s = 0.0;

        // ── Per-step queries ──────────────────────────────────────────────────────

        /// @brief Evaluate the propulsion DML at the current firing state.
        /// @param t_sim Current simulation time [s]; used to gate S2 ignition.
        /// @return Thrust [N] and propellant flow rate [kg/s] for this step.
        [[nodiscard]] RocketPropulsionResult propulsion(double t_sim) const;

        /// @brief Evaluate the inertia DML at the current fuel state.
        /// @return Mass properties as InertialParameters: XIXX..XIZZ are about the
        ///         centre of mass (AIAA S-119 standard variables), xbar_m = DXCG
        ///         [m, +FWD] is the centre of mass forward of the MRC (body origin).
        [[nodiscard]] RigidBody::InertialParameters inertialParameters() const;

        /// @brief Inertia DML evaluated at an arbitrary fuel state (not the current one).
        [[nodiscard]] RigidBody::InertialParameters inertialParameters(const RocketFuelState& fuel) const;

        /// @brief Fuel state half-way through a burning step of length @p dt_s.
        ///
        /// Evaluating the inertia here instead of at the start of the step turns the
        /// zero-order hold into a midpoint rule: the error in mass, inertia and CG
        /// offset over a step falls from O(dt) to O(dt^2).
        [[nodiscard]] RocketFuelState midStepFuel(double dt_s, double mdot_kgs) const noexcept;

        // ── Event location ────────────────────────────────────────────────────────

        /// @brief Time from @p t_sim to the next discontinuity of thrust or mdot [s].
        ///
        /// The events are S1 propellant exhaustion, S2 ignition and S2 propellant
        /// exhaustion, each located exactly because the burn rate is constant between
        /// events. Returns +infinity when none is pending. The simulator splits a step
        /// at this time, so thrust and mdot are constant over every integrated
        /// sub-step and burnout is not detected one step late.
        [[nodiscard]] double timeToNextEvent(double t_sim) const;

        // ── State advance ─────────────────────────────────────────────────────────

        /// @brief Advance the cumulative fuel state by one step.
        ///
        /// @param dt_s      Step duration [s].
        /// @param mdot_kgs  Propellant consumption rate for this step [kg/s, positive = burn].
        /// @return @c true if a staging event occurred during this advance (S1 exhausted).
        ///         The caller must apply the @c kStg1DryMass_kg mass drop to the ODE state.
        bool advance(double dt_s, double mdot_kgs);

        /// Propellant within this of a stage's capacity counts as exhausted [kg]. It
        /// absorbs the rounding in (capacity - used) / mdot * mdot.
        static constexpr double kFuelTol_kg = 1.0e-6;
        /// Events closer than this are treated as already happening [s].
        static constexpr double kEventTol_s = 1.0e-9;

        // ── Accessors ─────────────────────────────────────────────────────────────

        [[nodiscard]] const RocketFuelState& fuelState() const noexcept { return m_fuel; }

        /// @brief Mutable accessor — used by callers (e.g. an FMU wrapper) that need
        /// to restore a previously-saved fuel/staging checkpoint.
        [[nodiscard]] RocketFuelState& fuelState() noexcept { return m_fuel; }

    private:
        std::shared_ptr<Serialization::DAVEMLAeroModel> m_inertiaDml;
        std::shared_ptr<Serialization::DAVEMLAeroModel> m_propDml;
        Serialization::DAVEMLBinding m_inertiaBinding;
        Serialization::DAVEMLBinding m_propBinding;
        RocketFuelState m_fuel;
    };

} // namespace Aetherion::Examples::TwoStageRocket

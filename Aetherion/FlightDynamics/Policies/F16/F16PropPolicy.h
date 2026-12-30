// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// F16PropPolicy.h
//
// Propulsion wrench policy backed by the F-16 DAVE-ML propulsion model.
//
// At each call:
//   1. Derives atmosphere-relative TAS in the body frame, through the same
//      AirRelativeVelocity_B() the aero policy uses (Earth rotation, steady
//      wind and gust all subtracted).
//   2. Computes geometric altitude and Mach number; the speed of sound comes
//      from the US 1976 atmosphere with this policy's AtmosphereOffsets.
//   3. Queries DAVEMLPropModel::evaluate<S> at the stored throttle setting.
//   4. Returns a body-frame wrench with thrust forces (N) and moments (N·m).
//
// The throttle (pwr_pct [0–100]) is stored as a member and may be updated
// between integration steps by a controller.  The environment (wind, gust,
// atmosphere offsets) is set the same way and must match the aero policy's,
// or the engine and the airframe fly in different air: before 0.16.0 this
// policy formed Mach from the ground-relative velocity, which put a tailwind
// or a hot day out of trim by tens of pounds of thrust.
//
// The engine deck itself is indexed on geometric altitude and Mach for a
// standard day; the offsets change only the Mach it is looked up at.
//
// Satisfies PropulsionPolicy (alias of AeroPolicy) for S = double and
// S = CppAD::AD<double>.
// ------------------------------------------------------------------------------

#pragma once

#include <Aetherion/Serialization/DAVEML/DAVEMLPropModel.h>
#include <Aetherion/FlightDynamics/Policies/PolicyConcepts.h>
#include <Aetherion/FlightDynamics/Policies/AirRelative.h>
#include <Aetherion/Environment/Atmosphere.h>
#include <Aetherion/Environment/DrydenTurbulence.h>
#include <Aetherion/Environment/GeometricAltitude.h>
#include <Aetherion/Environment/WGS84.h>
#include <Aetherion/Environment/detail/MathWrappers.h>
#include <Aetherion/ODE/RKMK/Core/TapeCoordinates.h>
#include <Aetherion/Spatial/Wrench.h>
#include <Aetherion/Math/Lie/SE3.h>

#include <Eigen/Dense>
#include <memory>
#include <vector>

namespace Aetherion::FlightDynamics {

    /// @brief Propulsion policy for the F-16, driven by a DAVE-ML prop model.
    class F16PropPolicy
    {
    public:
        //TODO [Onur]: Move this constant to a more general unit conversion header.
        static constexpr double kFt_m = 0.3048;

        double pwr_pct{ 0.0 }; ///< Throttle [0–100 %]

        // ── Construction ──────────────────────────────────────────────────────────

        explicit F16PropPolicy(std::shared_ptr<const Serialization::DAVEMLPropModel> model,
            double throttle = 0.0)
            : m_model(std::move(model))
            , pwr_pct(throttle)
        {}

        // ── Environment (must match the aero policy's) ────────────────────────────

        void setWindECEF(const Eigen::Vector3d& v_wind_ecef) noexcept { m_windECEF = v_wind_ecef; }
        [[nodiscard]] const Eigen::Vector3d& windECEF() const noexcept { return m_windECEF; }

        void setGust(const Environment::GustState& g) noexcept { m_gust = g; }
        [[nodiscard]] const Environment::GustState& gust() const noexcept { return m_gust; }

        void setAtmosphereOffsets(const Environment::AtmosphereOffsets& o) noexcept { m_atm = o; }
        [[nodiscard]] const Environment::AtmosphereOffsets& atmosphereOffsets() const noexcept { return m_atm; }

        // ── PropulsionPolicy interface ────────────────────────────────────────────

        template <class S>
        Spatial::Wrench<S>
        operator()(const Math::Lie::SE3<S>& g,
            const Eigen::Matrix<S, 6, 1>& nu_B,
            S /*mass*/, S t) const
        {
            using Environment::detail::SquareRoot;

            // ── Atmosphere-relative TAS ───────────────────────────────────────────
            const Eigen::Matrix<S, 3, 1> v_rel = AirRelativeVelocity_B(g, nu_B, t, m_windECEF, m_gust);
            const S vt_mps = SquareRoot(v_rel.squaredNorm() + S(1.0e-30));

            // ── Geometric altitude (ft) and Mach ─────────────────────────────────
            const S alt_m = Environment::GeometricAltitude_m(g.p);
            const S alt_ft = alt_m / S(kFt_m);
            const S a_mps = Environment::US1976Atmosphere(alt_m, m_atm).a;
            const S mach = vt_mps / a_mps;

            // ── Evaluate propulsion model ─────────────────────────────────────────
            Serialization::DAVEMLPropModel::Inputs<S> in{};
            in.pwr_pct = ODE::RKMK::Core::TapeParameter<S>(pwr_pct);
            in.alt_ft = alt_ft;
            in.mach = mach;
            const auto out = m_model->evaluate<S>(in);

            // ── Build wrench [Mx, My, Mz, Fx, Fy, Fz] (N, N·m) ──────────────────
            // TEM = 0 in the DAVE-ML propulsion file (simplified Stevens & Lewis model).
            Spatial::Wrench<S> wrench{};
            wrench.f.setZero();
            wrench.f(0) = out.mx_Nm; // rolling  moment [N·m]
            wrench.f(1) = out.my_Nm; // pitching moment [N·m]
            wrench.f(2) = out.mz_Nm; // yawing   moment [N·m]
            wrench.f(3) = out.fx_N;  // body X thrust   [N]
            wrench.f(4) = out.fy_N;  // body Y thrust   [N]
            wrench.f(5) = out.fz_N;  // body Z thrust   [N]
            return wrench;
        }

        // ── Tape parameters (ODE/RKMK/Core/TapeParameters.h) ──────────────────────

        /// @brief What changes between integration steps: the throttle and the
        /// linear gust (the propulsion model has no use for the angular one).
        template <class Visitor>
        // Invoke the same visitor as an lvalue throughout the traversal.
        // NOLINTNEXTLINE(cppcoreguidelines-missing-std-forward)
        void forEachTapeParameter(Visitor&& visit) const
        {
            visit(pwr_pct);
            visit(m_gust.u_mps);
            visit(m_gust.v_mps);
            visit(m_gust.w_mps);
        }

        /// @brief Names of the above, in the same order. Throttle is a fraction.
        [[nodiscard]] static std::vector<ODE::RKMK::Core::TapeCoordinate> tapeCoordinates()
        {
            return { { "throttle", "1", "", { 0 }, 100.0 }, { "gust_u", "m/s", "body", { 1 } },
                { "gust_v", "m/s", "body", { 2 } }, { "gust_w", "m/s", "body", { 3 } } };
        }

        /// @brief True when @p other puts the same constants on a tape: the
        /// same model object, steady wind and atmosphere offsets, bit for bit.
        /// The angular gust is neither: the propulsion model never reads it.
        [[nodiscard]] bool tapeConstantsIdentical(const F16PropPolicy& other) const noexcept
        {
            using ODE::RKMK::Core::BitIdentical;
            return m_model == other.m_model && BitIdentical(m_windECEF, other.m_windECEF) && BitIdentical(m_atm.deltaT_K, other.m_atm.deltaT_K) && BitIdentical(m_atm.deltaP_sl_Pa, other.m_atm.deltaP_sl_Pa);
        }

    private:
        std::shared_ptr<const Serialization::DAVEMLPropModel> m_model;
        Eigen::Vector3d m_windECEF{ Eigen::Vector3d::Zero() }; ///< Steady wind, ECEF [m/s]
        Environment::GustState m_gust{};                       ///< Gust, body axes
        Environment::AtmosphereOffsets m_atm{};                ///< ISA + dT, dP_sl
    };

    static_assert(PropulsionPolicy<F16PropPolicy>);

} // namespace Aetherion::FlightDynamics

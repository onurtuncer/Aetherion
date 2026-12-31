// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// DAVEMLAeroModel.h -- the F-16 aerodynamic model (F16_aero.dml) on the engine
// in DAVEMLModel.h: names, units and reference geometry of that file.
// ------------------------------------------------------------------------------

#pragma once

#include <Aetherion/Serialization/DAVEML/DAVEMLModel.h>

#include <string>

namespace Aetherion::Serialization {

    /// @brief A DAVE-ML file with the ports of an F-16 aerodynamic model.
    ///
    /// Any file can be loaded; one without those ports fails when evaluate() is
    /// used, or earlier through bindAero().
    class DAVEMLAeroModel : public DAVEMLModel
    {
    public:
        // ── Input / output structs ────────────────────────────────────────────────

        /// @brief Aerodynamic inputs in the units expected by the DAVE-ML file.
        template <class S>
        struct Inputs
        {
            S vt_fps{};    ///< True airspeed [ft/s]
            S alpha_deg{}; ///< Angle of attack [deg]
            S beta_deg{};  ///< Sideslip angle [deg]
            S p_rps{};     ///< Roll  rate [rad/s]
            S q_rps{};     ///< Pitch rate [rad/s]
            S r_rps{};     ///< Yaw   rate [rad/s]
            S el_deg{};    ///< Elevator deflection [deg]
            S ail_deg{};   ///< Aileron  deflection [deg]
            S rdr_deg{};   ///< Rudder   deflection [deg]
        };

        /// @brief Non-dimensional aerodynamic coefficients.
        template <class S>
        struct Outputs
        {
            S cx{}; ///< Body-axis X-force coefficient (+ fwd)
            S cy{}; ///< Body-axis Y-force coefficient (+ right)
            S cz{}; ///< Body-axis Z-force coefficient (+ down)
            S cl{}; ///< Rolling-moment  coefficient  (+ RWD)
            S cm{}; ///< Pitching-moment coefficient  (+ ANU)
            S cn{}; ///< Yawing-moment   coefficient  (+ ANR)
        };

        // ── Construction ──────────────────────────────────────────────────────────

        /// @brief See DAVEMLModel.
        explicit DAVEMLAeroModel(const std::string& path, DAVEMLImportMode mode = DAVEMLImportMode::Strict);

        /// @brief Bind the ports of evaluate(): the nine F-16 inputs, the six
        ///        coefficients and the reference geometry. Adapters built on
        ///        evaluate() call this so that an unfit file fails when they are
        ///        constructed; evaluate() itself fails in the same way.
        [[nodiscard]] DAVEMLBinding bindAero() const;

        // ── Reference geometry (read from file) ───────────────────────────────────
        [[nodiscard]] double srefFt2() const noexcept { return m_srefFt2; } ///< Reference wing area [ft²]
        [[nodiscard]] double cbarFt() const noexcept { return m_cbarFt; }   ///< Mean aerodynamic chord [ft]
        [[nodiscard]] double bspanFt() const noexcept { return m_bspanFt; } ///< Wing span [ft]

        // ── Evaluation ────────────────────────────────────────────────────────────

        /// @brief The coefficients at one operating point, S = double or
        ///        CppAD::AD\<double\>.
        template <class S>
        Outputs<S> evaluate(const Inputs<S>& in) const;

        /// @brief The same with the caller's working memory.
        template <class S>
        Outputs<S> evaluate(const Inputs<S>& in, DAVEMLWorkspace<S>& workspace) const;

    private:
        double m_srefFt2{ 300.0 }; ///< Reference wing area [ft²]
        double m_cbarFt{ 11.32 };  ///< Mean aerodynamic chord [ft]
        double m_bspanFt{ 30.0 };  ///< Wing span [ft]
        DAVEMLBinding m_aero;      ///< the ports of evaluate()
        std::string m_aeroUnfit;   ///< why evaluate() cannot be used; empty if it can
    };

} // namespace Aetherion::Serialization

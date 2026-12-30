// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// DAVEMLAeroModel.h
//
// DAVE-ML aerodynamic model evaluator for the F-16 aero file (F16_aero.dml).
//
// Supported DAVE-ML features (beyond DAVEMLReader):
//   - <breakpointDef>  — named breakpoint vectors.
//   - <function> / <griddedTableDef>  — 1-D and 2-D (and N-D) linear
//     interpolation tables.
//   - Extended MathML  — <abs>, <piecewise>/<piece>/<otherwise>,
//     comparison ops <lt>, <gt>, <leq>, <geq>, <eq>.
//   - Evaluation in dependency order, ties in the order of declaration.
//   - The file is lowered to indexed operations when it is loaded (ADR-0015):
//     evaluation reads no XML and looks up no name.
//   - independentVarRef min / max / extrapolate, and variableDef minValue /
//     maxValue on supplied inputs as well as computed variables. A table is
//     checked against its breakpoints when the file is loaded.
//
// CppAD note
// ──────────
// DAVEMLAeroModel::evaluate<S>() works with S = double and S = CppAD::AD<double>.
// Breakpoint-segment selection and piecewise conditions are comparisons on S.
// For AD they are evaluated on the current values and recorded on the tape,
// so a tape is exact in the region (segments, branches) it was recorded in and
// ADFun::compare_change_number() > 0 after Forward(0, x) says that x lies in
// another region: the holder of the tape must then re-record at x (the Newton
// evaluators in ODE/RKMK/Core/Newton.h do). Note that ADFun's change
// counting is off by default; call compare_change_count(1) on the tape.
// Interpolation weights are computed in S, so first derivatives are exact
// inside a segment. Min/max limits on variables, and the independentVarRef
// limits a table input is held to, use CondExpLt/CondExpGt and need no
// re-recording.
// ------------------------------------------------------------------------------

#pragma once

#include <Aetherion/Serialization/DAVEML/DAVEMLImport.h>

#include <memory>
#include <span>
#include <string>
#include <type_traits>
#include <vector>
#include <unordered_map>
#include <stdexcept>

namespace Aetherion::Serialization::DAVEMLDetail {
    class Plan;
}

namespace Aetherion::Serialization {

    /// @brief Parsed and evaluatable DAVE-ML aerodynamic model.
    ///
    /// Instantiate once from the .dml file, then call evaluate\<S\>() as many
    /// times as needed.  The templated evaluate() is the only runtime entry
    /// point; everything else is set up during construction.
    class DAVEMLAeroModel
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

        /// @brief Parse the DAVE-ML aero file and build the evaluation graph.
        /// @throws std::runtime_error  on XML parse failure or missing data.
        ///
        /// The file is validated against the import profile unless @p mode is
        /// Unchecked (ADR-0014). An input without an initialValue must then be
        /// supplied to every evaluation.
        /// @throws DAVEMLImportError  if the file is rejected, listing every violation.
        explicit DAVEMLAeroModel(const std::string& path, DAVEMLImportMode mode = DAVEMLImportMode::Strict);

        // ── Binding ───────────────────────────────────────────────────────────────

        /// @brief Check the variables an adapter exchanges with this file, once,
        ///        when the adapter is built.
        ///
        /// @p inputs are what the adapter supplies, @p outputs what it reads.
        /// Reported are: a required port the file does not declare, a port whose
        /// units in the file differ from the adapter's, and an input the file
        /// needs that the adapter does not supply.
        /// @param adapter Name used in the message.
        /// @throws DAVEMLImportError in strict mode for any of them; in legacy
        ///         mode for a unit mismatch only, the rest being returned.
        [[nodiscard]] DAVEMLBinding bind(std::string_view adapter, std::span<const DAVEMLPort> inputs,
            std::span<const DAVEMLPort> outputs) const;

        /// @brief Bind the ports of evaluate(): the nine F-16 inputs, the six
        ///        coefficients and the reference geometry. Adapters built on
        ///        evaluate() call this so that an unfit file fails when they are
        ///        constructed; evaluate() itself fails in the same way.
        [[nodiscard]] DAVEMLBinding bindAero() const;

        /// @brief Findings of the import; empty in Unchecked mode.
        [[nodiscard]] const DAVEMLImportReport& importReport() const noexcept { return m_report; }

        // ── Reference geometry (read from file) ───────────────────────────────────
        [[nodiscard]] double srefFt2() const noexcept { return m_srefFt2; } ///< Reference wing area [ft²]
        [[nodiscard]] double cbarFt() const noexcept { return m_cbarFt; }   ///< Mean aerodynamic chord [ft]
        [[nodiscard]] double bspanFt() const noexcept { return m_bspanFt; } ///< Wing span [ft]

        // ── Evaluation ────────────────────────────────────────────────────────────

        /// @brief Evaluate the aerodynamic model at a given operating point.
        ///
        /// Works with S = double or S = CppAD::AD\<double\>.
        /// @param in  Operating-point inputs (see @c Inputs\<S\>).
        /// @return    Six non-dimensional force and moment coefficients.
        template <class S>
        Outputs<S> evaluate(const Inputs<S>& in) const;

        /// @brief Evaluation by position, for an adapter with ports of its own.
        ///
        /// @p inputs and @p outputs are in the order the ports were given to
        /// bind(). A supplied input the file does not declare has no effect; an
        /// output it does not declare is zero (optional, legacy and unchecked).
        /// @throws std::invalid_argument if @p binding was made with another model
        ///         (a copy of this one is the same model) or a size does not fit.
        template <class S>
        void evaluateBound(const DAVEMLBinding& binding, std::span<const std::type_identity_t<S>> inputs,
            std::span<std::type_identity_t<S>> outputs) const;

        /// @brief Generic evaluation: caller supplies any varID→value map;
        ///        returns the full computed variable map including all outputs.
        ///        For checks and tools; an adapter uses evaluateBound().
        template <class S>
        std::unordered_map<std::string, S>
        evaluateRaw(std::unordered_map<std::string, S> vars) const;

        /// @brief Value of one MathML element, given as text, for the values in
        ///        @p vars. For checks; evaluate() reads no text.
        template <class S>
        S evalMathMLStr(const std::string& xml,
            const std::unordered_map<std::string, S>& vars) const;

    private:
        double m_srefFt2{ 300.0 }; ///< Reference wing area [ft²]
        double m_cbarFt{ 11.32 };  ///< Mean aerodynamic chord [ft]
        double m_bspanFt{ 30.0 };  ///< Wing span [ft]

        /// A declared variable, in evaluation order.
        struct Variable
        {
            std::string varID;
            std::string units;
            bool hasValue{ false }; ///< From a table, a calculation or an initialValue.
        };
        std::vector<Variable> m_variables;
        DAVEMLImportMode m_mode;     ///< how missing values are treated
        DAVEMLImportReport m_report; ///< what the import found
        DAVEMLBinding m_aero;        ///< the ports of evaluate()
        std::string m_aeroUnfit;     ///< why evaluate() cannot be used; empty if it can

        /// The file as indexed operations. Never modified after construction, so
        /// copies of the model share it.
        std::shared_ptr<const DAVEMLDetail::Plan> m_plan;
    };

} // namespace Aetherion::Serialization

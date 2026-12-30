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
//   - Topological evaluation order (Kahn's algorithm over the dep. graph).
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

#include <limits>
#include <memory>
#include <span>
#include <string>
#include <vector>
#include <unordered_map>
#include <stdexcept>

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

        /// @brief Generic evaluation: caller supplies any varID→value map;
        ///        returns the full computed variable map including all outputs.
        ///        Used by PropModel and other specialisations.
        template <class S>
        std::unordered_map<std::string, S>
        evaluateRaw(std::unordered_map<std::string, S> vars) const;

        // ── Internal data (public for the .cpp template helpers) ─────────────────

        /// @brief Sorted breakpoint vector for one dimension.
        using BpVec = std::vector<double>;

        /// @brief Gridded look-up table (N-D, 1-D or 2-D for the F-16 model).
        struct GridTable
        {
            std::vector<std::string> inputVarIDs; ///< ordered independent var IDs
            std::vector<std::string> bpIDs;       ///< matching breakpoint-def IDs
            std::vector<double> data;             ///< row-major flattened data
            std::vector<std::size_t> dims;        ///< [n0, n1, ...] sizes per dim
                                                  /// Per dimension, the range the input is held to before the segment
                                                  /// search: independentVarRef min / max, and the breakpoint range on
                                                  /// each side where extrapolate does not allow going past it. Infinite
                                                  /// when unbounded. Fixed at load, so the clamp needs no re-recording.
            std::vector<double> lo;
            std::vector<double> hi;
        };

        /// @brief One evaluation step in the topologically sorted graph.
        struct EvalStep
        {
            std::string varID;
            std::string units;
            std::string mathmlXml; ///< non-empty when type == Calc or OutputCalc
            bool isTable{ false };
            bool isInput{ false };
            bool isConst{ false };
            double constVal{ 0.0 };
            /// Clamp from variableDef minValue / maxValue, applied to the computed
            /// value or, for an input, to the supplied one.
            bool hasMinMax{ false };
            double minVal{ -std::numeric_limits<double>::infinity() };
            double maxVal{ std::numeric_limits<double>::infinity() };
        };

        // ── Internal helpers ──────────────────────────────────────────────────────

        /// @brief N-D linear interpolation (AD-safe).
        template <class S>
        S interpolate(const GridTable& fn,
            const std::unordered_map<std::string, S>& vars) const;

        /// @brief Recursive MathML evaluator (extended: abs, piecewise, lt…).
        template <class S>
        S evalMathMLNode(const void* /* pugi::xml_node* */ xmlNode,
            const std::unordered_map<std::string, S>& vars) const;

        template <class S>
        S evalMathMLStr(const std::string& xml,
            const std::unordered_map<std::string, S>& vars) const;

    private:
        double m_srefFt2{ 300.0 }; ///< Reference wing area [ft²]
        double m_cbarFt{ 11.32 };  ///< Mean aerodynamic chord [ft]
        double m_bspanFt{ 30.0 };  ///< Wing span [ft]

        std::unordered_map<std::string, BpVec> m_bps;        ///< bpID → breakpoints
        std::unordered_map<std::string, GridTable> m_tables; ///< varID → table
        std::vector<EvalStep> m_steps;                       ///< topo-sorted graph
        DAVEMLImportMode m_mode;                             ///< how missing values are treated
        DAVEMLImportReport m_report;                         ///< what the import found
        std::vector<std::string> m_aeroZeroInputs;           ///< legacy fallbacks of evaluate()
        std::string m_aeroUnfit;                             ///< why evaluate() cannot be used; empty if it can

        /// Evaluate step @p k into @p vars.
        template <class S>
        void evaluateStep(std::size_t k, std::unordered_map<std::string, S>& vars) const;

        /// The MathML of every calculated step, parsed once when the file is
        /// loaded (one document per entry of @c m_steps, none where the step
        /// has no calculation). evaluate() walks these trees; it used to parse
        /// each step's @c mathmlXml again on every call. Never modified after
        /// construction, so copies of the model share it.
        struct ParsedMath;
        std::shared_ptr<const ParsedMath> m_math;
    };

} // namespace Aetherion::Serialization

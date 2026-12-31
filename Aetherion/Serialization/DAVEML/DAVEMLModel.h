// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// DAVEMLModel.h
//
// Evaluator for any DAVE-ML file of the supported profile (Aetherion::DAVEML,
// ADR-0015). It knows no vehicle: an adapter binds the ports it needs.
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
// DAVEMLModel::evaluate<S>() works with S = double and S = CppAD::AD<double>.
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

#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <type_traits>
#include <vector>
#include <unordered_map>
#include <stdexcept>

namespace Aetherion::Serialization::DAVEMLDetail {
    class Plan;
    template <class S>
    struct Workspace;
}

namespace Aetherion::Serialization {

    /// @brief Where a variable's value comes from.
    enum class DAVEMLVariableRole : std::uint8_t
    {
        Input,      ///< Supplied: it has <isInput/>, or nothing in the file gives it a value.
        Constant,   ///< Its initialValue.
        Calculated, ///< Its <calculation>.
        Table       ///< A <function>.
    };

    /// @brief One declared variable, as the file has it.
    struct DAVEMLVariable
    {
        std::string varID;
        std::string name;
        std::string units; ///< As written; values are exchanged in these.
        DAVEMLVariableRole role{ DAVEMLVariableRole::Input };
        std::optional<double> initialValue;
        double minValue{ -std::numeric_limits<double>::infinity() };
        double maxValue{ std::numeric_limits<double>::infinity() };
        bool hasValue{ false }; ///< False: it must be supplied to every evaluation.
        std::size_t line{ 0 };  ///< Of its definition in the file; 0 if not known.
    };

    /// @brief Working memory of an evaluation, for a caller that repeats it.
    ///
    /// Every evaluation resets it. With CppAD::AD<double> it holds values of the
    /// tape that was being recorded; the model never does.
    template <class S>
    class DAVEMLWorkspace final
    {
    public:
        DAVEMLWorkspace();
        ~DAVEMLWorkspace();
        DAVEMLWorkspace(DAVEMLWorkspace&&) noexcept;
        DAVEMLWorkspace& operator=(DAVEMLWorkspace&&) noexcept;
        DAVEMLWorkspace(const DAVEMLWorkspace&) = delete;
        DAVEMLWorkspace& operator=(const DAVEMLWorkspace&) = delete;

        [[nodiscard]] std::size_t bytes() const noexcept; ///< Memory it holds [bytes].

    private:
        friend class DAVEMLModel;
        std::unique_ptr<DAVEMLDetail::Workspace<S>> m_memory;
    };

    /// @brief A DAVE-ML file, checked and lowered to indexed operations.
    ///
    /// Read-only after construction: any number of threads can evaluate it.
    class DAVEMLModel
    {
    public:
        // ── Construction ──────────────────────────────────────────────────────────

        /// @brief Read, check and lower a DAVE-ML file.
        /// @throws std::runtime_error  on XML parse failure or missing data.
        ///
        /// The file is validated against the import profile unless @p mode is
        /// Unchecked (ADR-0014). An input without an initialValue must then be
        /// supplied to every evaluation.
        /// @throws DAVEMLImportError  if the file is rejected, listing every violation.
        explicit DAVEMLModel(const std::string& path, DAVEMLImportMode mode = DAVEMLImportMode::Strict);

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

        /// @brief Findings of the import; empty in Unchecked mode.
        [[nodiscard]] const DAVEMLImportReport& importReport() const noexcept { return m_report; }

        // ── What the file holds ──────────────────────────────────────────────────

        /// @brief Every declared variable, in the order of evaluation.
        [[nodiscard]] std::span<const DAVEMLVariable> variables() const noexcept { return m_variables; }

        /// @brief Memory the lowered file takes [bytes]. Copies of a model share it.
        [[nodiscard]] std::size_t planBytes() const;

        // ── Evaluation ────────────────────────────────────────────────────────────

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

        /// @brief The same with the caller's working memory, which it grows once
        ///        and then reuses. A workspace may go from one model to another,
        ///        but serves one evaluation at a time: give each thread its own.
        template <class S>
        void evaluateBound(const DAVEMLBinding& binding, std::span<const std::type_identity_t<S>> inputs,
            std::span<std::type_identity_t<S>> outputs, DAVEMLWorkspace<S>& workspace) const;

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
        template <class S>
        void run(const DAVEMLBinding& binding, std::span<const S> inputs, std::span<S> outputs,
            DAVEMLDetail::Workspace<S>& w) const;

        std::vector<DAVEMLVariable> m_variables;
        DAVEMLImportMode m_mode;     ///< how missing values are treated
        DAVEMLImportReport m_report; ///< what the import found

        /// The file as indexed operations. Never modified after construction, so
        /// copies of the model share it.
        std::shared_ptr<const DAVEMLDetail::Plan> m_plan;
    };

} // namespace Aetherion::Serialization

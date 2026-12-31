// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// DAVEMLReader.h
//
// Minimal DAVE-ML 2.0 reader for extracting <variableDef> initial values.
//
// Supported features (only what the F-16 model files require):
//   - <variableDef varID="..." units="..." initialValue="...">
//   - Calculated outputs: simple MathML arithmetic (<apply> with
//     <times/>, <minus/>, <plus/>, <divide/>, <cn>, <ci>).
//   - Unit conversion to SI for: slugft2, slug, ft, pct.
//     All other unit strings are passed through unchanged (value × 1.0).
//
// NOT supported (not needed for the F-16 inertia / basic aero files):
//   - Breakpoint / gridded table function lookup
//   - checkData / checkInputs / checkOutputs
//   - Signal routing or complex MathML beyond basic arithmetic
//
// CppAD note: this reader returns plain double values.  These are used
// as configuration constants passed into CppAD-aware policies —
// the inertia tensor and mass are never differentiated through.
// ------------------------------------------------------------------------------

#pragma once

#include <Aetherion/Serialization/DAVEML/DAVEMLImport.h>

#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>
#include <stdexcept>

namespace Aetherion::Serialization {

    /// @brief Lightweight DAVE-ML variableDef reader.
    ///
    /// Loads a DAVE-ML XML file and makes the declared variables available
    /// by their @c varID.  Calculated outputs (those with a @c \<calculation\>
    /// child) are evaluated lazily on first access using the current input
    /// values.  Input variables can be set with @c setInput().
    ///
    /// Unit conversions are applied by @c getValueSI(); they cover:
    /// the units listed in doc/daveml.rst; any other is an error.
    class DAVEMLReader
    {
    public:
        /// @brief Load and parse the given DAVE-ML file.
        ///
        /// Unless @p mode is Unchecked the file is validated (ADR-0014) and one
        /// with lookup tables is rejected, since this reader would skip them.
        /// @throws DAVEMLImportError  if the file is rejected.
        /// @throws std::runtime_error if a calculation is outside this reader's subset.
        explicit DAVEMLReader(const std::string& path, DAVEMLImportMode mode = DAVEMLImportMode::Strict);

        /// @brief Returns the current value in the units declared in the file.
        /// @throws std::out_of_range   if @p varID is not found.
        /// @throws std::runtime_error  if it has no value yet: an input without
        ///         an initialValue, or something calculated from one (strict mode).
        double getValue(const std::string& varID) const;

        /// @brief Returns the value converted to SI units.
        ///
        /// The known units are listed in doc/daveml.rst. SI and dimensionless
        /// units convert by 1, percent by 0.01, degrees to radians.
        /// @throws std::out_of_range   if @p varID is not found.
        /// @throws std::runtime_error  for a unit that is not known, in any mode:
        ///         it used to be returned unconverted.
        double getValueSI(const std::string& varID) const;

        /// @brief Returns the value converted to @p units.
        /// @throws std::runtime_error if the file's units have another dimension.
        double getValueIn(const std::string& varID, const std::string& units) const;

        /// @brief Override the value of an input variable and re-evaluate what is
        ///        calculated from it. The value is held to minValue / maxValue.
        /// @throws std::out_of_range if @p varID is not found; ignored in
        ///         Unchecked mode.
        void setInput(const std::string& varID, double value);

        /// @brief Returns @c true if the given @p varID exists in the file.
        bool hasVar(const std::string& varID) const;

        /// @brief Evaluate a simple MathML \<apply\> tree; returns the result.
        double evalMathML(const std::string& xml) const;

        /// @brief Values read as zero because the file gives none (legacy mode).
        [[nodiscard]] const std::vector<DAVEMLDiagnostic>& fallbacks() const noexcept { return m_fallbacks; }

    private:
        struct VarEntry
        {
            double value{ 0.0 };
            std::string units;
            bool isCalculated{ false };
            bool hasValue{ false };
            double minVal{ -std::numeric_limits<double>::infinity() };
            double maxVal{ std::numeric_limits<double>::infinity() };
            std::uint32_t slot{ 0 }; ///< in the plan of m_calculations
        };
        struct Calculations;

        /// Recomputes what is calculated, each after what it depends on.
        void recalculate();
        const VarEntry& entry(const std::string& varID) const;

        std::unordered_map<std::string, VarEntry> m_vars;
        /// Never modified after construction, so copies share it.
        std::shared_ptr<const Calculations> m_calculations;
        DAVEMLImportMode m_mode;
        std::vector<DAVEMLDiagnostic> m_fallbacks;
    };

} // namespace Aetherion::Serialization

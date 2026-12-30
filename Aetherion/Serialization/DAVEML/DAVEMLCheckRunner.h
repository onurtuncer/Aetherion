// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// DAVEMLCheckRunner.h
//
// Runs the check cases embedded in a DAVE-ML file (checkData/staticShot)
// against the evaluator, with the tolerances the file gives (ADR-0014).
// ------------------------------------------------------------------------------

#pragma once

#include <Aetherion/Config.h>
#include <Aetherion/Serialization/DAVEML/DAVEMLImport.h>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace Aetherion::Serialization {

    /// @brief Scalar path the check cases are evaluated on.
    enum class DAVEMLCheckScalar : std::uint8_t
    {
        Double,
#if AETHERION_HAS_AD
        CppADTape, ///< Record AD<double> with the inputs independent, then replay the tape.
#endif
    };

    /// @brief One compared value.
    struct DAVEMLCheckValue
    {
        std::string shot;
        std::string signal; ///< signalName, or varID for an internal value
        std::string varID;
        std::string units; ///< Units of expected, actual, tolerance and error
        double expected{ 0.0 };
        double actual{ 0.0 };
        std::optional<double> tolerance; ///< Absolute; empty for an internal value
        double error{ 0.0 };             ///< |actual - expected|
        bool passed{ false };            ///< Always false without a tolerance
    };

    /// @brief Outcome of all check cases of one file.
    struct DAVEMLCheckReport
    {
        std::string file;
        std::string profile;
        std::string fingerprint;
        std::size_t shots{ 0 };
        std::vector<DAVEMLCheckValue> outputs;   ///< Compared with a tolerance; these decide
        std::vector<DAVEMLCheckValue> internals; ///< No tolerance in the file; diagnostics only
        std::vector<DAVEMLDiagnostic> problems;  ///< Why a shot or signal could not be compared

        [[nodiscard]] std::size_t failedOutputs() const noexcept;
        [[nodiscard]] double maxInternalError() const noexcept;
        /// True if there is at least one shot, every signal was compared and
        /// every output is within its tolerance. A file without check cases is
        /// unverified, not passing.
        [[nodiscard]] bool verified() const noexcept;
        /// Counts, then every failure and problem.
        [[nodiscard]] std::string format() const;
    };

    /// @brief Import @p path strictly and run its embedded check cases.
    /// @throws DAVEMLImportError if the file is outside the profile.
    [[nodiscard]] DAVEMLCheckReport RunDAVEMLChecks(const std::string& path,
        DAVEMLCheckScalar scalar = DAVEMLCheckScalar::Double);

} // namespace Aetherion::Serialization

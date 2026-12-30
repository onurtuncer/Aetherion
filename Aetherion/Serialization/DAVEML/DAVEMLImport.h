// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// DAVEMLImport.h
//
// Strict import of DAVE-ML files (ADR-0014): what the evaluator supports is a
// versioned profile, and a file is checked against it before a model is built.
// ------------------------------------------------------------------------------

#pragma once

#include <cstdint>
#include <stdexcept>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace Aetherion::Serialization {

    /// @brief Version of the supported DAVE-ML subset (doc/daveml.rst, "Import
    ///        profile"). It is independent of the revision of any model file.
    inline constexpr std::string_view kDAVEMLProfileVersion = "1.0";

    /// @brief How a file is taken in.
    enum class DAVEMLImportMode : std::uint8_t
    {
        /// Validate against the profile and reject what it does not cover. Every
        /// input and output an adapter needs must be there. The default.
        Strict,
        /// Validate likewise, but let an adapter replace a missing input or
        /// output by zero. Each replacement is reported in DAVEMLBinding.
        /// It never admits an unsupported construct or a unit mismatch.
        Legacy,
        /// No validation; every missing value reads as zero, unreported. For
        /// tests of the evaluator on fragments, not for models.
        Unchecked
    };

    enum class DAVEMLSeverity : std::uint8_t
    {
        Error,
        Warning
    };

    /// @brief One finding about a file: where, what, and why.
    struct DAVEMLDiagnostic
    {
        DAVEMLSeverity severity{ DAVEMLSeverity::Error };
        std::string element;    ///< Element name, e.g. "independentVarRef"
        std::string identifier; ///< varID, bpID, gtID, function or shot name
        std::string value;      ///< Offending value; empty if there is none
        std::string reason;
    };

    /// @brief All findings about one file.
    struct DAVEMLImportReport
    {
        std::string file;
        std::string profile{ kDAVEMLProfileVersion };
        std::string fingerprint;   ///< FNV-1a of the file's bytes; identifies, does not authenticate
        std::string modelRevision; ///< fileHeader/fileVersion, as written in the file
        std::vector<DAVEMLDiagnostic> diagnostics;

        [[nodiscard]] bool ok() const noexcept; ///< True without an Error.
        [[nodiscard]] std::string format() const;
    };

    /// @brief Thrown by a strict import. what() lists every finding.
    class DAVEMLImportError : public std::runtime_error
    {
    public:
        explicit DAVEMLImportError(DAVEMLImportReport report);
        [[nodiscard]] const DAVEMLImportReport& report() const noexcept { return m_report; }

    private:
        DAVEMLImportReport m_report;
    };

    /// @brief One variable an adapter exchanges with a file, in fixed units.
    struct DAVEMLPort
    {
        std::string_view varID;
        std::string_view units;
        bool required{ true }; ///< false: the adapter documents what its absence means
    };

    /// @brief An adapter's ports resolved in one loaded model, and what was
    ///        replaced by zero (Legacy only). Made by DAVEMLAeroModel::bind().
    struct DAVEMLBinding
    {
        std::vector<std::string> zeroInputs;     ///< required by the file, not supplied by the adapter
        std::vector<DAVEMLDiagnostic> fallbacks; ///< one warning per replaced input or output

        /// Where the ports are in the model, in the order they were bound. Only
        /// DAVEMLAeroModel::evaluateBound() reads these.
        std::vector<std::uint32_t> inputSlots, outputSlots, zeroSlots;
        std::shared_ptr<const void> model; ///< the loaded file the slots belong to
    };

    /// @brief Check a file against the profile without building a model.
    ///
    /// Reports every violation it finds rather than the first. An unreadable or
    /// malformed file is reported in the same way; nothing is thrown for it.
    [[nodiscard]] DAVEMLImportReport ValidateDAVEML(const std::string& path);

} // namespace Aetherion::Serialization

// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// File: Aetherion/ODE/RKMK/Core/TapeCoordinates.h
//
// Names for the tape parameters of a field (TapeParameters.h), so that a
// caller can ask for the derivative of a step with respect to one of them
// (ADR-0011). A field that offers them has a member
//
//   std::vector<TapeCoordinate> tapeCoordinates() const;
//
// whose slots count the doubles visited by forEachTapeParameter(), from zero.
// ------------------------------------------------------------------------------
#pragma once

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

namespace Aetherion::ODE::RKMK::Core {

    /// @brief One scalar a step can be differentiated with respect to.
    struct TapeCoordinate
    {
        std::string name;
        std::string unit;  ///< SI unit of the coordinate, "1" if dimensionless
        std::string frame; ///< Frame its components refer to; empty for a scalar
        /// Positions in the order of forEachTapeParameter(). More than one when
        /// the field stores the same quantity in several places.
        std::vector<std::size_t> slots;
        /// Stored value per SI unit, e.g. 180/pi for an angle kept in degrees.
        double storedPerSI{ 1.0 };
    };

    /// @brief Append @p more, whose slots start at @p offset, to @p all. A
    ///        coordinate already there under the same name gains the slots.
    inline void AppendTapeCoordinates(
        std::vector<TapeCoordinate>& all, const std::vector<TapeCoordinate>& more, std::size_t offset)
    {
        for (TapeCoordinate c : more) {
            for (auto& s : c.slots) s += offset;
            bool merged = false;
            for (auto& have : all) {
                if (have.name != c.name) continue;
                have.slots.insert(have.slots.end(), c.slots.begin(), c.slots.end());
                merged = true;
            }
            if (!merged) all.push_back(std::move(c));
        }
    }

} // namespace Aetherion::ODE::RKMK::Core

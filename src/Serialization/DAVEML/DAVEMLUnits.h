// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// DAVEMLUnits.h -- private table of the unit strings that can be converted.
// ------------------------------------------------------------------------------

#pragma once

#include <algorithm>
#include <array>
#include <optional>
#include <string_view>

namespace Aetherion::Serialization::DAVEMLDetail {

    /// Exponents of mass, length, time and plane angle, and the factor to SI.
    /// Angle is kept apart from "dimensionless" so that deg never passes for nd.
    struct Unit
    {
        std::string_view name;
        std::array<int, 4> dimension;
        double toSI;
    };

    inline constexpr double kRadPerDeg = 0.017453292519943295;

    inline constexpr std::array kUnits{
        Unit{ "nd", { 0, 0, 0, 0 }, 1.0 },
        Unit{ "frac", { 0, 0, 0, 0 }, 1.0 },
        Unit{ "pct", { 0, 0, 0, 0 }, 0.01 },
        Unit{ "rad", { 0, 0, 0, 1 }, 1.0 },
        Unit{ "deg", { 0, 0, 0, 1 }, kRadPerDeg },
        Unit{ "rad_s", { 0, 0, -1, 1 }, 1.0 },
        Unit{ "deg_s", { 0, 0, -1, 1 }, kRadPerDeg },
        Unit{ "sec", { 0, 0, 1, 0 }, 1.0 },
        Unit{ "kg_s", { 1, 0, -1, 0 }, 1.0 },
        Unit{ "m", { 0, 1, 0, 0 }, 1.0 },
        Unit{ "ft", { 0, 1, 0, 0 }, 0.3048 },
        Unit{ "m2", { 0, 2, 0, 0 }, 1.0 },
        Unit{ "ft2", { 0, 2, 0, 0 }, 0.3048 * 0.3048 },
        Unit{ "m_s", { 0, 1, -1, 0 }, 1.0 },
        Unit{ "ft_s", { 0, 1, -1, 0 }, 0.3048 },
        Unit{ "nmi_h", { 0, 1, -1, 0 }, 1852.0 / 3600.0 },
        Unit{ "kg", { 1, 0, 0, 0 }, 1.0 },
        Unit{ "slug", { 1, 0, 0, 0 }, 14.593902937206364 },
        Unit{ "kgm2", { 1, 2, 0, 0 }, 1.0 },
        Unit{ "slugft2", { 1, 2, 0, 0 }, 1.355817948329279 },
        Unit{ "slug*ft^2", { 1, 2, 0, 0 }, 1.355817948329279 },
        Unit{ "slug-ft2", { 1, 2, 0, 0 }, 1.355817948329279 },
        Unit{ "N", { 1, 1, -2, 0 }, 1.0 },
        Unit{ "lbf", { 1, 1, -2, 0 }, 4.448221615260751 },
        Unit{ "Nm", { 1, 2, -2, 0 }, 1.0 },
        Unit{ "ftlbf", { 1, 2, -2, 0 }, 1.355817948329279 },
    };

    /// Factor to the SI unit of the same dimension, or nothing if the string is unknown.
    inline std::optional<double> toSIFactor(std::string_view units)
    {
        const auto it = std::ranges::find(kUnits, units, &Unit::name);
        if (it == kUnits.end()) return std::nullopt;
        return it->toSI;
    }

    /// Factor that takes a value in @p from to @p to. Identical strings need no
    /// table entry; otherwise both must be known and have the same dimension.
    inline std::optional<double> unitFactor(std::string_view from, std::string_view to)
    {
        if (from == to) return 1.0;
        const auto find = [](std::string_view n) { return std::ranges::find(kUnits, n, &Unit::name); };
        const auto a = find(from);
        const auto b = find(to);
        if (a == kUnits.end() || b == kUnits.end() || a->dimension != b->dimension) return std::nullopt;
        return a->toSI / b->toSI;
    }

} // namespace Aetherion::Serialization::DAVEMLDetail

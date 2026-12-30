// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// DAVEMLXml.h -- private helpers shared by the validator and the check runner.
// ------------------------------------------------------------------------------

#pragma once

#include <pugixml.hpp>

#include <charconv>
#include <cmath>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

namespace Aetherion::Serialization::DAVEMLDetail {

    inline constexpr std::string_view kXmlSpace = " \t\n\r";

    inline std::string_view trim(std::string_view s)
    {
        const auto b = s.find_first_not_of(kXmlSpace);
        if (b == std::string_view::npos) return {};
        return s.substr(b, s.find_last_not_of(kXmlSpace) - b + 1);
    }

    /// The whole token as a finite double, or nothing: no trailing characters,
    /// no NaN or infinity, no overflow.
    inline std::optional<double> parseReal(std::string_view text)
    {
        text = trim(text);
        if (text.starts_with('+')) {
            text.remove_prefix(1);
            if (text.starts_with('-') || text.starts_with('+')) return std::nullopt;
        }
        double v = 0.0;
        const char* const end = text.data() + text.size();
        const auto [ptr, ec] = std::from_chars(text.data(), end, v);
        if (ec != std::errc{} || ptr != end || !std::isfinite(v)) return std::nullopt;
        return v;
    }

    inline std::vector<pugi::xml_node> elementsOf(const pugi::xml_node& parent)
    {
        std::vector<pugi::xml_node> out;
        for (const auto& c : parent.children())
            if (c.type() == pugi::node_element) out.push_back(c);
        return out;
    }

    inline std::string idOf(const pugi::xml_node& node, const char* attribute)
    {
        return node.attribute(attribute).as_string();
    }

} // namespace Aetherion::Serialization::DAVEMLDetail

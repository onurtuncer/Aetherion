// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include <Aetherion/Environment/Ephemeris.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <utility>

namespace Aetherion::Environment {

    EphemerisArc::EphemerisArc(std::string body, double begin_s, double end_s,
        std::vector<std::array<double, 3>> coefficients)
        : m_body(std::move(body))
        , m_begin(begin_s)
        , m_end(end_s)
        , m_coefficients(std::move(coefficients))
    {
        if (!std::isfinite(m_begin) || !std::isfinite(m_end) || m_end <= m_begin)
            throw std::invalid_argument(std::format("ephemeris of {}: the window is empty", m_body));
        const auto finite = [](const std::array<double, 3>& c) {
            return std::ranges::all_of(c, [](double v) { return std::isfinite(v); });
        };
        if (m_coefficients.empty() || !std::ranges::all_of(m_coefficients, finite))
            throw std::invalid_argument(std::format("ephemeris of {}: no valid coefficients", m_body));
    }

    std::vector<EphemerisArc> ReadEphemerisArcs(const std::filesystem::path& file)
    {
        std::ifstream in(file);
        if (!in) throw std::runtime_error(std::format("{}: cannot be opened", file.string()));

        std::vector<EphemerisArc> arcs;
        std::string line;
        std::size_t number = 0;
        const auto fail = [&](const char* what) {
            throw std::runtime_error(std::format("{}:{}: {}", file.string(), number, what));
        };
        const auto next = [&] {
            ++number;
            return static_cast<bool>(std::getline(in, line));
        };
        while (next()) {
            std::istringstream words(line);
            std::string key;
            if (!(words >> key) || key.starts_with('#') || key == "source") continue;
            if (key != "arc") fail("expected 'arc'");

            std::string body;
            double begin = 0.0, end = 0.0;
            std::size_t degree = 0;
            if (!(words >> body >> begin >> end >> degree) || degree > 1000) fail("expected 'arc BODY BEGIN END DEGREE'");
            std::vector<std::array<double, 3>> coefficients(degree + 1);
            for (auto& c : coefficients) {
                if (!next()) fail("the file ends inside an arc");
                std::istringstream values(line);
                if (!(values >> c[0] >> c[1] >> c[2])) fail("expected three coefficients");
            }
            arcs.emplace_back(body, begin, end, std::move(coefficients));
        }
        if (arcs.empty()) fail("no arc in this file");
        return arcs;
    }

} // namespace Aetherion::Environment

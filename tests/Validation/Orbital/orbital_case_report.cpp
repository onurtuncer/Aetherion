// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// orbital_case_report.cpp -- the table of doc/examples/orbital_cases.rst.
//
//     orbital_case_report DATA_DIRECTORY
// ------------------------------------------------------------------------------

#include "OrbitalCases.h"

#include <exception>
#include <iomanip>
#include <iostream>

int main(int argc, char** argv)
{
    if (argc != 2) {
        std::cerr << "usage: orbital_case_report DATA_DIRECTORY\n";
        return 2;
    }
    try {
        const std::filesystem::path data = argv[1];
        const auto histories = OrbitalCases::readHistories(data / "Orbital_checkcases/states.csv");
        std::cout << "Largest difference over eight hours, at the full hours\n"
                     "case  sim  position_m  velocity_m_s  attitude_deg\n"
                  << std::scientific << std::setprecision(1);
        for (const auto& c : OrbitalCases::cases()) {
            const auto mine = OrbitalCases::fly(c, 10.0, data);
            for (const auto& h : histories) {
                if (h.caseId != c.id) continue;
                const auto d = OrbitalCases::compare(mine, h.states);
                std::cout << std::setw(4) << c.id << std::setw(5) << h.sim << std::setw(12) << d.position_m << std::setw(14)
                          << d.velocity_m_s << std::setw(14) << d.attitude_deg << '\n';
            }
        }
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "orbital_case_report: " << e.what() << '\n';
        return 1;
    }
}

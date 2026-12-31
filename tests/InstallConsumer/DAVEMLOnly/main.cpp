// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// Consumer of Aetherion::DAVEML only: describes a DAVE-ML file, runs the check
// cases in it and evaluates it once at the values it was described with.
// ------------------------------------------------------------------------------

#include <Aetherion/Serialization/DAVEML/DAVEMLCheckRunner.h>
#include <Aetherion/Serialization/DAVEML/DAVEMLModel.h>

#include <cstdio>
#include <exception>
#include <vector>

int main(int argc, char** argv)
{
    using namespace Aetherion::Serialization;
    if (argc != 2) return std::fputs("usage: aetherion_daveml_consumer <file.dml>\n", stderr), 2;
    try {
        const DAVEMLModel model(argv[1]);
        std::vector<DAVEMLPort> in, out;
        std::vector<double> x;
        for (const auto& v : model.variables()) {
            if (v.role == DAVEMLVariableRole::Constant) continue;
            const bool input = v.role == DAVEMLVariableRole::Input;
            (input ? in : out).push_back({ v.varID, v.units });
            if (input) x.push_back(v.initialValue.value_or(1.0));
        }
        std::vector<double> y(out.size());
        DAVEMLWorkspace<double> workspace;
        model.evaluateBound<double>(model.bind("consumer", in, out), x, y, workspace);
        std::printf("%zu inputs, %zu results\n", in.size(), out.size());

        const auto checks = RunDAVEMLChecks(argv[1]);
        std::printf("%s\n", checks.format().c_str());
        return checks.verified() ? 0 : 1;
    } catch (const std::exception& e) {
        return std::fprintf(stderr, "%s\n", e.what()), 1;
    }
}

// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include <Aetherion/Serialization/DAVEML/DAVEMLCheckRunner.h>
#include <Aetherion/Serialization/DAVEML/DAVEMLAeroModel.h>

#include "DAVEMLUnits.h"
#include "DAVEMLXml.h"

#if AETHERION_HAS_AD
#include <cppad/cppad.hpp>
#endif

#include <algorithm>
#include <cmath>
#include <exception>
#include <format>
#include <set>
#include <unordered_map>
#include <utility>

namespace Aetherion::Serialization {

    using namespace DAVEMLDetail;

    namespace {

        using Values = std::unordered_map<std::string, double>;

        struct Declared
        {
            std::string varID;
            std::string name;
            std::string units;
            bool canBeSupplied{ false };
        };

        std::vector<Declared> declaredVariables(const pugi::xml_node& root)
        {
            std::set<std::string> tableOutputs;
            for (const auto& f : root.children("function"))
                tableOutputs.insert(idOf(f.child("dependentVarRef"), "varID"));
            std::vector<Declared> out;
            for (const auto& v : root.children("variableDef")) {
                Declared d{ idOf(v, "varID"), idOf(v, "name"), idOf(v, "units") };
                const bool undetermined =
                    !v.child("calculation") && !v.attribute("initialValue") && !tableOutputs.contains(d.varID);
                d.canBeSupplied = v.child("isInput") || undetermined;
                out.push_back(std::move(d));
            }
            return out;
        }

        Values evaluateOn(const DAVEMLAeroModel& model, const Values& inputs, DAVEMLCheckScalar scalar)
        {
            if (scalar == DAVEMLCheckScalar::Double || inputs.empty()) return model.evaluateRaw<double>(inputs);

#if AETHERION_HAS_AD
            using AD = CppAD::AD<double>;
            std::vector<std::string> names;
            std::vector<double> x;
            for (const auto& [id, value] : inputs) {
                names.push_back(id);
                x.push_back(value);
            }
            std::vector<AD> ax(x.begin(), x.end());
            CppAD::Independent(ax);
            std::vector<std::string> outNames;
            std::vector<AD> ay;
            try {
                std::unordered_map<std::string, AD> vars;
                for (std::size_t k = 0; k < names.size(); ++k) vars[names[k]] = ax[k];
                for (const auto& [id, value] : model.evaluateRaw<AD>(std::move(vars))) {
                    outNames.push_back(id);
                    ay.push_back(value);
                }
            } catch (...) {
                AD::abort_recording(); // or the next shot could not record
                throw;
            }
            CppAD::ADFun<double> tape;
            tape.Dependent(ax, ay);
            const std::vector<double> y = tape.Forward(0, x);
            Values out;
            for (std::size_t k = 0; k < y.size(); ++k) out[outNames[k]] = y[k];
            return out;
#else
            return model.evaluateRaw<double>(inputs); // the enumeration has no other value
#endif
        }

        class Runner
        {
        public:
            Runner(const pugi::xml_node& root, const DAVEMLAeroModel& model, DAVEMLCheckScalar scalar,
                DAVEMLCheckReport& report)
                : m_vars(declaredVariables(root))
                , m_model(&model)
                , m_scalar(scalar)
                , m_report(&report)
            {
            }

            void run(const pugi::xml_node& shot)
            {
                ++m_report->shots;
                m_shot = std::format("{} '{}'", m_report->shots, idOf(shot, "name"));
                checkShape(shot);
                Values inputs;
                if (!readInputs(shot.child("checkInputs"), inputs)) return;
                Values values;
                try {
                    values = evaluateOn(*m_model, inputs, m_scalar);
                } catch (const std::exception& e) {
                    problem("staticShot", "", std::string("evaluation failed: ") + e.what());
                    return;
                }
                const auto outputs = shot.child("checkOutputs").children("signal");
                if (outputs.begin() == outputs.end()) problem("checkOutputs", "", "names no outputs");
                for (const auto& s : outputs) compareOutput(s, values);
                for (const auto& s : shot.child("internalValues").children("signal")) compareInternal(s, values);
            }

        private:
            std::vector<Declared> m_vars;
            const DAVEMLAeroModel* m_model;
            DAVEMLCheckScalar m_scalar;
            DAVEMLCheckReport* m_report;
            std::string m_shot;

            void problem(std::string element, std::string value, std::string reason)
            {
                m_report->problems.push_back(
                    { DAVEMLSeverity::Error, std::move(element), m_shot, std::move(value), std::move(reason) });
            }

            void checkShape(const pugi::xml_node& shot)
            {
                static const std::set<std::string_view> kKnown{ "description", "provenance", "provenanceRef",
                    "checkInputs", "internalValues", "checkOutputs" };
                std::set<std::string_view> seen;
                for (const auto& c : elementsOf(shot)) {
                    if (!kKnown.contains(c.name()))
                        problem("staticShot", c.name(), "unknown child element");
                    else if (std::string_view(c.name()).starts_with("check") && !seen.insert(c.name()).second)
                        problem("staticShot", c.name(), "appears more than once");
                }
            }

            static std::string text(const pugi::xml_node& signal, const char* child)
            {
                return std::string(trim(signal.child(child).child_value()));
            }

            std::optional<double> valueOf(const pugi::xml_node& signal, const std::string& label)
            {
                const auto v = parseReal(signal.child("signalValue").child_value());
                if (!v)
                    problem("signalValue", text(signal, "signalValue"),
                        std::format("'{}' is not a finite number", label));
                return v;
            }

            struct Match
            {
                const Declared* var{ nullptr };
                double toSignal{ 1.0 }; ///< variable units to signal units
            };

            /// The one variable declared with this name whose units convert.
            Match resolve(const std::string& name, const std::string& units, bool asInput)
            {
                Match match;
                bool named = false;
                for (const auto& v : m_vars) {
                    if (v.name != name) continue;
                    named = true;
                    const auto factor = unitFactor(v.units, units);
                    if (!factor || (asInput && !v.canBeSupplied)) continue;
                    if (match.var) {
                        problem("signalName", name, "matches more than one variableDef");
                        return {};
                    }
                    match = { &v, *factor };
                }
                if (!match.var)
                    problem("signalName", name,
                        named ? std::format("no {} of this name converts from units '{}'",
                                    asInput ? "input" : "variable", units)
                              : "no variableDef has this name");
                return match;
            }

            bool readInputs(const pugi::xml_node& node, Values& inputs)
            {
                bool good = true;
                for (const auto& s : node.children("signal")) {
                    const std::string name = text(s, "signalName");
                    const auto match = resolve(name, text(s, "signalUnits"), true);
                    const auto value = valueOf(s, name);
                    if (!match.var || !value) {
                        good = false;
                        continue;
                    }
                    if (!inputs.emplace(match.var->varID, *value / match.toSignal).second) {
                        problem("checkInputs", name, "is given more than once");
                        good = false;
                    }
                }
                return good;
            }

            void compareOutput(const pugi::xml_node& s, const Values& values)
            {
                const std::string name = text(s, "signalName");
                const std::string units = text(s, "signalUnits");
                const auto match = resolve(name, units, false);
                const auto expected = valueOf(s, name);
                const auto tol = parseReal(s.child("tol").child_value());
                if (!tol || *tol < 0.0) {
                    problem("tol", text(s, "tol"), std::format("'{}' has no valid tolerance", name));
                    return;
                }
                if (match.var && expected)
                    record({ m_shot, name, match.var->varID, units, *expected, 0.0, tol }, values, match.toSignal);
            }

            void compareInternal(const pugi::xml_node& s, const Values& values)
            {
                const std::string id = text(s, "varID");
                const auto var = std::ranges::find(m_vars, id, &Declared::varID);
                if (var == m_vars.end()) {
                    problem("varID", id, "an internal value refers to a variableDef that is not defined");
                    return;
                }
                const auto expected = valueOf(s, id);
                if (expected) record({ m_shot, id, id, var->units, *expected, 0.0, std::nullopt }, values, 1.0);
            }

            void record(DAVEMLCheckValue v, const Values& values, double factor)
            {
                v.actual = values.at(v.varID) * factor;
                v.error = std::abs(v.actual - v.expected);
                if (!std::isfinite(v.actual)) problem("signal", v.signal, "the model's value is not finite");
                v.passed = v.tolerance && v.error <= *v.tolerance; // false for NaN
                (v.tolerance ? m_report->outputs : m_report->internals).push_back(std::move(v));
            }
        };

    } // namespace

    std::size_t DAVEMLCheckReport::failedOutputs() const noexcept
    {
        return static_cast<std::size_t>(std::ranges::count(outputs, false, &DAVEMLCheckValue::passed));
    }

    double DAVEMLCheckReport::maxInternalError() const noexcept
    {
        double m = 0.0;
        for (const auto& v : internals) m = std::max(m, v.error);
        return m;
    }

    bool DAVEMLCheckReport::verified() const noexcept
    {
        return shots > 0 && !outputs.empty() && problems.empty() && failedOutputs() == 0;
    }

    std::string DAVEMLCheckReport::format() const
    {
        std::string out = std::format("{} (profile {}, {}): {}, {} shots, {} outputs ({} failed), {} internal values",
            file, profile, fingerprint, verified() ? "verified" : "NOT VERIFIED", shots, outputs.size(),
            failedOutputs(),
            internals.size());
        if (shots == 0) out += "\n  the file has no check cases";
        for (const auto& v : outputs)
            if (!v.passed)
                out += std::format("\n  shot {}: {} ({}): expected {}, got {} {}; error {} exceeds {}", v.shot,
                    v.signal,
                    v.varID, v.expected, v.actual, v.units, v.error, v.tolerance.value_or(0.0));
        for (const auto& p : problems)
            out += std::format("\n  shot {}: <{}> \"{}\": {}", p.identifier, p.element, p.value, p.reason);
        return out;
    }

    DAVEMLCheckReport RunDAVEMLChecks(const std::string& path, DAVEMLCheckScalar scalar)
    {
        auto import = ValidateDAVEML(path);
        if (!import.ok()) throw DAVEMLImportError(std::move(import));
        const DAVEMLAeroModel model(path, DAVEMLImportMode::Strict);

        DAVEMLCheckReport report;
        report.file = import.file;
        report.profile = import.profile;
        report.fingerprint = import.fingerprint;

        pugi::xml_document doc;
        if (const auto r = doc.load_file(path.c_str()); !r)
            throw std::runtime_error("RunDAVEMLChecks: cannot read '" + path + "': " + r.description());
        const auto root = doc.document_element();
        Runner runner(root, model, scalar, report);
        for (const auto& data : root.children("checkData"))
            for (const auto& shot : data.children("staticShot")) runner.run(shot);
        return report;
    }

} // namespace Aetherion::Serialization

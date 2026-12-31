// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include <Aetherion/Serialization/DAVEML/DAVEMLModel.h>

#include <Aetherion/Config.h>
#include <Aetherion/Math/Scalar.h>
#include <Aetherion/Math/Trace.h>

#include "DAVEMLPlan.h"
#include "DAVEMLUnits.h"

#include <pugixml.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
#include <format>
#include <fstream>
#include <iterator>
#include <limits>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace Aetherion::Serialization {

    // =============================================================================
    // XML helpers
    // =============================================================================

    static std::string trimWS(const std::string& s)
    {
        auto b = s.find_first_not_of(" \t\n\r");
        if (b == std::string::npos) return {};
        return s.substr(b, s.find_last_not_of(" \t\n\r") - b + 1);
    }

    // Parse comma/whitespace separated doubles (for breakpoints and data tables)
    static std::vector<double> parseDoubles(const std::string& text)
    {
        std::vector<double> v;
        std::istringstream iss(text);
        double d{};
        while (iss >> d) {
            v.push_back(d);
            char c = 0;
            while (iss.get(c) && (c == ',' || c == ' ' || c == '\n' || c == '\r' || c == '\t'));
            if (iss) iss.putback(c);
        }
        return v;
    }

    // =============================================================================
    // DAVEMLModel — construction helpers
    // =============================================================================

    namespace {

        using DAVEMLDetail::Plan;
        using DAVEMLDetail::StepKind;

        // Per-variable metadata collected while walking the DAVE-ML XML tree.
        struct VarInfo
        {
            bool isInput{ false };
            bool isConst{ false };
            double constVal{ 0.0 };
            std::string name;
            std::string units;
            std::ptrdiff_t offset{ -1 }; // of the definition in the file
            pugi::xml_node math;         // empty unless calculated
            std::set<std::string> deps;
            std::size_t order{ 0 }; // of declaration
            bool hasMinMax{ false };
            double minVal{ -std::numeric_limits<double>::infinity() };
            double maxVal{ std::numeric_limits<double>::infinity() };
        };
        using VarInfoMap = std::unordered_map<std::string, VarInfo>;

        // The numbers of the file, once each, and what every function reads.
        struct Tables
        {
            std::unordered_map<std::string, std::uint32_t> breakpoints;  // bpID -> index in the plan
            std::unordered_map<std::string, std::vector<double>> values; // bpID -> breakpoints, for the checks
            std::unordered_map<std::size_t, std::uint32_t> data;         // griddedTableDef -> index in the plan
            std::unordered_map<std::string, std::uint32_t> uses;         // varID -> table use in the plan
        };

    } // namespace

    // Top-level griddedTableDef by gtID (resolves <griddedTableRef gtID="...">).
    static std::unordered_map<std::string, pugi::xml_node>
    collectTopLevelTableDefs(const pugi::xml_document& doc)
    {
        std::unordered_map<std::string, pugi::xml_node> defs;
        for (const auto& xn : doc.select_nodes("/DAVEfunc/griddedTableDef"))
            defs[xn.node().attribute("gtID").as_string()] = xn.node();
        return defs;
    }

    static void parseBreakpointDefs(const pugi::xml_document& doc, Plan& plan, Tables& tables)
    {
        for (const auto& xn : doc.select_nodes("//breakpointDef")) {
            auto node = xn.node();
            std::string bpID = node.attribute("bpID").as_string();
            if (bpID.empty()) continue;
            auto bpVals = node.child("bpVals");
            if (!bpVals) continue;
            tables.values[bpID] = parseDoubles(bpVals.child_value());
            tables.breakpoints[bpID] = plan.addBreakpoints(tables.values[bpID]);
        }
    }

    static void collectCiDeps(const pugi::xml_node& mathNode, std::set<std::string>& deps)
    {
        for (const auto& ci : mathNode.select_nodes(".//ci"))
            deps.insert(trimWS(ci.node().child_value()));
    }

    // Collect variableDef entries (input/const/calculated) and their MathML
    // dependency graph.
    static void parseVariableDefs(const pugi::xml_document& doc, VarInfoMap& info)
    {
        for (const auto& xn : doc.select_nodes("//variableDef")) {
            auto node = xn.node();
            std::string varID = node.attribute("varID").as_string();
            if (varID.empty()) continue;
            VarInfo vi;

            vi.name = node.attribute("name").as_string();
            vi.units = node.attribute("units").as_string();
            vi.offset = node.offset_debug();
            if (node.child("isInput")) vi.isInput = true;

            auto iv = node.attribute("initialValue");
            if (iv) {
                vi.isConst = true;
                vi.constVal = iv.as_double();
            }

            auto minA = node.attribute("minValue");
            auto maxA = node.attribute("maxValue");
            if (minA || maxA) {
                vi.hasMinMax = true;
                if (minA) vi.minVal = minA.as_double();
                if (maxA) vi.maxVal = maxA.as_double();
            }

            auto calc = node.child("calculation");
            if (calc) {
                auto math = calc.child("math");
                if (math) {
                    vi.math = math;
                    collectCiDeps(math, vi.deps);
                }
            }
            const auto known = info.find(varID);
            vi.order = known == info.end() ? info.size() : known->second.order;
            info[varID] = std::move(vi);
        }
    }

    // Parse <function>/<griddedTableDef> (inline or via <griddedTableRef>) into
    // table uses of the plan, and register each table's output as a variableDef
    // depending on its input vars. Functions that refer to one table share its
    // data and keep limits of their own.
    static void parseFunctionTables(
        const pugi::xml_document& doc,
        const std::unordered_map<std::string, pugi::xml_node>& topLevelTableDefs,
        Plan& plan, Tables& tables, VarInfoMap& info)
    {
        constexpr double kInf = std::numeric_limits<double>::infinity();

        for (const auto& xn : doc.select_nodes("//function")) {
            auto fnode = xn.node();

            // A function that names no output, or whose table cannot be found,
            // is rejected rather than skipped: skipping left the output at its
            // initialValue or calculation with nothing to say the table was
            // never read (second pre-DOI audit, finding N09).
            const std::string fnName = fnode.attribute("name").as_string();
            auto dvr = fnode.child("dependentVarRef");
            if (!dvr || std::string(dvr.attribute("varID").as_string()).empty())
                throw std::runtime_error(std::format("DAVEMLModel: function '{}' has no dependentVarRef varID", fnName));
            std::string depVarID = dvr.attribute("varID").as_string();
            const std::string where = "DAVEMLModel: table for '" + depVarID + "'";

            // Independent variables with their limits: min / max hold the input
            // in any mode; extrapolate (neither, the default, min, max or both)
            // says on which side the input may run past the breakpoints.
            std::vector<std::string> inputVarIDs;
            std::vector<double> ivMin, ivMax;
            std::vector<bool> extrapBelow, extrapAbove;
            for (const auto& ivr : fnode.select_nodes("independentVarRef")) {
                auto n = ivr.node();
                inputVarIDs.emplace_back(n.attribute("varID").as_string());
                auto minA = n.attribute("min");
                auto maxA = n.attribute("max");
                ivMin.push_back(minA ? minA.as_double() : -kInf);
                ivMax.push_back(maxA ? maxA.as_double() : kInf);
                auto exA = n.attribute("extrapolate");
                const std::string ex = exA ? trimWS(exA.as_string()) : "neither";
                if (ex != "neither" && ex != "min" && ex != "max" && ex != "both")
                    throw std::runtime_error(std::format(
                        "{}: independentVarRef '{}' has extrapolate=\"{}\"; expected neither, min, max or both", where,
                        inputVarIDs.back(), ex));
                extrapBelow.push_back(ex == "min" || ex == "both");
                extrapAbove.push_back(ex == "max" || ex == "both");
            }

            // Gridded table definition — inline or referenced
            auto gdef = fnode.select_node(".//griddedTableDef").node();
            if (!gdef) {
                auto ref = fnode.select_node(".//griddedTableRef").node();
                if (!ref) {
                    if (fnode.select_node(".//ungriddedTableDef") || fnode.select_node(".//ungriddedTableRef"))
                        throw std::runtime_error(where + ": ungridded tables are not supported");
                    throw std::runtime_error(where + ": the function has no griddedTableDef or griddedTableRef");
                }
                const std::string gtID = ref.attribute("gtID").as_string();
                auto it = topLevelTableDefs.find(gtID);
                if (it == topLevelTableDefs.end())
                    throw std::runtime_error(std::format("{} refers to griddedTableDef '{}', which is not defined", where, gtID));
                gdef = it->second;
            }

            std::vector<std::string> bpIDs;
            for (const auto& bpref : gdef.select_nodes("breakpointRefs/bpRef"))
                bpIDs.emplace_back(bpref.node().attribute("bpID").as_string());

            const std::vector<double> data = parseDoubles(gdef.child("dataTable").child_value());

            // Check the table against its breakpoints now, naming what is wrong.
            // Evaluation indexes the data by the breakpoint grid, so a dataTable
            // shorter than the grid was read past its end (second pre-DOI audit,
            // finding N04), and the asserts that stood for this are gone in a
            // Release build.
            if (bpIDs.size() != inputVarIDs.size())
                throw std::runtime_error(std::format("{} has {} independentVarRef(s) but {} bpRef(s)", where,
                    inputVarIDs.size(), bpIDs.size()));
            if (bpIDs.empty())
                throw std::runtime_error(where + " has no breakpoints");

            std::size_t expected = 1;
            for (const auto& bpID : bpIDs) {
                auto it = tables.values.find(bpID);
                if (it == tables.values.end())
                    throw std::runtime_error(std::format("{} refers to breakpoint '{}', which is not defined", where, bpID));
                const auto& bp = it->second;
                if (bp.size() < 2)
                    throw std::runtime_error(std::format(
                        "{}: breakpoint '{}' has {} value(s); at least 2 are needed", where, bpID, bp.size()));
                for (std::size_t i = 1; i < bp.size(); ++i)
                    if (!(bp[i] > bp[i - 1]))
                        throw std::runtime_error(
                            std::format("{}: breakpoint '{}' is not strictly increasing at index {}", where, bpID, i));
                if (expected > std::numeric_limits<std::size_t>::max() / bp.size())
                    throw std::runtime_error(where + ": the breakpoint grid is too large");
                expected *= bp.size();
            }
            if (data.size() != expected)
                throw std::runtime_error(std::format(
                    "{}: dataTable has {} value(s), the breakpoints need {}", where, data.size(), expected));

            // The range each input is held to before the segment search: the
            // breakpoint range, unless extrapolation is allowed on that side, and
            // the min / max attributes in any case -- "the more limiting of", as
            // Janus puts it. The attributes used to be read and ignored (second
            // pre-DOI audit, finding N03).
            DAVEMLDetail::TableUse use;
            for (std::size_t d = 0; d < bpIDs.size(); ++d) {
                const auto& bp = tables.values.at(bpIDs[d]);
                double lo = ivMin[d];
                double hi = ivMax[d];
                if (!extrapBelow[d]) lo = std::max(lo, bp.front());
                if (!extrapAbove[d]) hi = std::min(hi, bp.back());
                if (lo > hi)
                    throw std::runtime_error(
                        std::format("{}: independentVarRef '{}' has min > max", where, inputVarIDs[d]));
                use.axes.push_back({ plan.slotOf(inputVarIDs[d]), tables.breakpoints.at(bpIDs[d]), lo, hi });
            }

            const auto [stored, added] = tables.data.try_emplace(gdef.hash_value(), 0U);
            if (added) stored->second = plan.addData(data);
            use.data = stored->second;
            tables.uses[depVarID] = plan.addTable(std::move(use));

            // Register this var in info if not already there, with deps on inputs
            if (!info.contains(depVarID)) {
                VarInfo vi;
                vi.order = info.size();
                vi.offset = fnode.offset_debug();
                info[depVarID] = std::move(vi);
            }
            for (const auto& iv : inputVarIDs)
                info[depVarID].deps.insert(iv);
        }
    }

    static std::vector<std::string> evaluationOrder(const VarInfoMap& info)
    {
        std::vector<std::string> names(info.size());
        std::vector<std::vector<std::size_t>> dependencies(info.size());
        for (const auto& [id, vi] : info) {
            names[vi.order] = id;
            for (const auto& dep : vi.deps)
                if (const auto it = info.find(dep); it != info.end()) dependencies[vi.order].push_back(it->second.order);
        }
        std::vector<std::string> sorted;
        for (const std::size_t i : DAVEMLDetail::dependencyOrder(dependencies)) sorted.push_back(names[i]);
        return sorted;
    }

    static DAVEMLVariable describe(const std::string& id, const VarInfo& vi, StepKind kind, const std::string& text)
    {
        DAVEMLVariable v;
        v.varID = id;
        v.name = vi.name;
        v.units = vi.units;
        if (vi.isConst) v.initialValue = vi.constVal;
        v.minValue = vi.minVal;
        v.maxValue = vi.maxVal;
        v.hasValue = kind != StepKind::None;
        if (vi.isInput || kind == StepKind::None)
            v.role = DAVEMLVariableRole::Input;
        else if (kind == StepKind::Table)
            v.role = DAVEMLVariableRole::Table;
        else
            v.role = kind == StepKind::Calculation ? DAVEMLVariableRole::Calculated : DAVEMLVariableRole::Constant;
        // The parser does not know the offset in a file it had to convert, e.g. from UTF-16.
        if (vi.offset >= 0 && static_cast<std::size_t>(vi.offset) <= text.size())
            v.line = 1 + static_cast<std::size_t>(std::count(text.begin(), text.begin() + vi.offset, '\n'));
        return v;
    }

    static DAVEMLDetail::Step stepOf(const std::string& id, const VarInfo& vi, const Tables& tables, Plan& plan)
    {
        DAVEMLDetail::Step step;
        step.slot = plan.slotOf(id);
        step.isInput = vi.isInput;
        step.limited = vi.hasMinMax;
        step.lo = vi.minVal;
        step.hi = vi.maxVal;
        if (const auto use = tables.uses.find(id); use != tables.uses.end()) {
            step.kind = StepKind::Table;
            step.target = use->second;
        } else if (vi.math) {
            step.kind = StepKind::Calculation;
            step.target = plan.lower(vi.math);
        } else if (vi.isConst) {
            step.kind = StepKind::Constant;
            step.constant = vi.constVal;
        }
        return step;
    }

    // =============================================================================
    // DAVEMLModel — construction
    // =============================================================================

    static DAVEMLImportReport importReportOf(const std::string& path, DAVEMLImportMode mode)
    {
        if (mode != DAVEMLImportMode::Unchecked) return ValidateDAVEML(path);
        DAVEMLImportReport report;
        report.file = path;
        return report;
    }

    DAVEMLModel::DAVEMLModel(const std::string& path, DAVEMLImportMode mode)
        : m_mode(mode)
        , m_report(importReportOf(path, mode))
    {
        if (!m_report.ok()) throw DAVEMLImportError(m_report);

        std::ostringstream content;
        content << std::ifstream(path, std::ios::binary).rdbuf();
        const std::string text = std::move(content).str();
        pugi::xml_document doc;
        if (const auto res = doc.load_buffer(text.data(), text.size()); !res)
            throw std::runtime_error(std::format("DAVEMLModel: cannot open '{}': {}", path, res.description()));

        const auto topLevelTableDefs = collectTopLevelTableDefs(doc);
        auto plan = std::make_shared<Plan>();
        Tables tables;
        parseBreakpointDefs(doc, *plan, tables);

        VarInfoMap info;
        parseVariableDefs(doc, info);
        parseFunctionTables(doc, topLevelTableDefs, *plan, tables, info);

        for (const auto& id : evaluationOrder(info)) {
            const VarInfo& vi = info.at(id);
            const auto step = stepOf(id, vi, tables, *plan);
            plan->addStep(step);
            // A value that no caller can replace is known from here on.
            if (const auto value = plan->constantOf(step); value && !step.isInput) plan->fix(step.slot, *value);
            m_variables.push_back(describe(id, vi, step.kind, text));
        }
        m_plan = std::move(plan);
    }

    // =============================================================================
    // DAVEMLModel — binding
    // =============================================================================

    DAVEMLBinding DAVEMLModel::bind(std::string_view adapter, std::span<const DAVEMLPort> inputs,
        std::span<const DAVEMLPort> outputs) const
    {
        DAVEMLBinding binding;
        binding.model = m_plan;
        const auto slotOf = [this](const DAVEMLPort& port) { return m_plan->find(std::string(port.varID)); };
        std::ranges::transform(inputs, std::back_inserter(binding.inputSlots), slotOf);
        std::ranges::transform(outputs, std::back_inserter(binding.outputSlots), slotOf);
        if (m_mode == DAVEMLImportMode::Unchecked) return binding;
        const auto severity = m_mode == DAVEMLImportMode::Legacy ? DAVEMLSeverity::Warning : DAVEMLSeverity::Error;
        auto report = m_report;
        report.diagnostics.clear();

        const auto check = [&](const DAVEMLPort& port, const char* kind) {
            const std::string id(port.varID);
            const auto step = std::ranges::find(m_variables, id, &DAVEMLVariable::varID);
            if (step == m_variables.end()) {
                if (port.required)
                    report.diagnostics.push_back({ severity, "variableDef", id, "",
                        std::format("{} needs this {}, which the file does not declare", adapter, kind) });
                return;
            }
            const auto factor = DAVEMLDetail::unitFactor(step->units, port.units);
            if (!factor || *factor != 1.0)
                report.diagnostics.push_back({ DAVEMLSeverity::Error, "variableDef", id, step->units,
                    std::format("{} exchanges this {} in '{}'", adapter, kind, port.units) });
        };
        for (const auto& port : inputs) {
            check(port, "input");
            const auto at = std::ranges::find(m_variables, port.varID, &DAVEMLVariable::varID);
            if (port.required && at != m_variables.end() && at->role != DAVEMLVariableRole::Input)
                report.diagnostics.push_back({ severity, "variableDef", at->varID, "",
                    std::format("{} supplies this variable, but the file defines it and the value would not be used",
                        adapter) });
        }
        for (const auto& port : outputs) check(port, "output");

        for (const auto& step : m_variables) {
            if (step.hasValue || std::ranges::find(inputs, step.varID, &DAVEMLPort::varID) != inputs.end()) continue;
            report.diagnostics.push_back({ severity, "variableDef", step.varID, "",
                std::format("the file needs this input, which {} does not supply", adapter) });
            binding.zeroInputs.push_back(step.varID);
            binding.zeroSlots.push_back(m_plan->find(step.varID));
        }

        if (!report.ok()) throw DAVEMLImportError(std::move(report));
        binding.fallbacks = std::move(report.diagnostics);
        return binding;
    }

    // =============================================================================
    // DAVEMLModel — evaluation
    // =============================================================================

    template <class S>
    void DAVEMLModel::run(const DAVEMLBinding& binding, std::span<const S> inputs, std::span<S> outputs,
        DAVEMLDetail::Workspace<S>& w) const
    {
        AETHERION_ZONE("DAVE-ML evaluation");
        if (binding.model != m_plan)
            throw std::invalid_argument("DAVEMLModel: the binding was made with another model");
        if (inputs.size() != binding.inputSlots.size() || outputs.size() != binding.outputSlots.size())
            throw std::invalid_argument(std::format("DAVEMLModel: {} inputs and {} outputs given, {} and {} bound",
                inputs.size(), outputs.size(), binding.inputSlots.size(), binding.outputSlots.size()));

        m_plan->prepare(w);
        for (const auto slot : binding.zeroSlots) w.known[slot] = 1; // prepared as zero
        for (std::size_t i = 0; i < inputs.size(); ++i) {
            const auto slot = binding.inputSlots[i];
            if (slot == DAVEMLDetail::kNoSlot) continue; // the file does not use it
            w.values[slot] = inputs[i];
            w.known[slot] = 1;
        }
        m_plan->evaluate(w, m_mode == DAVEMLImportMode::Unchecked);
        for (std::size_t i = 0; i < outputs.size(); ++i) {
            const auto slot = binding.outputSlots[i];
            outputs[i] = slot == DAVEMLDetail::kNoSlot ? S(0.0) : w.values[slot];
        }
    }

    template <class S>
    void DAVEMLModel::evaluateBound(const DAVEMLBinding& binding, std::span<const std::type_identity_t<S>> inputs,
        std::span<std::type_identity_t<S>> outputs) const
    {
        DAVEMLDetail::Workspace<S> w;
        run<S>(binding, inputs, outputs, w);
    }

    template <class S>
    void DAVEMLModel::evaluateBound(const DAVEMLBinding& binding, std::span<const std::type_identity_t<S>> inputs,
        std::span<std::type_identity_t<S>> outputs, DAVEMLWorkspace<S>& workspace) const
    {
        if (!workspace.m_memory) workspace = DAVEMLWorkspace<S>(); // it was moved from
        run<S>(binding, inputs, outputs, *workspace.m_memory);
    }

    std::size_t DAVEMLModel::planBytes() const { return m_plan->bytes(); }

    template <class S>
    DAVEMLWorkspace<S>::DAVEMLWorkspace()
        : m_memory(std::make_unique<DAVEMLDetail::Workspace<S>>())
    {
    }
    template <class S>
    DAVEMLWorkspace<S>::~DAVEMLWorkspace() = default;
    template <class S>
    DAVEMLWorkspace<S>::DAVEMLWorkspace(DAVEMLWorkspace&&) noexcept = default;
    template <class S>
    DAVEMLWorkspace<S>& DAVEMLWorkspace<S>::operator=(DAVEMLWorkspace&&) noexcept = default;
    template <class S>
    std::size_t DAVEMLWorkspace<S>::bytes() const noexcept
    {
        return m_memory ? m_memory->bytes() : 0;
    }

    template <class S>
    S DAVEMLModel::evalMathMLStr(
        const std::string& xml,
        const std::unordered_map<std::string, S>& vars) const
    {
        return Plan::evaluateText<S>(xml, [&vars](const std::string& id, S& value) {
            const auto it = vars.find(id);
            if (it == vars.end()) return false;
            value = it->second;
            return true;
        });
    }

    // =============================================================================
    // DAVEMLModel::evaluateRaw<S>  — generic, map-based entry point
    // =============================================================================

    template <class S>
    std::unordered_map<std::string, S>
    DAVEMLModel::evaluateRaw(std::unordered_map<std::string, S> vars) const
    {
        AETHERION_ZONE("DAVE-ML evaluation");
        DAVEMLDetail::Workspace<S> w;
        m_plan->prepare(w);
        for (const auto& [id, value] : vars)
            if (const auto slot = m_plan->find(id); slot != DAVEMLDetail::kNoSlot) {
                w.values[slot] = value;
                w.known[slot] = 1;
            }
        m_plan->evaluate(w, m_mode == DAVEMLImportMode::Unchecked);
        for (const auto& v : m_variables) vars[v.varID] = w.values[m_plan->find(v.varID)];
        return vars;
    }

    template void DAVEMLModel::evaluateBound<double>(
        const DAVEMLBinding&, std::span<const double>, std::span<double>) const;
    template void DAVEMLModel::evaluateBound<double>(
        const DAVEMLBinding&, std::span<const double>, std::span<double>, DAVEMLWorkspace<double>&) const;
    template class DAVEMLWorkspace<double>;

#if AETHERION_HAS_AD
    template void DAVEMLModel::evaluateBound<CppAD::AD<double>>(
        const DAVEMLBinding&, std::span<const CppAD::AD<double>>, std::span<CppAD::AD<double>>) const;
    template void DAVEMLModel::evaluateBound<CppAD::AD<double>>(const DAVEMLBinding&,
        std::span<const CppAD::AD<double>>, std::span<CppAD::AD<double>>, DAVEMLWorkspace<CppAD::AD<double>>&) const;
    template class DAVEMLWorkspace<CppAD::AD<double>>;
#endif

    template std::unordered_map<std::string, double>
        DAVEMLModel::evaluateRaw(std::unordered_map<std::string, double>) const;

#if AETHERION_HAS_AD
    template std::unordered_map<std::string, CppAD::AD<double>>
        DAVEMLModel::evaluateRaw(std::unordered_map<std::string, CppAD::AD<double>>) const;
#endif

    template double
    DAVEMLModel::evalMathMLStr(const std::string&, const std::unordered_map<std::string, double>&) const;

#if AETHERION_HAS_AD
    template CppAD::AD<double>
    DAVEMLModel::evalMathMLStr(const std::string&, const std::unordered_map<std::string, CppAD::AD<double>>&) const;
#endif

} // namespace Aetherion::Serialization

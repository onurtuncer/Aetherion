// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include <Aetherion/Serialization/DAVEML/DAVEMLAeroModel.h>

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
    // DAVEMLAeroModel — construction helpers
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
            std::string units;
            pugi::xml_node math; // empty unless calculated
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
    // dependency graph; also captures the sref/cbar/bspan geometry constants.
    static void parseVariableDefs(const pugi::xml_document& doc, VarInfoMap& info,
        double& srefFt2, double& cbarFt, double& bspanFt)
    {
        for (const auto& xn : doc.select_nodes("//variableDef")) {
            auto node = xn.node();
            std::string varID = node.attribute("varID").as_string();
            if (varID.empty()) continue;
            VarInfo vi;

            vi.units = node.attribute("units").as_string();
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

            // Reference geometry constants
            if (varID == "sref") srefFt2 = vi.constVal;
            if (varID == "cbar") cbarFt = vi.constVal;
            if (varID == "bspan") bspanFt = vi.constVal;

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
                throw std::runtime_error(std::format("DAVEMLAeroModel: function '{}' has no dependentVarRef varID", fnName));
            std::string depVarID = dvr.attribute("varID").as_string();
            const std::string where = "DAVEMLAeroModel: table for '" + depVarID + "'";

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
                info[depVarID] = std::move(vi);
            }
            for (const auto& iv : inputVarIDs)
                info[depVarID].deps.insert(iv);
        }
    }

    // Dependency order (Kahn's algorithm). Of the variables that are ready, the one
    // declared first comes next, so the order is that of the file and the same with
    // every standard library. Variables in a cycle, which only an unchecked import
    // can have, follow in declaration order.
    static std::vector<std::string> evaluationOrder(const VarInfoMap& info)
    {
        std::vector<const VarInfoMap::value_type*> declared(info.size());
        for (const auto& v : info) declared[v.second.order] = &v;

        std::vector<std::size_t> waiting(info.size(), 0);
        std::vector<std::vector<std::size_t>> readers(info.size());
        for (std::size_t i = 0; i < declared.size(); ++i)
            for (const auto& dep : declared[i]->second.deps)
                if (const auto it = info.find(dep); it != info.end()) {
                    ++waiting[i];
                    readers[it->second.order].push_back(i);
                }

        std::set<std::size_t> ready;
        for (std::size_t i = 0; i < waiting.size(); ++i)
            if (waiting[i] == 0) ready.insert(i);
        std::vector<std::string> sorted;
        while (!ready.empty()) {
            const std::size_t i = *ready.begin();
            ready.erase(ready.begin());
            sorted.push_back(declared[i]->first);
            for (const std::size_t reader : readers[i])
                if (--waiting[reader] == 0) ready.insert(reader);
        }
        for (std::size_t i = 0; i < waiting.size(); ++i)
            if (waiting[i] != 0) sorted.push_back(declared[i]->first);
        return sorted;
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
    // DAVEMLAeroModel — construction
    // =============================================================================

    // ── What evaluate() exchanges with the file ────────────────────────────────
    static constexpr std::array kAeroInputs{
        DAVEMLPort{ "vt", "ft_s" }, DAVEMLPort{ "alpha", "deg" }, DAVEMLPort{ "beta", "deg" },
        DAVEMLPort{ "p", "rad_s" }, DAVEMLPort{ "q", "rad_s" }, DAVEMLPort{ "r", "rad_s" },
        DAVEMLPort{ "el", "deg" }, DAVEMLPort{ "ail", "deg" }, DAVEMLPort{ "rdr", "deg" }
    };
    static constexpr std::array kAeroOutputs{
        DAVEMLPort{ "cx", "nd" }, DAVEMLPort{ "cy", "nd" }, DAVEMLPort{ "cz", "nd" },
        DAVEMLPort{ "cl", "nd" }, DAVEMLPort{ "cm", "nd" }, DAVEMLPort{ "cn", "nd" },
        DAVEMLPort{ "sref", "ft2" }, DAVEMLPort{ "cbar", "ft" }, DAVEMLPort{ "bspan", "ft" }
    };

    static DAVEMLImportReport importReportOf(const std::string& path, DAVEMLImportMode mode)
    {
        if (mode != DAVEMLImportMode::Unchecked) return ValidateDAVEML(path);
        DAVEMLImportReport report;
        report.file = path;
        return report;
    }

    DAVEMLAeroModel::DAVEMLAeroModel(const std::string& path, DAVEMLImportMode mode)
        : m_mode(mode)
        , m_report(importReportOf(path, mode))
    {
        if (!m_report.ok()) throw DAVEMLImportError(m_report);

        pugi::xml_document doc;
        auto res = doc.load_file(path.c_str());
        if (!res)
            throw std::runtime_error(
                "DAVEMLAeroModel: cannot open '" + path + "': " + res.description());

        const auto topLevelTableDefs = collectTopLevelTableDefs(doc);
        auto plan = std::make_shared<Plan>();
        Tables tables;
        parseBreakpointDefs(doc, *plan, tables);

        VarInfoMap info;
        parseVariableDefs(doc, info, m_srefFt2, m_cbarFt, m_bspanFt);
        parseFunctionTables(doc, topLevelTableDefs, *plan, tables, info);

        for (const auto& id : evaluationOrder(info)) {
            const VarInfo& vi = info.at(id);
            const auto step = stepOf(id, vi, tables, *plan);
            plan->addStep(step);
            m_variables.push_back({ id, vi.units, step.kind != StepKind::None });
        }
        for (std::size_t i = 0; i < kAeroInputs.size(); ++i)
            m_aeroInputs[i] = plan->find(std::string(kAeroInputs[i].varID));
        for (std::size_t i = 0; i < m_aeroOutputs.size(); ++i)
            m_aeroOutputs[i] = plan->find(std::string(kAeroOutputs[i].varID));
        m_plan = std::move(plan);

        // Most files are not aero models; that is only an error once evaluate() is used.
        try {
            m_aeroZeroInputs = bindAero().zeroInputs;
        } catch (const DAVEMLImportError& e) {
            m_aeroUnfit = e.what();
        }
    }

    // =============================================================================
    // DAVEMLAeroModel — binding
    // =============================================================================

    DAVEMLBinding DAVEMLAeroModel::bindAero() const
    {
        return bind("aero coefficients", kAeroInputs, kAeroOutputs);
    }

    DAVEMLBinding DAVEMLAeroModel::bind(std::string_view adapter, std::span<const DAVEMLPort> inputs,
        std::span<const DAVEMLPort> outputs) const
    {
        DAVEMLBinding binding;
        if (m_mode == DAVEMLImportMode::Unchecked) return binding;
        const auto severity = m_mode == DAVEMLImportMode::Legacy ? DAVEMLSeverity::Warning : DAVEMLSeverity::Error;
        auto report = m_report;
        report.diagnostics.clear();

        const auto check = [&](const DAVEMLPort& port, const char* kind) {
            const std::string id(port.varID);
            const auto step = std::ranges::find(m_variables, id, &Variable::varID);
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
        for (const auto& port : inputs) check(port, "input");
        for (const auto& port : outputs) check(port, "output");

        for (const auto& step : m_variables) {
            if (step.hasValue || std::ranges::find(inputs, step.varID, &DAVEMLPort::varID) != inputs.end()) continue;
            report.diagnostics.push_back({ severity, "variableDef", step.varID, "",
                std::format("the file needs this input, which {} does not supply", adapter) });
            binding.zeroInputs.push_back(step.varID);
        }

        if (!report.ok()) throw DAVEMLImportError(std::move(report));
        binding.fallbacks = std::move(report.diagnostics);
        return binding;
    }

    // =============================================================================
    // DAVEMLAeroModel::evaluate<S>
    // =============================================================================

    template <class S>
    DAVEMLAeroModel::Outputs<S>
    DAVEMLAeroModel::evaluate(const Inputs<S>& in) const
    {
        AETHERION_ZONE("DAVE-ML evaluation");
        if (!m_aeroUnfit.empty()) throw std::runtime_error(m_aeroUnfit);

        DAVEMLDetail::Workspace<S> w;
        m_plan->prepare(w);
        const auto supply = [&w](DAVEMLDetail::Slot slot, const S& value) {
            if (slot == DAVEMLDetail::kNoSlot) return;
            w.values[slot] = value;
            w.known[slot] = 1;
        };
        for (const auto& id : m_aeroZeroInputs) supply(m_plan->find(id), S(0.0));
        // In the order of kAeroInputs and kAeroOutputs.
        const std::array<const S*, 9> inputs{ &in.vt_fps, &in.alpha_deg, &in.beta_deg, &in.p_rps, &in.q_rps, &in.r_rps,
            &in.el_deg, &in.ail_deg, &in.rdr_deg };
        for (std::size_t i = 0; i < inputs.size(); ++i) supply(m_aeroInputs[i], *inputs[i]);

        m_plan->evaluate(w, m_mode == DAVEMLImportMode::Unchecked);

        Outputs<S> out;
        const std::array<S*, 6> outputs{ &out.cx, &out.cy, &out.cz, &out.cl, &out.cm, &out.cn };
        for (std::size_t i = 0; i < outputs.size(); ++i)
            // Bound at load; zero in legacy or unchecked mode.
            *outputs[i] = m_aeroOutputs[i] == DAVEMLDetail::kNoSlot ? S(0.0) : w.values[m_aeroOutputs[i]];
        return out;
    }

    template <class S>
    S DAVEMLAeroModel::evalMathMLStr(
        const std::string& xml,
        const std::unordered_map<std::string, S>& vars) const
    {
        pugi::xml_document d;
        d.load_string(xml.c_str());
        Plan plan;
        const auto root = plan.lower(d.document_element());
        DAVEMLDetail::Workspace<S> w;
        plan.prepare(w);
        for (DAVEMLDetail::Slot slot = 0; slot < plan.slots(); ++slot)
            if (const auto it = vars.find(plan.nameOf(slot)); it != vars.end()) {
                w.values[slot] = it->second;
                w.known[slot] = 1;
            }
        return plan.node(root, w);
    }

    // =============================================================================
    // DAVEMLAeroModel::evaluateRaw<S>  — generic, map-based entry point
    // =============================================================================

    template <class S>
    std::unordered_map<std::string, S>
    DAVEMLAeroModel::evaluateRaw(std::unordered_map<std::string, S> vars) const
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

    // Explicit template instantiations for double and AD<double>
    template DAVEMLAeroModel::Outputs<double>
    DAVEMLAeroModel::evaluate(const Inputs<double>&) const;

#if AETHERION_HAS_AD
    template DAVEMLAeroModel::Outputs<CppAD::AD<double>>
    DAVEMLAeroModel::evaluate(const Inputs<CppAD::AD<double>>&) const;
#endif

    template std::unordered_map<std::string, double>
        DAVEMLAeroModel::evaluateRaw(std::unordered_map<std::string, double>) const;

#if AETHERION_HAS_AD
    template std::unordered_map<std::string, CppAD::AD<double>>
        DAVEMLAeroModel::evaluateRaw(std::unordered_map<std::string, CppAD::AD<double>>) const;
#endif

    template double
    DAVEMLAeroModel::evalMathMLStr(const std::string&, const std::unordered_map<std::string, double>&) const;

#if AETHERION_HAS_AD
    template CppAD::AD<double>
    DAVEMLAeroModel::evalMathMLStr(const std::string&, const std::unordered_map<std::string, CppAD::AD<double>>&) const;
#endif

} // namespace Aetherion::Serialization

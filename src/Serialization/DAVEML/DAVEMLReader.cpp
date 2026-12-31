// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include <Aetherion/Serialization/DAVEML/DAVEMLReader.h>

#include "DAVEMLPlan.h"
#include "DAVEMLUnits.h"
#include "DAVEMLXml.h"

// pugixml (vendored via Janus ThirdParty, MIT licence)
#include <pugixml.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <format>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace Aetherion::Serialization {

    // Calculations as indexed operations, in the order they depend on each other
    // (ADR-0015), and the current value of every slot.
    struct DAVEMLReader::Calculations
    {
        struct Calculation
        {
            DAVEMLDetail::Slot slot{};
            std::uint32_t root{};
            std::vector<DAVEMLDetail::Slot> operands;
        };
        DAVEMLDetail::Plan plan;
        std::vector<Calculation> list;
    };

    void DAVEMLReader::recalculate()
    {
        DAVEMLDetail::Workspace<double> w;
        m_calculations->plan.prepare(w);
        for (const auto& [id, e] : m_vars) {
            w.values[e.slot] = e.value;
            w.known[e.slot] = e.hasValue ? 1 : 0;
        }
        std::vector<VarEntry*> entries(m_calculations->plan.slots(), nullptr);
        for (auto& [id, e] : m_vars) entries[e.slot] = &e;
        for (const auto& c : m_calculations->list) {
            // Waits for an operand that is declared but has no value; an unknown one throws below.
            if (std::ranges::any_of(c.operands, [&](auto slot) { return entries[slot] && !w.known[slot]; })) continue;
            VarEntry& e = *entries[c.slot];
            e.value = std::clamp(m_calculations->plan.node(c.root, w), e.minVal, e.maxVal);
            e.hasValue = true;
            w.values[c.slot] = e.value;
            w.known[c.slot] = 1;
        }
    }

    // ─────────────────────────────────────────────────────────────────────────────
    // DAVEMLReader — constructor
    // ─────────────────────────────────────────────────────────────────────────────

    DAVEMLReader::DAVEMLReader(const std::string& path, DAVEMLImportMode mode)
        : m_mode(mode)
    {
        if (mode != DAVEMLImportMode::Unchecked) {
            auto report = ValidateDAVEML(path);
            if (!report.ok()) throw DAVEMLImportError(std::move(report));
        }

        pugi::xml_document doc;
        auto res = doc.load_file(path.c_str());
        if (!res)
            throw std::runtime_error(
                "DAVEMLReader: cannot open '" + path + "': " + res.description());

        if (mode != DAVEMLImportMode::Unchecked && doc.document_element().child("function"))
            throw std::runtime_error("DAVEMLReader: '" + path + "' has lookup tables; use DAVEMLAeroModel");

        auto calculations = std::make_shared<Calculations>();
        auto& plan = calculations->plan;
        std::vector<Calculations::Calculation> declared;
        for (const auto& xn : doc.select_nodes("//variableDef"))
        {
            auto node = xn.node();
            std::string varID = node.attribute("varID").as_string();
            if (varID.empty()) continue;

            VarEntry e;
            e.slot = plan.slotOf(varID);
            e.units = node.attribute("units").as_string();

            auto iv = node.attribute("initialValue");
            e.minVal = node.attribute("minValue").as_double(e.minVal);
            e.maxVal = node.attribute("maxValue").as_double(e.maxVal);
            if (iv) e.value = std::clamp(iv.as_double(), e.minVal, e.maxVal);

            auto calc = node.child("calculation");
            e.isCalculated = !calc.empty();
            if (const auto math = calc.child("math")) {
                Calculations::Calculation c{ e.slot, plan.lower(math), {} };
                for (const auto& ci : math.select_nodes(".//ci"))
                    c.operands.push_back(plan.slotOf(std::string(DAVEMLDetail::trim(ci.node().child_value()))));
                declared.push_back(std::move(c));
            }

            // A calculated variable has a value once it is calculated.
            e.hasValue = !e.isCalculated && (iv || mode != DAVEMLImportMode::Strict);
            if (!iv && !e.isCalculated && mode == DAVEMLImportMode::Legacy)
                m_fallbacks.push_back({ DAVEMLSeverity::Warning, "variableDef", varID, "",
                    "has no value; read as zero until it is set" });
            m_vars[varID] = std::move(e);
        }

        std::vector<std::vector<std::size_t>> dependencies(declared.size());
        for (std::size_t i = 0; i < declared.size(); ++i)
            for (std::size_t j = 0; j < declared.size(); ++j)
                if (std::ranges::contains(declared[i].operands, declared[j].slot)) dependencies[i].push_back(j);
        for (const std::size_t i : DAVEMLDetail::dependencyOrder(dependencies))
            calculations->list.push_back(std::move(declared[i]));
        m_calculations = std::move(calculations);
        recalculate();
    }

    // ─────────────────────────────────────────────────────────────────────────────
    // Public API
    // ─────────────────────────────────────────────────────────────────────────────

    const DAVEMLReader::VarEntry& DAVEMLReader::entry(const std::string& varID) const
    {
        const auto it = m_vars.find(varID);
        if (it == m_vars.end())
            throw std::out_of_range("DAVEMLReader: varID '" + varID + "' not found");
        if (!it->second.hasValue)
            throw std::runtime_error("DAVEMLReader: '" + varID + "' has no value; set the input it needs first");
        return it->second;
    }

    double DAVEMLReader::getValue(const std::string& varID) const
    {
        return entry(varID).value;
    }

    double DAVEMLReader::getValueSI(const std::string& varID) const
    {
        const auto& e = entry(varID);
        const auto factor = DAVEMLDetail::toSIFactor(e.units);
        if (!factor)
            throw std::runtime_error(
                std::format("DAVEMLReader: '{}' has units '{}', which are not known", varID, e.units));
        return e.value * *factor;
    }

    double DAVEMLReader::getValueIn(const std::string& varID, const std::string& units) const
    {
        const auto& e = entry(varID);
        const auto factor = DAVEMLDetail::unitFactor(e.units, units);
        if (!factor)
            throw std::runtime_error(
                std::format("DAVEMLReader: '{}' has units '{}', which do not convert to '{}'", varID, e.units, units));
        return e.value * *factor;
    }

    void DAVEMLReader::setInput(const std::string& varID, double value)
    {
        auto it = m_vars.find(varID);
        if (it == m_vars.end()) {
            if (m_mode == DAVEMLImportMode::Unchecked) return;
            throw std::out_of_range("DAVEMLReader: varID '" + varID + "' not found");
        }
        it->second.value = std::clamp(value, it->second.minVal, it->second.maxVal);
        it->second.hasValue = true;
        recalculate();
    }

    bool DAVEMLReader::hasVar(const std::string& varID) const
    {
        return m_vars.contains(varID);
    }

    double DAVEMLReader::evalMathML(const std::string& xml) const
    {
        return DAVEMLDetail::Plan::evaluateText<double>(xml, [this](const std::string& id, double& value) {
            const auto it = m_vars.find(id);
            if (it == m_vars.end()) return false;
            value = it->second.value;
            return true;
        });
    }

} // namespace Aetherion::Serialization

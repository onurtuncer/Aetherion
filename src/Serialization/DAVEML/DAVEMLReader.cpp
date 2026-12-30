// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include <Aetherion/Serialization/DAVEML/DAVEMLReader.h>

#include "DAVEMLUnits.h"

// pugixml (vendored via Janus ThirdParty, MIT licence)
#include <pugixml.hpp>

#include <algorithm>
#include <cmath>
#include <format>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace Aetherion::Serialization {

    // ─────────────────────────────────────────────────────────────────────────────
    // Minimal MathML arithmetic evaluator (recursive)
    // ─────────────────────────────────────────────────────────────────────────────

    using VarEntry = DAVEMLReader::VarEntry;
    using VarMap = std::unordered_map<std::string, VarEntry>;

    static std::string trimWS(const std::string& s)
    {
        auto b = s.find_first_not_of(" \t\n\r");
        if (b == std::string::npos) return {};
        auto e = s.find_last_not_of(" \t\n\r");
        return s.substr(b, e - b + 1);
    }

    static double evalNode(const pugi::xml_node& node, const VarMap& vars)
    {
        std::string tag = node.name();

        if (tag == "cn")
            return std::stod(node.child_value());

        if (tag == "ci")
        {
            const std::string id = trimWS(node.child_value());
            auto it = vars.find(id);
            if (it == vars.end())
                throw std::runtime_error(
                    "DAVEMLReader MathML: unknown varID '" + id + "'");
            return it->second.value;
        }

        if (tag == "math")
            return evalNode(node.first_child(), vars);

        if (tag == "apply")
        {
            const auto op = node.first_child();
            const std::string opName = op.name();

            std::vector<double> args;
            for (auto c = op.next_sibling(); c; c = c.next_sibling())
                args.push_back(evalNode(c, vars));

            if (opName == "times") {
                double r = 1.0;
                for (double v : args) r *= v;
                return r;
            }
            if (opName == "plus") {
                double r = 0.0;
                for (double v : args) r += v;
                return r;
            }
            if (opName == "minus")
            {
                if (args.size() == 1) return -args[0];
                if (args.size() == 2) return args[0] - args[1];
            }
            if (opName == "divide" && args.size() == 2) return args[0] / args[1];
            if (opName == "power" && args.size() == 2) return std::pow(args[0], args[1]);

            throw std::runtime_error(
                "DAVEMLReader MathML: unsupported operator <" + opName + ">");
        }

        throw std::runtime_error(
            "DAVEMLReader MathML: unexpected element <" + tag + ">");
    }

    // ─────────────────────────────────────────────────────────────────────────────
    // Helper: serialise a pugixml node subtree to string
    // ─────────────────────────────────────────────────────────────────────────────

    static std::string nodeToStr(const pugi::xml_node& n)
    {
        std::ostringstream oss;
        n.print(oss);
        return oss.str();
    }

    // ─────────────────────────────────────────────────────────────────────────────
    // Re-evaluate all calculated entries using the current var map
    // ─────────────────────────────────────────────────────────────────────────────

    static bool operandsHaveValues(const pugi::xml_node& math, const VarMap& vars)
    {
        return std::ranges::all_of(math.select_nodes(".//ci"), [&](const pugi::xpath_node& ci) {
            const auto it = vars.find(trimWS(ci.node().child_value()));
            return it == vars.end() || it->second.hasValue; // an unknown one throws in evalNode
        });
    }

    // One pass leaves a calculation stale when it is visited before one it
    // depends on, and the map has no order. Passes are repeated until nothing
    // changes; a chain of n calculations settles in at most n passes, and one
    // more sees that it has.
    static void reeval(VarMap& vars)
    {
        bool changed = true;
        for (std::size_t pass = 0; changed && pass <= vars.size(); ++pass) {
            changed = false;
            for (auto& [id, entry] : vars) {
                if (!entry.isCalculated || entry.mathmlXml.empty()) continue;
                pugi::xml_document d;
                d.load_string(entry.mathmlXml.c_str());
                if (!operandsHaveValues(d.first_child(), vars)) continue;
                const double v = std::clamp(evalNode(d.first_child(), vars), entry.minVal, entry.maxVal);
                changed = changed || !entry.hasValue || v != entry.value;
                entry.value = v;
                entry.hasValue = true;
            }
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

        for (const auto& xn : doc.select_nodes("//variableDef"))
        {
            auto node = xn.node();
            std::string varID = node.attribute("varID").as_string();
            if (varID.empty()) continue;

            VarEntry e;
            e.units = node.attribute("units").as_string();

            auto iv = node.attribute("initialValue");
            e.minVal = node.attribute("minValue").as_double(e.minVal);
            e.maxVal = node.attribute("maxValue").as_double(e.maxVal);
            if (iv) e.value = std::clamp(iv.as_double(), e.minVal, e.maxVal);

            auto calc = node.child("calculation");
            if (calc)
            {
                e.isCalculated = true;
                auto math = calc.child("math");
                if (math) e.mathmlXml = nodeToStr(math);
            }

            // A calculated variable has a value once it is calculated.
            e.hasValue = !e.isCalculated && (iv || mode != DAVEMLImportMode::Strict);
            if (!iv && !e.isCalculated && mode == DAVEMLImportMode::Legacy)
                m_fallbacks.push_back({ DAVEMLSeverity::Warning, "variableDef", varID, "",
                    "has no value; read as zero until it is set" });
            m_vars[varID] = std::move(e);
        }

        // Initial evaluation pass for calculated outputs
        reeval(m_vars);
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
        reeval(m_vars);
    }

    bool DAVEMLReader::hasVar(const std::string& varID) const
    {
        return m_vars.contains(varID);
    }

    double DAVEMLReader::evalMathML(const std::string& xml) const
    {
        pugi::xml_document d;
        d.load_string(xml.c_str());
        return evalNode(d.first_child(), m_vars);
    }

} // namespace Aetherion::Serialization

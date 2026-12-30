// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include <Aetherion/Serialization/DAVEML/DAVEMLImport.h>

#include "DAVEMLXml.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <format>
#include <fstream>
#include <functional>
#include <initializer_list>
#include <iterator>
#include <limits>
#include <map>
#include <set>
#include <span>
#include <utility>

namespace Aetherion::Serialization {

    using namespace DAVEMLDetail;

    namespace {

        constexpr std::string_view kDavemlNamespace = "http://daveml.org/2010/DAVEML";
        constexpr std::string_view kMathmlNamespace = "http://www.w3.org/1998/Math/MathML";
        constexpr double kInf = std::numeric_limits<double>::infinity();

        // ── The profile: which children and attributes each element may have ─────
        // Metadata is accepted and not evaluated. Anything in neither list is
        // rejected, so a construct the evaluator would ignore cannot pass.

        struct ElementRule
        {
            std::string_view element;
            std::vector<std::string_view> children;    ///< evaluated
            std::vector<std::string_view> metadata;    ///< accepted, not evaluated
            std::vector<std::string_view> unsupported; ///< known to DAVE-ML, outside the profile
            std::vector<std::string_view> attributes;
        };

        const std::vector<ElementRule>& profile()
        {
            static const std::vector<ElementRule> kRules{
                { "DAVEfunc", { "variableDef", "breakpointDef", "griddedTableDef", "function", "checkData" },
                    { "fileHeader" }, { "ungriddedTableDef" }, { "xmlns" } },
                { "variableDef", { "calculation", "isInput" },
                    { "description", "provenance", "provenanceRef", "isOutput", "isStdAIAA", "uncertainty" },
                    { "isControl", "isDisturbance", "isState", "isStateDeriv" },
                    { "name", "varID", "units", "axisSystem", "sign", "alias", "symbol", "initialValue", "minValue",
                        "maxValue" } },
                { "calculation", { "math" }, {}, {}, {} },
                { "breakpointDef", { "bpVals" }, { "description" }, {}, { "name", "bpID", "units" } },
                { "griddedTableDef", { "breakpointRefs", "dataTable" },
                    { "description", "provenance", "provenanceRef", "uncertainty" }, {}, { "name", "gtID", "units" } },
                { "breakpointRefs", { "bpRef" }, {}, {}, {} },
                { "function", { "independentVarRef", "dependentVarRef", "functionDefn" },
                    { "description", "provenance", "provenanceRef" }, { "independentVarPts", "dependentVarPts" },
                    { "name" } },
                { "functionDefn", { "griddedTableDef", "griddedTableRef" }, {},
                    { "griddedTable", "ungriddedTable", "ungriddedTableDef", "ungriddedTableRef" }, { "name" } },
                { "independentVarRef", {}, {}, {}, { "varID", "min", "max", "extrapolate", "interpolate" } },
                { "dependentVarRef", {}, {}, {}, { "varID" } },
                { "griddedTableRef", {}, {}, {}, { "gtID" } },
                { "bpRef", {}, {}, {}, { "bpID" } },
                { "checkData", { "staticShot" }, { "description", "provenance", "provenanceRef" }, {}, {} },
            };
            return kRules;
        }

        bool contains(const std::vector<std::string_view>& list, std::string_view name)
        {
            return std::ranges::find(list, name) != list.end();
        }

        // ── Operators and the number of operands the evaluator accepts ───────────
        struct Operator
        {
            std::string_view name;
            std::size_t minArgs;
            std::size_t maxArgs;
            bool isComparison;
        };
        constexpr std::size_t kMany = std::numeric_limits<std::size_t>::max();
        constexpr std::array kOperators{
            Operator{ "times", 1, kMany, false }, Operator{ "plus", 1, kMany, false },
            Operator{ "minus", 1, 2, false }, Operator{ "divide", 2, 2, false },
            Operator{ "power", 2, 2, false }, Operator{ "abs", 1, 1, false },
            Operator{ "sqrt", 1, 1, false }, Operator{ "cos", 1, 1, false },
            Operator{ "sin", 1, 1, false }, Operator{ "tan", 1, 1, false },
            Operator{ "lt", 2, 2, true }, Operator{ "gt", 2, 2, true },
            Operator{ "leq", 2, 2, true }, Operator{ "geq", 2, 2, true },
            Operator{ "eq", 2, 2, true }
        };

        const Operator* findOperator(std::string_view name)
        {
            for (const auto& op : kOperators)
                if (op.name == name) return &op;
            return nullptr;
        }

        class Validator
        {
        public:
            Validator(const pugi::xml_document& doc, DAVEMLImportReport& report)
                : m_root(doc.document_element())
                , m_report(&report)
            {
            }

            void run()
            {
                if (!checkRoot()) return;
                collectVariables();
                collectBreakpoints();
                collectTables();
                for (const auto& f : m_root.children("function")) checkFunction(f);
                for (const auto& v : m_root.children("variableDef")) checkCalculation(v);
                for (const auto& c : m_root.children("checkData")) checkStructure(c);
                checkProducers();
                checkCycles();
            }

        private:
            struct Variable
            {
                bool isInput{ false };
                bool hasInitialValue{ false };
                std::vector<std::string> producers; ///< "calculation" or "function 'name'"
                std::vector<std::string> deps;
            };

            pugi::xml_node m_root;
            DAVEMLImportReport* m_report;
            std::map<std::string, Variable> m_vars;
            std::vector<std::string> m_order; ///< varIDs as declared
            std::map<std::string, std::vector<double>> m_bps;
            std::map<std::string, pugi::xml_node> m_tables; ///< top-level griddedTableDef by gtID
            std::set<std::string> m_tableIds;               ///< every gtID, inline ones included

            void add(DAVEMLSeverity s, std::string element, std::string id, std::string value, std::string reason)
            {
                m_report->diagnostics.push_back(
                    { s, std::move(element), std::move(id), std::move(value), std::move(reason) });
            }
            void error(std::string element, std::string id, std::string value, std::string reason)
            {
                add(DAVEMLSeverity::Error, std::move(element), std::move(id), std::move(value), std::move(reason));
            }

            bool checkRoot()
            {
                if (std::string_view(m_root.name()) != "DAVEfunc") {
                    error(m_root.name(), "", "", "the root element is not DAVEfunc");
                    return false;
                }
                const std::string ns = idOf(m_root, "xmlns");
                if (ns != kDavemlNamespace)
                    error("DAVEfunc", "", ns, std::format("the default namespace is not {}", kDavemlNamespace));
                const auto version = m_root.child("fileHeader").child("fileVersion");
                m_report->modelRevision = std::string(trim(version.child_value()));
                checkStructure(m_root);
                return true;
            }

            /// Children and attributes against the profile; no stray text.
            void checkStructure(const pugi::xml_node& node, const std::string& id = {})
            {
                const std::string name = node.name();
                const auto rule = std::ranges::find(profile(), name, &ElementRule::element);
                for (const auto& a : node.attributes())
                    if (!contains(rule->attributes, a.name()) && !std::string_view(a.name()).starts_with("xmlns:"))
                        error(name, id, a.value(), std::format("attribute '{}' is not in the profile", a.name()));
                for (const auto& c : node.children()) checkChild(*rule, c, id);
            }

            void checkChild(const ElementRule& rule, const pugi::xml_node& c, const std::string& id)
            {
                const std::string parent(rule.element);
                if (c.type() != pugi::node_element) {
                    if (!trim(c.value()).empty())
                        error(parent, id, std::string(trim(c.value())), "text where only elements are allowed");
                    return;
                }
                if (contains(rule.children, c.name()) || contains(rule.metadata, c.name())) return;
                const bool known = contains(rule.unsupported, c.name());
                error(parent, id, c.name(),
                    known ? "this construct is not supported by the profile" : "unknown child element");
            }

            std::optional<double> number(const pugi::xml_node& node, const char* attribute, const std::string& id)
            {
                const auto a = node.attribute(attribute);
                if (!a) return std::nullopt;
                const auto v = parseReal(a.value());
                if (!v) error(node.name(), id, a.value(), std::format("{} is not a finite number", attribute));
                return v;
            }

            /// The text of a leaf element. The parser joins text around a comment,
            /// but a child element or CDATA section splits it, and the evaluator
            /// reads the first run only.
            std::optional<std::string> leafText(const pugi::xml_node& node, const std::string& id)
            {
                const auto kids = node.children();
                const auto count = std::distance(kids.begin(), kids.end());
                if (count == 1 && node.first_child().type() == pugi::node_pcdata) return node.child_value();
                error(node.name(), id, "", count == 0 ? "is empty" : "must hold a single run of text");
                return std::nullopt;
            }

            std::optional<std::vector<double>> numberList(const pugi::xml_node& node, const std::string& id)
            {
                if (!node) return std::nullopt;
                const auto text = leafText(node, id);
                if (!text) return std::nullopt;
                std::vector<double> out;
                bool good = true;
                std::string_view rest = *text;
                constexpr std::string_view kSeparators = ", \t\n\r";
                while (true) {
                    const auto b = rest.find_first_not_of(kSeparators);
                    if (b == std::string_view::npos) break;
                    rest.remove_prefix(b);
                    const auto token = rest.substr(0, rest.find_first_of(kSeparators));
                    rest.remove_prefix(token.size());
                    if (const auto v = parseReal(token)) {
                        out.push_back(*v);
                    } else {
                        error(node.name(), id, std::string(token), "is not a finite number");
                        good = false;
                    }
                }
                if (!good) return std::nullopt;
                return out;
            }

            /// A required identifier, free of surrounding space, not seen before.
            template <class Container>
            bool newId(const pugi::xml_node& node, const char* attribute, const Container& seen, std::string& id)
            {
                id = idOf(node, attribute);
                if (id.empty() || trim(id) != id) {
                    error(node.name(), id, "", std::format("{} is missing or has surrounding space", attribute));
                    return false;
                }
                if (seen.contains(id)) {
                    error(node.name(), id, "", std::format("duplicate {}", attribute));
                    return false;
                }
                return true;
            }

            pugi::xml_node only(const pugi::xml_node& parent, const char* child, const std::string& id)
            {
                const auto range = parent.children(child);
                const auto n = std::distance(range.begin(), range.end());
                if (n != 1) error(parent.name(), id, "", std::format("needs exactly one <{}>, has {}", child, n));
                return n == 1 ? parent.child(child) : pugi::xml_node{};
            }

            // ── Declarations ─────────────────────────────────────────────────────
            void collectVariables()
            {
                for (const auto& node : m_root.children("variableDef")) {
                    std::string id;
                    if (!newId(node, "varID", m_vars, id)) continue;
                    checkStructure(node, id);
                    if (idOf(node, "units").empty()) error("variableDef", id, "", "units is missing");
                    Variable v;
                    v.isInput = static_cast<bool>(node.child("isInput"));
                    v.hasInitialValue = static_cast<bool>(node.attribute("initialValue"));
                    const auto initial = number(node, "initialValue", id);
                    const double lo = number(node, "minValue", id).value_or(-kInf);
                    const double hi = number(node, "maxValue", id).value_or(kInf);
                    if (lo > hi)
                        error("variableDef", id, std::format("[{}, {}]", lo, hi), "minValue is above maxValue");
                    else if (initial && (*initial < lo || *initial > hi))
                        add(DAVEMLSeverity::Warning, "variableDef", id, std::format("{}", *initial),
                            "initialValue lies outside minValue / maxValue and is held to them");
                    m_vars.emplace(id, std::move(v));
                    m_order.push_back(id);
                }
            }

            void collectBreakpoints()
            {
                for (const auto& node : m_root.children("breakpointDef")) {
                    std::string id;
                    if (!newId(node, "bpID", m_bps, id)) continue;
                    checkStructure(node, id);
                    const auto values = numberList(only(node, "bpVals", id), id);
                    auto& bp = m_bps[id]; // known even if its values are bad: reported once, here
                    if (!values) continue;
                    bp = *values;
                    if (bp.size() < 2)
                        error("breakpointDef", id, std::format("{}", bp.size()), "at least two breakpoints are needed");
                    const auto bad = std::ranges::adjacent_find(bp, std::ranges::greater_equal{});
                    if (bad != bp.end())
                        error("breakpointDef", id, std::format("{}, {}", *bad, *std::next(bad)),
                            "breakpoints are not strictly increasing");
                }
            }

            void collectTables()
            {
                for (const auto& node : m_root.children("griddedTableDef")) {
                    std::string id;
                    if (!newId(node, "gtID", m_tableIds, id)) continue;
                    m_tableIds.insert(id);
                    m_tables[id] = node;
                    checkTable(node, id);
                }
            }

            void checkTable(const pugi::xml_node& node, const std::string& id)
            {
                checkStructure(node, id);
                const auto refs = only(node, "breakpointRefs", id);
                const auto data = numberList(only(node, "dataTable", id), id);
                if (!refs) return;
                checkStructure(refs, id);
                std::size_t expected = 1;
                std::size_t rank = 0;
                for (const auto& r : refs.children("bpRef")) {
                    checkStructure(r, id);
                    ++rank;
                    const auto bp = m_bps.find(idOf(r, "bpID"));
                    if (bp == m_bps.end()) {
                        error("bpRef", id, idOf(r, "bpID"), "refers to a breakpointDef that is not defined");
                        return;
                    }
                    if (bp->second.empty()) return; // already reported
                    if (expected > std::numeric_limits<std::size_t>::max() / bp->second.size()) {
                        error("griddedTableDef", id, "", "the breakpoint grid is too large");
                        return;
                    }
                    expected *= bp->second.size();
                }
                if (rank == 0)
                    error("breakpointRefs", id, "", "names no breakpoints");
                else if (data && data->size() != expected)
                    error("dataTable", id, std::format("{}", data->size()),
                        std::format("the breakpoints need {} values", expected));
            }

            // ── Functions ────────────────────────────────────────────────────────
            void checkFunction(const pugi::xml_node& node)
            {
                const std::string name = idOf(node, "name");
                checkStructure(node, name);
                std::vector<std::string> inputs;
                std::vector<pugi::xml_node> axes;
                for (const auto& r : node.children("independentVarRef")) {
                    checkIndependent(r, name);
                    inputs.push_back(idOf(r, "varID"));
                    axes.push_back(r);
                }
                const auto table = tableOf(only(node, "functionDefn", name), name);
                if (table) checkAxes(table, axes, name);

                const auto dep = only(node, "dependentVarRef", name);
                if (!dep) return;
                checkStructure(dep, name);
                const auto v = m_vars.find(idOf(dep, "varID"));
                if (v == m_vars.end()) {
                    error("dependentVarRef", name, idOf(dep, "varID"), "refers to a variableDef that is not defined");
                    return;
                }
                v->second.producers.push_back(std::format("function '{}'", name));
                v->second.deps.insert(v->second.deps.end(), inputs.begin(), inputs.end());
            }

            void checkIndependent(const pugi::xml_node& node, const std::string& name)
            {
                checkStructure(node, name);
                const std::string id = idOf(node, "varID");
                if (!m_vars.contains(id))
                    error("independentVarRef", name, id, "refers to a variableDef that is not defined");
                const std::string ex = node.attribute("extrapolate").as_string("neither");
                if (ex != "neither" && ex != "min" && ex != "max" && ex != "both")
                    error("independentVarRef", name, ex, "extrapolate must be neither, min, max or both");
                const std::string mode = node.attribute("interpolate").as_string("linear");
                if (mode != "linear")
                    error("independentVarRef", name, mode, "only interpolate=\"linear\" is supported by the profile");
            }

            pugi::xml_node tableOf(const pugi::xml_node& defn, const std::string& name)
            {
                if (!defn) return {};
                checkStructure(defn, name);
                const auto kids = elementsOf(defn);
                if (kids.size() != 1) {
                    error("functionDefn", name, std::format("{}", kids.size()), "needs exactly one table");
                    return {};
                }
                const auto& table = kids.front();
                if (std::string_view(table.name()) == "griddedTableRef") {
                    checkStructure(table, name);
                    const auto it = m_tables.find(idOf(table, "gtID"));
                    if (it != m_tables.end()) return it->second;
                    error("griddedTableRef", name, idOf(table, "gtID"),
                        "refers to a griddedTableDef that is not defined");
                    return {};
                }
                if (std::string_view(table.name()) != "griddedTableDef") return {}; // already reported
                std::string id = name;
                if (table.attribute("gtID")) {
                    if (!newId(table, "gtID", m_tableIds, id)) return {};
                    m_tableIds.insert(id);
                }
                checkTable(table, id);
                return table;
            }

            /// Number of axes, and per axis the range left by min / max and extrapolate.
            void checkAxes(const pugi::xml_node& table, const std::vector<pugi::xml_node>& axes,
                const std::string& name)
            {
                std::vector<std::string> bpIds;
                for (const auto& r : table.child("breakpointRefs").children("bpRef")) bpIds.push_back(idOf(r, "bpID"));
                if (axes.size() != bpIds.size()) {
                    error("function", name, std::format("{}", axes.size()),
                        std::format("the table has {} axes; independentVarRef must match", bpIds.size()));
                    return;
                }
                for (std::size_t d = 0; d < axes.size(); ++d) {
                    double lo = number(axes[d], "min", name).value_or(-kInf);
                    double hi = number(axes[d], "max", name).value_or(kInf);
                    const auto bp = m_bps.find(bpIds[d]);
                    if (bp == m_bps.end() || bp->second.empty()) continue;
                    const std::string ex = axes[d].attribute("extrapolate").as_string("neither");
                    if (ex != "min" && ex != "both") lo = std::max(lo, bp->second.front());
                    if (ex != "max" && ex != "both") hi = std::min(hi, bp->second.back());
                    if (lo > hi)
                        error("independentVarRef", name, idOf(axes[d], "varID"), "min / max leave no usable range");
                }
            }

            // ── Expressions ──────────────────────────────────────────────────────
            // Every branch is walked, selected at run time or not.
            enum class Kind : std::uint8_t
            {
                Real,
                Truth
            };

            void checkCalculation(const pugi::xml_node& variable)
            {
                const auto calc = variable.child("calculation");
                const std::string id = idOf(variable, "varID");
                const auto it = m_vars.find(id);
                if (!calc || it == m_vars.end()) return;
                only(variable, "calculation", id);
                it->second.producers.emplace_back("calculation");
                checkStructure(calc, id);
                const auto math = only(calc, "math", id);
                if (!math) return;
                if (idOf(math, "xmlns") != kMathmlNamespace)
                    error("math", id, idOf(math, "xmlns"), std::format("the namespace is not {}", kMathmlNamespace));
                const auto body = elementsOf(math);
                if (body.size() != 1) {
                    error("math", id, std::format("{}", body.size()), "needs exactly one expression");
                    return;
                }
                expectReal(body.front(), it->second.deps, id);
            }

            void expectReal(const pugi::xml_node& node, std::vector<std::string>& deps, const std::string& id)
            {
                if (checkExpression(node, deps, id) != Kind::Real)
                    error(node.name(), id, "", "a comparison is used as a number");
            }

            Kind checkExpression(const pugi::xml_node& node, std::vector<std::string>& deps, const std::string& id)
            {
                const std::string_view tag = node.name();
                if (tag == "cn") {
                    checkNumberLeaf(node, id);
                } else if (tag == "ci") {
                    const auto text = leafText(node, id);
                    if (!text) return Kind::Real;
                    std::string ref(trim(*text));
                    if (m_vars.contains(ref))
                        deps.push_back(std::move(ref));
                    else
                        error("ci", id, ref, "refers to a variableDef that is not defined");
                } else if (tag == "apply") {
                    return checkApply(node, deps, id);
                } else if (tag == "piecewise") {
                    checkPiecewise(node, deps, id);
                } else {
                    error("math", id, std::string(tag), "unknown MathML element");
                }
                return Kind::Real;
            }

            void checkNumberLeaf(const pugi::xml_node& node, const std::string& id)
            {
                const std::string type = node.attribute("type").as_string("real");
                if (type != "real" && type != "integer") error("cn", id, type, "this number type is not supported");
                if (node.attribute("base")) error("cn", id, node.attribute("base").value(), "base is not supported");
                const auto text = leafText(node, id);
                if (text && !parseReal(*text)) error("cn", id, std::string(trim(*text)), "is not a finite number");
            }

            Kind checkApply(const pugi::xml_node& node, std::vector<std::string>& deps, const std::string& id)
            {
                const auto kids = elementsOf(node);
                if (kids.empty()) {
                    error("apply", id, "", "is empty");
                    return Kind::Real;
                }
                const auto& op = kids.front();
                const std::span operands(kids.begin() + 1, kids.end());
                if (std::string_view(op.name()) == "piecewise") { // written as <apply><piecewise>...
                    if (!operands.empty()) error("apply", id, "piecewise", "takes no operands");
                    checkPiecewise(op, deps, id);
                    return Kind::Real;
                }
                for (const auto& n : operands) expectReal(n, deps, id);

                Operator rule{ "atan2", 2, 2, false };
                std::string name = op.name();
                bool known = false;
                if (name == "csymbol") {
                    name = std::string(trim(op.child_value()));
                    known = name == rule.name;
                } else if (const Operator* const found = findOperator(name)) {
                    rule = *found;
                    known = true;
                }
                if (!known) {
                    error("apply", id, name, "unknown operator");
                    return Kind::Real;
                }
                if (operands.size() < rule.minArgs || operands.size() > rule.maxArgs)
                    error("apply", id, name, std::format("wrong number of operands: {}", operands.size()));
                return rule.isComparison ? Kind::Truth : Kind::Real;
            }

            void checkPiecewise(const pugi::xml_node& node, std::vector<std::string>& deps, const std::string& id)
            {
                const auto kids = elementsOf(node);
                // Without <otherwise> the value is undefined where no piece holds; the evaluator would return zero.
                if (kids.empty() || std::string_view(kids.back().name()) != "otherwise")
                    error("piecewise", id, "", "must end with <otherwise>");
                for (std::size_t k = 0; k < kids.size(); ++k) {
                    const auto parts = elementsOf(kids[k]);
                    const std::string name = kids[k].name();
                    const bool isLast = k + 1 == kids.size();
                    if (name == "piece" && parts.size() == 2) {
                        expectReal(parts[0], deps, id);
                        if (checkExpression(parts[1], deps, id) != Kind::Truth)
                            error("piece", id, parts[1].name(), "the condition is not a comparison");
                    } else if (name == "otherwise" && parts.size() == 1 && isLast) {
                        expectReal(parts[0], deps, id);
                    } else {
                        error("piecewise", id, name,
                            "expected <piece> with a value and a condition, or a final <otherwise>");
                    }
                }
            }

            // ── The graph ────────────────────────────────────────────────────────
            void checkProducers()
            {
                for (const auto& id : m_order) {
                    const auto& v = m_vars.at(id);
                    std::string all;
                    for (const auto& p : v.producers) all += (all.empty() ? "" : ", ") + p;
                    if (v.producers.size() > 1) error("variableDef", id, all, "more than one producer");
                    if (v.isInput && !v.producers.empty()) error("variableDef", id, all, "an input is also computed");
                    if (!v.isInput && v.producers.empty() && !v.hasInitialValue)
                        add(DAVEMLSeverity::Warning, "variableDef", id, "",
                            "has no value, producer or isInput; treated as a required input");
                }
            }

            /// Depth-first in declaration order, so the reported path is the same on every run.
            void checkCycles()
            {
                std::map<std::string, int> state; // 0 new, 1 on the path, 2 done
                std::vector<std::pair<std::string, std::size_t>> path;
                for (const auto& start : m_order) {
                    if (state[start] != 0) continue;
                    state[start] = 1;
                    path.emplace_back(start, 0);
                    while (!path.empty()) {
                        const std::string id = path.back().first;
                        const auto& deps = m_vars.at(id).deps;
                        if (path.back().second == deps.size()) {
                            state[id] = 2;
                            path.pop_back();
                            continue;
                        }
                        const std::string next = deps[path.back().second++];
                        if (!m_vars.contains(next) || state[next] == 2) continue;
                        if (state[next] == 1) {
                            reportCycle(path, next);
                            continue;
                        }
                        state[next] = 1;
                        path.emplace_back(next, 0);
                    }
                }
            }

            void reportCycle(const std::vector<std::pair<std::string, std::size_t>>& path, const std::string& to)
            {
                std::string text;
                auto it = std::ranges::find(path, to, &std::pair<std::string, std::size_t>::first);
                for (; it != path.end(); ++it)
                    text += it->first + " -> ";
                error("variableDef", to, text + to, "the variable depends on itself");
            }
        };

        std::string fingerprintOf(const std::string& bytes)
        {
            std::uint64_t h = 14695981039346656037ULL;
            for (const char c : bytes) {
                h ^= static_cast<unsigned char>(c);
                h *= 1099511628211ULL;
            }
            return std::format("fnv1a64:{:016x}", h);
        }

    } // namespace

    bool DAVEMLImportReport::ok() const noexcept
    {
        return std::ranges::none_of(diagnostics, [](const auto& d) { return d.severity == DAVEMLSeverity::Error; });
    }

    std::string DAVEMLImportReport::format() const
    {
        std::string out = std::format("{} (profile {}, {})", file, profile, fingerprint);
        for (const auto& d : diagnostics) {
            out += std::format("\n  {}: <{}>", d.severity == DAVEMLSeverity::Error ? "error" : "warning", d.element);
            if (!d.identifier.empty()) out += std::format(" '{}'", d.identifier);
            out += ": " + d.reason;
            if (!d.value.empty()) out += std::format(" (\"{}\")", d.value);
        }
        return out;
    }

    DAVEMLImportError::DAVEMLImportError(DAVEMLImportReport report)
        : std::runtime_error("DAVE-ML import rejected " + report.format())
        , m_report(std::move(report))
    {
    }

    DAVEMLImportReport ValidateDAVEML(const std::string& path)
    {
        DAVEMLImportReport report;
        report.file = path;
        std::ifstream in(path, std::ios::binary);
        if (!in) {
            report.diagnostics.push_back({ DAVEMLSeverity::Error, "file", "", path, "cannot be opened" });
            return report;
        }
        const std::string bytes{ std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>() };
        report.fingerprint = fingerprintOf(bytes);

        pugi::xml_document doc;
        const auto parsed = doc.load_buffer(bytes.data(), bytes.size());
        if (!parsed) {
            report.diagnostics.push_back({ DAVEMLSeverity::Error, "file", "", std::format("offset {}", parsed.offset),
                std::string("is not well-formed XML: ") + parsed.description() });
            return report;
        }
        Validator(doc, report).run();
        return report;
    }

} // namespace Aetherion::Serialization

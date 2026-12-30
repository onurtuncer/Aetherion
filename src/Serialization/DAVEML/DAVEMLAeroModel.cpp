// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include <Aetherion/Serialization/DAVEML/DAVEMLAeroModel.h>

#include <Aetherion/Math/Trace.h>
#include <Aetherion/Config.h>
#include <Aetherion/Math/Scalar.h>

#include "DAVEMLUnits.h"

#include <pugixml.hpp>

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <format>
#include <limits>
#include <memory>
#include <queue>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <unordered_set>

namespace Aetherion::Serialization {

    // =============================================================================
    // XML helpers
    // =============================================================================

    static std::string nodeToStr(const pugi::xml_node& n)
    {
        std::ostringstream oss;
        n.print(oss);
        return oss.str();
    }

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
    // Limits (AD-safe)
    // =============================================================================

    // Hold x to [lo, hi]; an infinite bound is no bound. For AD the clamp is a
    // CondExp, which records no comparison: a tape stays valid across a limit and
    // simply holds the value (and a zero derivative) beyond it.
    template <class S>
    static S clampToLimits(S x, double lo, double hi)
    {
        if constexpr (std::is_same_v<S, double>) {
            if (x < lo) x = lo;
            if (x > hi) x = hi;
        } else {
            if (lo > -std::numeric_limits<double>::infinity()) x = ::Aetherion::Math::condexp_lt(x, S(lo), S(lo), x);
            if (hi < std::numeric_limits<double>::infinity()) x = ::Aetherion::Math::condexp_gt(x, S(hi), S(hi), x);
        }
        return x;
    }

    // =============================================================================
    // MathML node evaluator (templated, AD-safe)
    // =============================================================================

    template <class S>
    static S evalNode(const pugi::xml_node& node,
        const std::unordered_map<std::string, S>& vars);

    // Branching (comparisons, piecewise conditions, table-segment selection) is
    // done on S itself. For S = double that is an ordinary comparison. For
    // S = CppAD::AD<double> the comparison is evaluated on the current values AND
    // recorded on the tape, so that a later ADFun::Forward(0, x) at a point where
    // it would go the other way reports it through compare_change_number(): the
    // tape's branch is then known to be stale and the caller re-records. (Reducing
    // the operand to a double with CppAD::Value(Var2Par(.)) recorded nothing, and
    // a tape kept across a breakpoint or a piecewise boundary silently evaluated
    // the other region's expression -- pre-DOI audit finding F01.) The value of a
    // recorded comparison does not depend on the comparison being recorded, so
    // the double and AD paths agree wherever the tape is valid.

    // ── Arithmetic: times / plus / minus / divide / power ──────────────────────
    template <class S>
    static S evalArithmeticOp(const std::string& opName,
        const std::vector<pugi::xml_node>& operands,
        const std::unordered_map<std::string, S>& vars)
    {
        if (opName == "times") {
            S r = S(1.0);
            for (const auto& n : operands) r *= evalNode<S>(n, vars);
            return r;
        }
        if (opName == "plus") {
            S r = S(0.0);
            for (const auto& n : operands) r += evalNode<S>(n, vars);
            return r;
        }
        if (opName == "minus" && operands.size() == 1)
            return -evalNode<S>(operands[0], vars);
        if (opName == "minus" && operands.size() == 2)
            return evalNode<S>(operands[0], vars) - evalNode<S>(operands[1], vars);
        if (opName == "divide" && operands.size() == 2)
            return evalNode<S>(operands[0], vars) / evalNode<S>(operands[1], vars);
        if (opName == "power" && operands.size() == 2) {
            using std::pow;
            return pow(evalNode<S>(operands[0], vars), evalNode<S>(operands[1], vars));
        }
        throw std::runtime_error(
            "DAVEMLAeroModel MathML: unsupported operator <" + opName + ">");
    }

    // ── Unary math functions: abs / cos / sin / tan / sqrt ──────────────────────
    template <class S>
    static S evalUnaryMathOp(const std::string& opName,
        const std::vector<pugi::xml_node>& operands,
        const std::unordered_map<std::string, S>& vars)
    {
        S x = evalNode<S>(operands[0], vars);
        using std::abs;
        using std::cos;
        using std::sin;
        using std::tan;
        using std::sqrt;
        if (opName == "abs") return abs(x);
        if (opName == "cos") return cos(x);
        if (opName == "sin") return sin(x);
        if (opName == "tan") return tan(x);
        return sqrt(x); // opName == "sqrt"
    }

    static bool isUnaryMathOp(const std::string& opName)
    {
        return opName == "abs" || opName == "cos" || opName == "sin" || opName == "tan" || opName == "sqrt";
    }

    // ── csymbol — DAVE-ML named functions (e.g. atan2) ──────────────────────────
    // Syntax: <apply><csymbol ...>atan2</csymbol><ci>y</ci><ci>x</ci></apply>
    template <class S>
    static S evalCsymbolOp(const pugi::xml_node& op,
        const std::vector<pugi::xml_node>& operands,
        const std::unordered_map<std::string, S>& vars)
    {
        const std::string fnName = trimWS(op.child_value());
        if (fnName == "atan2" && operands.size() == 2) {
            using std::atan2;
            return atan2(evalNode<S>(operands[0], vars), evalNode<S>(operands[1], vars));
        }
        throw std::runtime_error(
            "DAVEMLAeroModel MathML: unsupported csymbol '" + fnName + "'");
    }

    // ── Comparisons (return S(1) for true, S(0) for false) ──────────────────────
    // Used as piecewise conditions. The comparison is made on S so that CppAD
    // records it (see the note above evalNode).
    template <class S>
    static S evalComparisonOp(const std::string& opName,
        const std::vector<pugi::xml_node>& operands,
        const std::unordered_map<std::string, S>& vars)
    {
        const S lhs = evalNode<S>(operands[0], vars);
        const S rhs = evalNode<S>(operands[1], vars);
        bool cond = false;
        if (opName == "lt")
            cond = (lhs < rhs);
        else if (opName == "gt")
            cond = (lhs > rhs);
        else if (opName == "leq")
            cond = (lhs <= rhs);
        else if (opName == "geq")
            cond = (lhs >= rhs);
        else
            cond = (lhs == rhs); // "eq"
        return cond ? S(1.0) : S(0.0);
    }

    static bool isComparisonOp(const std::string& opName)
    {
        return opName == "lt" || opName == "gt" || opName == "leq" || opName == "geq" || opName == "eq";
    }

    template <class S>
    static S evalApplyNode(const pugi::xml_node& node,
        const std::unordered_map<std::string, S>& vars)
    {
        auto op = node.first_child();
        std::string opName = op.name();

        // Collect operand subtrees (skip operator element)
        std::vector<pugi::xml_node> operands;
        for (auto c = op.next_sibling(); c; c = c.next_sibling())
            operands.push_back(c);

        if (opName == "times" || opName == "plus" || opName == "minus" || opName == "divide" || opName == "power")
            return evalArithmeticOp<S>(opName, operands, vars);

        if (isUnaryMathOp(opName) && operands.size() == 1)
            return evalUnaryMathOp<S>(opName, operands, vars);

        if (opName == "csymbol")
            return evalCsymbolOp<S>(op, operands, vars);

        if (isComparisonOp(opName) && operands.size() == 2)
            return evalComparisonOp<S>(opName, operands, vars);

        // <apply><piecewise>...</piecewise></apply> — piecewise is the whole apply
        if (opName == "piecewise")
            return evalNode<S>(op, vars);

        throw std::runtime_error(
            "DAVEMLAeroModel MathML: unsupported operator <" + opName + ">");
    }

    template <class S>
    static S evalPiecewiseNode(const pugi::xml_node& node,
        const std::unordered_map<std::string, S>& vars)
    {
        S result = S(0.0);
        bool matched = false;
        for (auto child = node.first_child(); child; child = child.next_sibling()) {
            std::string cn = child.name();
            if (cn == "piece") {
                auto val = child.first_child();                            // expression
                auto cond = val.next_sibling();                            // condition
                const bool condTrue = (evalNode<S>(cond, vars) != S(0.0)); // recorded for AD
                if (condTrue && !matched) {
                    result = evalNode<S>(val, vars);
                    matched = true;
                }
            } else if (cn == "otherwise" && !matched) {
                result = evalNode<S>(child.first_child(), vars);
                matched = true;
            }
        }
        return result;
    }

    template <class S>
    static S evalNode(const pugi::xml_node& node,
        const std::unordered_map<std::string, S>& vars)
    {
        std::string tag = node.name();

        if (tag == "math") return evalNode<S>(node.first_child(), vars);
        if (tag == "cn") return S(std::stod(node.child_value()));
        if (tag == "apply") return evalApplyNode<S>(node, vars);
        if (tag == "piecewise") return evalPiecewiseNode<S>(node, vars);

        if (tag == "ci") {
            const std::string id = trimWS(node.child_value());
            auto it = vars.find(id);
            if (it == vars.end())
                throw std::runtime_error("DAVEMLAeroModel MathML: unknown var '" + id + "'");
            return it->second;
        }

        throw std::runtime_error(
            "DAVEMLAeroModel MathML: unexpected element <" + tag + ">");
    }

    // =============================================================================
    // N-D linear interpolation (AD-safe)
    // =============================================================================

    template <class S>
    static S ndInterp(const std::vector<double>& data,
        const std::vector<std::size_t>& dims,
        const std::vector<const std::vector<double>*>& bps,
        const std::vector<double>& lo,
        const std::vector<double>& hi,
        const std::vector<S>& inputs)
    {
        std::size_t ndim = dims.size();
        assert(inputs.size() == ndim);

        // For each dimension find the segment index and the weight. The input is
        // first held to the table's [lo, hi] (independentVarRef min / max and
        // extrapolate, fixed at load): by default that is the breakpoint range,
        // so past an edge the edge value is returned; where extrapolation is
        // allowed the edge segment's line continues. The clamp is a CondExp and
        // records nothing. The segment search compares the S input with the
        // breakpoints, so for AD every comparison is recorded and a later
        // evaluation in another segment is reported by compare_change_number();
        // the index itself is a constant of the tape, as it must be.
        std::vector<std::size_t> idx(ndim);
        std::vector<S> wt(ndim);

        for (std::size_t d = 0; d < ndim; ++d) {
            const auto& bp = *bps[d];
            assert(bp.size() >= 2); // checked when the table was loaded
            const S x = clampToLimits<S>(inputs[d], lo[d], hi[d]);
            const std::size_t last = bp.size() - 2; // index of the last segment

            // One comparison per breakpoint passed: below the table the first
            // one already fails and segment 0 is used, above it the loop runs to
            // the last segment. Points in the same segment record the same
            // comparison results, so no spurious change is reported.
            std::size_t i = 0;
            while (i < last && !(x < S(bp[i + 1]))) ++i; // x >= bp[i+1]: next segment
            idx[d] = i;

            const double span = bp[i + 1] - bp[i];
            wt[d] = (span > 0.0) ? (x - S(bp[i])) / S(span) : S(0.0);
        }

        // N-D bilinear interpolation: iterate over 2^ndim vertices
        S result = S(0.0);
        std::size_t nvert = 1U << ndim;
        for (std::size_t v = 0; v < nvert; ++v)
        {
            // Linear index into the data table for this vertex
            std::size_t linearIdx = 0;
            S weight = S(1.0);
            std::size_t stride = 1;
            for (int d = (int)ndim - 1; d >= 0; --d) {
                std::size_t corner = (v >> d) & 1U;
                linearIdx += (idx[d] + corner) * stride;
                weight *= corner ? wt[d] : (S(1.0) - wt[d]);
                stride *= dims[d];
            }
            result += weight * S(data[linearIdx]);
        }
        return result;
    }

    // =============================================================================
    // DAVEMLAeroModel — construction helpers
    // =============================================================================

    namespace {

        // Per-variable metadata collected while walking the DAVE-ML XML tree, prior
        // to topological sorting and EvalStep construction.
        struct VarInfo
        {
            bool isInput{ false };
            bool isConst{ false };
            double constVal{ 0.0 };
            std::string units;
            std::string mathmlXml; // non-empty if calculated
            std::set<std::string> deps;
            bool hasMinMax{ false };
            double minVal{ -std::numeric_limits<double>::infinity() };
            double maxVal{ std::numeric_limits<double>::infinity() };
        };
        using VarInfoMap = std::unordered_map<std::string, VarInfo>;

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

    static void parseBreakpointDefs(
        const pugi::xml_document& doc,
        std::unordered_map<std::string, DAVEMLAeroModel::BpVec>& bps)
    {
        for (const auto& xn : doc.select_nodes("//breakpointDef")) {
            auto node = xn.node();
            std::string bpID = node.attribute("bpID").as_string();
            if (bpID.empty()) continue;
            auto bpVals = node.child("bpVals");
            if (bpVals)
                bps[bpID] = parseDoubles(bpVals.child_value());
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
                    vi.mathmlXml = nodeToStr(math);
                    collectCiDeps(math, vi.deps);
                }
            }
            info[varID] = std::move(vi);
        }
    }

    // Parse <function>/<griddedTableDef> (inline or via <griddedTableRef>) into
    // gridded lookup tables, and register each table's output as a variableDef
    // depending on its input vars.
    static void parseFunctionTables(
        const pugi::xml_document& doc,
        const std::unordered_map<std::string, pugi::xml_node>& topLevelTableDefs,
        const std::unordered_map<std::string, DAVEMLAeroModel::BpVec>& bps,
        std::unordered_map<std::string, DAVEMLAeroModel::GridTable>& tables,
        VarInfoMap& info)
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

            DAVEMLAeroModel::GridTable gt;
            gt.inputVarIDs = inputVarIDs;

            for (const auto& bpref : gdef.select_nodes("breakpointRefs/bpRef"))
                gt.bpIDs.emplace_back(bpref.node().attribute("bpID").as_string());

            auto dtNode = gdef.child("dataTable");
            if (dtNode) gt.data = parseDoubles(dtNode.child_value());

            // Check the table against its breakpoints now, naming what is wrong.
            // Evaluation indexes the data by the breakpoint grid, so a dataTable
            // shorter than the grid was read past its end (second pre-DOI audit,
            // finding N04), and the asserts that stood for this are gone in a
            // Release build.
            if (gt.bpIDs.size() != gt.inputVarIDs.size())
                throw std::runtime_error(std::format("{} has {} independentVarRef(s) but {} bpRef(s)", where,
                    gt.inputVarIDs.size(), gt.bpIDs.size()));
            if (gt.bpIDs.empty())
                throw std::runtime_error(where + " has no breakpoints");

            std::size_t expected = 1;
            for (const auto& bpID : gt.bpIDs) {
                auto it = bps.find(bpID);
                if (it == bps.end())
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
                gt.dims.push_back(bp.size());
            }
            if (gt.data.size() != expected)
                throw std::runtime_error(std::format(
                    "{}: dataTable has {} value(s), the breakpoints need {}", where, gt.data.size(), expected));

            // The range each input is held to before the segment search: the
            // breakpoint range, unless extrapolation is allowed on that side, and
            // the min / max attributes in any case -- "the more limiting of", as
            // Janus puts it. The attributes used to be read and ignored (second
            // pre-DOI audit, finding N03).
            for (std::size_t d = 0; d < gt.dims.size(); ++d) {
                const auto& bp = bps.at(gt.bpIDs[d]);
                double lo = ivMin[d];
                double hi = ivMax[d];
                if (!extrapBelow[d]) lo = std::max(lo, bp.front());
                if (!extrapAbove[d]) hi = std::min(hi, bp.back());
                if (lo > hi)
                    throw std::runtime_error(
                        std::format("{}: independentVarRef '{}' has min > max", where, gt.inputVarIDs[d]));
                gt.lo.push_back(lo);
                gt.hi.push_back(hi);
            }

            tables[depVarID] = std::move(gt);

            // Register this var in info if not already there, with deps on inputs
            if (!info.contains(depVarID)) info[depVarID] = {};
            for (const auto& iv : inputVarIDs)
                info[depVarID].deps.insert(iv);
        }
    }

    // Topological sort of the variable dependency graph (Kahn's algorithm).
    // Any remaining nodes after a cycle or unreachable state are appended in
    // arbitrary order so construction never fails outright on malformed input.
    static std::vector<std::string> topoSortVars(const VarInfoMap& info)
    {
        std::unordered_map<std::string, int> inDeg;
        for (const auto& [id, vi] : info) {
            if (!inDeg.contains(id)) inDeg[id] = 0;
            for (const auto& dep : vi.deps)
                if (info.contains(dep)) inDeg[dep]; // ensure dep exists
        }
        // Build reverse adj: dep → set of vars that need dep
        std::unordered_map<std::string, std::vector<std::string>> rdeps;
        for (const auto& [id, vi] : info) {
            for (const auto& dep : vi.deps) {
                rdeps[dep].push_back(id);
                inDeg[id]; // ensure exists
            }
        }
        // Count real in-degrees
        for (const auto& [id, vi] : info) inDeg[id] = 0;
        for (const auto& [id, vi] : info)
            for (const auto& dep : vi.deps)
                if (info.contains(dep)) inDeg[id]++;

        std::queue<std::string> ready;
        for (const auto& [id, deg] : inDeg)
            if (deg == 0 && info.contains(id)) ready.push(id);

        std::vector<std::string> sorted;
        while (!ready.empty()) {
            auto id = ready.front();
            ready.pop();
            sorted.push_back(id);
            for (const auto& rdep : rdeps[id]) {
                if (--inDeg[rdep] == 0) ready.push(rdep);
            }
        }
        // Any remaining (cycle or unreachable) — append in arbitrary order
        for (const auto& [id, vi] : info)
            if (inDeg.contains(id) && inDeg[id] > 0) sorted.push_back(id);

        return sorted;
    }

    // Build the topologically-sorted EvalStep list consumed by evaluate<S>().
    static std::vector<DAVEMLAeroModel::EvalStep> buildEvalSteps(
        const std::vector<std::string>& sorted,
        const VarInfoMap& info,
        const std::unordered_map<std::string, DAVEMLAeroModel::GridTable>& tables)
    {
        std::vector<DAVEMLAeroModel::EvalStep> steps;
        steps.reserve(sorted.size());
        for (const auto& id : sorted) {
            auto it = info.find(id);
            if (it == info.end()) continue;
            const auto& vi = it->second;
            DAVEMLAeroModel::EvalStep step;
            step.varID = id;
            step.units = vi.units;
            step.isInput = vi.isInput;
            step.isConst = vi.isConst;
            step.constVal = vi.constVal;
            step.isTable = tables.contains(id);
            step.mathmlXml = vi.mathmlXml;
            step.hasMinMax = vi.hasMinMax;
            step.minVal = vi.minVal;
            step.maxVal = vi.maxVal;
            steps.emplace_back(std::move(step));
        }
        return steps;
    }

    // =============================================================================
    // DAVEMLAeroModel — construction
    // =============================================================================

    // One parsed document per evaluation step; null where the step has no
    // calculation. Each is the document evalMathMLStr() builds from the same
    // string, so walking it evaluates the same operations in the same order.
    struct DAVEMLAeroModel::ParsedMath
    {
        std::vector<std::unique_ptr<pugi::xml_document>> docs;
    };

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

        auto topLevelTableDefs = collectTopLevelTableDefs(doc);
        parseBreakpointDefs(doc, m_bps);

        VarInfoMap info;
        parseVariableDefs(doc, info, m_srefFt2, m_cbarFt, m_bspanFt);
        parseFunctionTables(doc, topLevelTableDefs, m_bps, m_tables, info);

        auto sorted = topoSortVars(info);
        m_steps = buildEvalSteps(sorted, info, m_tables);

        auto math = std::make_shared<ParsedMath>();
        math->docs.resize(m_steps.size());
        for (std::size_t k = 0; k < m_steps.size(); ++k) {
            if (m_steps[k].mathmlXml.empty()) continue;
            math->docs[k] = std::make_unique<pugi::xml_document>();
            math->docs[k]->load_string(m_steps[k].mathmlXml.c_str());
        }
        m_math = std::move(math);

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
            const auto step = std::ranges::find(m_steps, id, &EvalStep::varID);
            if (step == m_steps.end()) {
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

        for (const auto& step : m_steps) {
            const bool hasValue = step.isTable || step.isConst || !step.mathmlXml.empty();
            if (hasValue || std::ranges::find(inputs, step.varID, &DAVEMLPort::varID) != inputs.end()) continue;
            report.diagnostics.push_back({ severity, "variableDef", step.varID, "",
                std::format("the file needs this input, which {} does not supply", adapter) });
            binding.zeroInputs.push_back(step.varID);
        }

        if (!report.ok()) throw DAVEMLImportError(std::move(report));
        binding.fallbacks = std::move(report.diagnostics);
        return binding;
    }

    template <class S>
    void DAVEMLAeroModel::evaluateStep(std::size_t k, std::unordered_map<std::string, S>& vars) const
    {
        const auto& step = m_steps[k];
        const auto& id = step.varID;
        if (step.isInput && vars.contains(id)) {
            // A supplied input is kept as supplied, within its variableDef
            // minValue / maxValue; the limits used to apply to computed
            // variables only (second pre-DOI audit, finding N03).
            if (step.hasMinMax) vars[id] = clampToLimits<S>(vars[id], step.minVal, step.maxVal);
            return;
        }

        // Table > MathML calc > const initialValue (table overrides default)
        if (step.isTable)
            vars[id] = interpolate<S>(m_tables.at(id), vars);
        else if (!step.mathmlXml.empty())
            vars[id] = evalNode<S>(m_math->docs[k]->first_child(), vars);
        else if (step.isConst)
            vars[id] = S(step.constVal);
        if (!vars.contains(id)) {
            if (m_mode != DAVEMLImportMode::Unchecked)
                throw std::runtime_error(
                    std::format("DAVEMLAeroModel: input '{}' was not supplied and has no initialValue", id));
            vars[id] = S(0.0);
        }

        if (step.hasMinMax) vars[id] = clampToLimits<S>(vars[id], step.minVal, step.maxVal);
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

        std::unordered_map<std::string, S> vars;
        vars.reserve(m_steps.size() + 16);
        for (const auto& id : m_aeroZeroInputs) vars[id] = S(0.0);

        // Seed inputs (DAVE-ML standard variable names from the aero file)
        vars["vt"] = in.vt_fps;
        vars["alpha"] = in.alpha_deg;
        vars["beta"] = in.beta_deg;
        vars["p"] = in.p_rps;
        vars["q"] = in.q_rps;
        vars["r"] = in.r_rps;
        vars["el"] = in.el_deg;
        vars["ail"] = in.ail_deg;
        vars["rdr"] = in.rdr_deg;

        // Evaluate each step in topological order
        for (std::size_t k = 0; k < m_steps.size(); ++k) evaluateStep<S>(k, vars);

        Outputs<S> out;
        auto get = [&](const char* id) -> S {
            auto it = vars.find(id);
            return it != vars.end() ? it->second : S(0.0); // bound at load; zero in legacy or unchecked mode
        };
        out.cx = get("cx");
        out.cy = get("cy");
        out.cz = get("cz");
        out.cl = get("cl");
        out.cm = get("cm");
        out.cn = get("cn");
        return out;
    }

    // =============================================================================
    // Helper implementations
    // =============================================================================

    template <class S>
    S DAVEMLAeroModel::interpolate(
        const GridTable& fn,
        const std::unordered_map<std::string, S>& vars) const
    {
        std::vector<S> inputs;
        inputs.reserve(fn.inputVarIDs.size());
        for (const auto& id : fn.inputVarIDs) {
            auto it = vars.find(id);
            inputs.push_back(it != vars.end() ? it->second : S(0.0));
        }
        std::vector<const BpVec*> bps;
        for (const auto& bpID : fn.bpIDs) {
            auto it = m_bps.find(bpID);
            if (it == m_bps.end())
                throw std::runtime_error(
                    "DAVEMLAeroModel: breakpoint '" + bpID + "' not found");
            bps.push_back(&it->second);
        }
        return ndInterp<S>(fn.data, fn.dims, bps, fn.lo, fn.hi, inputs);
    }

    template <class S>
    S DAVEMLAeroModel::evalMathMLStr(
        const std::string& xml,
        const std::unordered_map<std::string, S>& vars) const
    {
        pugi::xml_document d;
        d.load_string(xml.c_str());
        return evalNode<S>(d.first_child(), vars);
    }

    // =============================================================================
    // DAVEMLAeroModel::evaluateRaw<S>  — generic, map-based entry point
    // =============================================================================

    template <class S>
    std::unordered_map<std::string, S>
    DAVEMLAeroModel::evaluateRaw(std::unordered_map<std::string, S> vars) const
    {
        AETHERION_ZONE("DAVE-ML evaluation");
        for (std::size_t k = 0; k < m_steps.size(); ++k) evaluateStep<S>(k, vars);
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

    // evaluate() no longer goes through evalMathMLStr (it walks the documents
    // parsed at load), so the two instantiations it used to produce are made
    // explicitly: the member stays callable.
    template double
    DAVEMLAeroModel::evalMathMLStr(const std::string&, const std::unordered_map<std::string, double>&) const;

#if AETHERION_HAS_AD
    template CppAD::AD<double>
    DAVEMLAeroModel::evalMathMLStr(const std::string&, const std::unordered_map<std::string, CppAD::AD<double>>&) const;
#endif

} // namespace Aetherion::Serialization

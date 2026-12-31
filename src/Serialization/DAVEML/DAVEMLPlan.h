// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// DAVEMLPlan.h -- private: a DAVE-ML document lowered to indexed operations
// (ADR-0015).
//
// Every name is a slot and every MathML element a node of an array. Evaluation
// reads no string and no XML. The plan is not modified after it is built, so any
// number of threads can evaluate it, each with a workspace of its own.
//
// Branching (comparisons, piecewise conditions, table segments) is done on S.
// For double that is an ordinary comparison. For CppAD::AD<double> the comparison
// is made on the current values and recorded, so that a later Forward(0, x) at a
// point where it would go the other way reports it through
// compare_change_number(): the tape's branch is then known to be stale and its
// holder records again (pre-DOI audit, finding F01).
// ------------------------------------------------------------------------------

#pragma once

#include <Aetherion/Config.h>
#include <Aetherion/Math/Scalar.h>

#include <pugixml.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <unordered_map>
#include <vector>

namespace Aetherion::Serialization::DAVEMLDetail {

    using Slot = std::uint32_t;
    inline constexpr Slot kNoSlot = std::numeric_limits<Slot>::max();

    enum class Op : std::uint8_t
    {
        Constant,
        Variable,
        Times,
        Plus,
        Negate,
        Minus,
        Divide,
        Power,
        Abs,
        Cos,
        Sin,
        Tan,
        Sqrt,
        Atan2,
        Less,
        Greater,
        LessEqual,
        GreaterEqual,
        Equal,
        Piecewise,  ///< Children: value, condition, value, condition, ..., and the otherwise value if their number is odd.
        Unsupported ///< Throws when it is evaluated: only files imported without validation have one.
    };

    /// One operation. Its children are nodes `children[first .. first + count)`.
    struct Node
    {
        Op op{ Op::Constant };
        std::uint32_t first{ 0 };
        std::uint32_t count{ 0 };
        double value{ 0.0 };          ///< Constant
        std::uint32_t reference{ 0 }; ///< Variable: its slot. Unsupported: its message.
    };

    /// A table as one function uses it. Functions that refer to the same data
    /// share it and keep limits of their own.
    struct TableUse
    {
        struct Axis
        {
            Slot input{ kNoSlot };
            std::uint32_t breakpoints{ 0 };
            /// Range the input is held to before the segment search. Fixed at load.
            double lo{ -std::numeric_limits<double>::infinity() };
            double hi{ std::numeric_limits<double>::infinity() };
        };
        std::vector<Axis> axes;
        std::uint32_t data{ 0 };
    };

    enum class StepKind : std::uint8_t
    {
        None,
        Table,
        Calculation,
        Constant
    };

    /// How one declared variable gets its value.
    struct Step
    {
        Slot slot{ kNoSlot };
        StepKind kind{ StepKind::None };
        bool isInput{ false };
        std::uint32_t target{ 0 }; ///< Table use, or root node of the calculation.
        double constant{ 0.0 };
        bool limited{ false }; ///< variableDef minValue / maxValue
        double lo{ -std::numeric_limits<double>::infinity() };
        double hi{ std::numeric_limits<double>::infinity() };
    };

    /// Hold x to [lo, hi]; an infinite bound is no bound. For AD the clamp is a
    /// CondExp, which records no comparison: a tape stays valid across a limit and
    /// holds the value (and a zero derivative) beyond it.
    template <class S>
    S clampToLimits(S x, double lo, double hi)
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

    /// Everything one evaluation writes. Not kept between evaluations by the
    /// model: AD values belong to the tape that is being recorded.
    template <class S>
    struct Workspace
    {
        std::vector<S> values;
        std::vector<char> known; ///< Slots that have a value.
        std::vector<S> weights;
        std::vector<std::size_t> segments;

        [[nodiscard]] std::size_t bytes() const noexcept
        {
            return sizeof(*this) + values.capacity() * sizeof(S) + known.capacity() + weights.capacity() * sizeof(S) + segments.capacity() * sizeof(std::size_t);
        }
    };

    /// Order in which to compute variables 0 .. n-1, where @p dependencies[i] lists
    /// what i reads (Kahn's algorithm). Of the variables that are ready the lowest
    /// comes next, so numbering them as declared gives the same order with every
    /// standard library. Those in a cycle, which only an unchecked import can have,
    /// follow at the end.
    [[nodiscard]] std::vector<std::size_t> dependencyOrder(const std::vector<std::vector<std::size_t>>& dependencies);

    class Plan final
    {
    public:
        // ── Building ─────────────────────────────────────────────────────────────

        /// @brief The slot of @p name, new if it has none.
        Slot slotOf(const std::string& name)
        {
            const auto [it, added] = m_slots.try_emplace(name, static_cast<Slot>(m_names.size()));
            if (added) m_names.push_back(name);
            return it->second;
        }
        [[nodiscard]] Slot find(const std::string& name) const
        {
            const auto it = m_slots.find(name);
            return it == m_slots.end() ? kNoSlot : it->second;
        }
        /// @brief Memory of the plan: what its containers reserve. The buckets
        ///        and nodes of the name map are estimated.
        [[nodiscard]] std::size_t bytes() const;
        [[nodiscard]] std::size_t slots() const noexcept { return m_names.size(); }

        std::uint32_t addBreakpoints(std::vector<double> values) { return add(m_breakpoints, std::move(values)); }
        std::uint32_t addData(std::vector<double> values) { return add(m_data, std::move(values)); }
        std::uint32_t addTable(TableUse use)
        {
            m_maxAxes = std::max(m_maxAxes, use.axes.size());
            return add(m_tables, std::move(use));
        }
        void addStep(const Step& step) { m_steps.push_back(step); }

        /// @brief What @p step always computes, if that is one number.
        [[nodiscard]] std::optional<double> constantOf(const Step& step) const
        {
            if (step.kind == StepKind::Constant) return clampToLimits(step.constant, step.lo, step.hi);
            if (step.kind == StepKind::Calculation && m_nodes[step.target].op == Op::Constant)
                return clampToLimits(m_nodes[step.target].value, step.lo, step.hi);
            return std::nullopt;
        }

        /// @brief Nothing will ever give @p slot another value than this one:
        ///        expressions lowered from now on hold the number itself.
        void fix(Slot slot, double value) { m_fixed.insert_or_assign(slot, value); }

        /// @brief Lowers a MathML element. An operation outside the supported
        ///        subset becomes a node that throws when it is evaluated. An
        ///        expression of numbers only becomes its value.
        std::uint32_t lower(const pugi::xml_node& element);

        // ── Evaluation ───────────────────────────────────────────────────────────

        template <class S>
        void prepare(Workspace<S>& w) const
        {
            w.values.assign(m_names.size(), S(0.0));
            w.known.assign(m_names.size(), 0);
            w.weights.resize(m_maxAxes);
            w.segments.resize(m_maxAxes);
        }

        /// @brief Computes every declared variable. Supplied inputs are those
        ///        already marked as known.
        /// @param zeroIfMissing An input without a value is zero instead of an error.
        template <class S>
        void evaluate(Workspace<S>& w, bool zeroIfMissing) const
        {
            for (const Step& step : m_steps) {
                S& value = w.values[step.slot];
                char& known = w.known[step.slot];
                if (!(step.isInput && known)) {
                    // Table before calculation before initialValue.
                    switch (step.kind) {
                        case StepKind::Table:
                            value = interpolate(m_tables[step.target], w);
                            break;
                        case StepKind::Calculation:
                            value = node(step.target, w);
                            break;
                        case StepKind::Constant:
                            value = S(step.constant);
                            break;
                        case StepKind::None:
                            if (!known && !zeroIfMissing)
                                throw std::runtime_error(
                                    std::format("DAVEMLModel: input '{}' was not supplied and has no initialValue",
                                        m_names[step.slot]));
                            break;
                    }
                    known = 1;
                }
                if (step.limited) value = clampToLimits<S>(value, step.lo, step.hi);
            }
        }

        /// @brief One calculation on its own, from the values in @p w.
        template <class S>
        S node(std::uint32_t index, const Workspace<S>& w) const;

        /// @brief One MathML element given as text. @p lookup(name, value) sets
        ///        the value of a name and returns true, or returns false.
        template <class S, class Lookup>
        static S evaluateText(const std::string& xml, const Lookup& lookup)
        {
            pugi::xml_document document;
            document.load_string(xml.c_str());
            Plan plan;
            const auto root = plan.lower(document.document_element());
            Workspace<S> w;
            plan.prepare(w);
            for (Slot slot = 0; slot < plan.slots(); ++slot) w.known[slot] = lookup(plan.m_names[slot], w.values[slot]) ? 1 : 0;
            return plan.node(root, w);
        }

    private:
        template <class S>
        S interpolate(const TableUse& table, Workspace<S>& w) const;

        template <class T>
        static std::uint32_t add(std::vector<T>& list, T item)
        {
            list.push_back(std::move(item));
            return static_cast<std::uint32_t>(list.size() - 1);
        }
        std::uint32_t addNode(Node n, const std::vector<std::uint32_t>& children);
        std::uint32_t unsupported(std::string message);
        std::uint32_t lowerApply(const pugi::xml_node& element);
        std::uint32_t lowerPiecewise(const pugi::xml_node& element);

        std::unordered_map<std::string, Slot> m_slots;
        std::vector<std::string> m_names;
        std::unordered_map<Slot, double> m_fixed; ///< see fix()
        std::vector<Step> m_steps;
        std::vector<Node> m_nodes;
        std::vector<std::uint32_t> m_children;
        std::vector<std::string> m_messages;
        std::vector<TableUse> m_tables;
        std::vector<std::vector<double>> m_breakpoints;
        std::vector<std::vector<double>> m_data;
        std::size_t m_maxAxes{ 0 };
    };

    template <class S>
    S Plan::node(std::uint32_t index, const Workspace<S>& w) const
    {
        using std::abs;
        using std::atan2;
        using std::cos;
        using std::pow;
        using std::sin;
        using std::sqrt;
        using std::tan;
        const Node& n = m_nodes[index];
        const auto child = [&](std::uint32_t i) { return node<S>(m_children[n.first + i], w); };
        const auto truth = [](bool condition) { return condition ? S(1.0) : S(0.0); };

        switch (n.op) {
            case Op::Constant:
                return S(n.value);
            case Op::Variable:
                if (!w.known[n.reference])
                    throw std::runtime_error("DAVE-ML MathML: unknown var '" + m_names[n.reference] + "'");
                return w.values[n.reference];
            case Op::Times: {
                S r = S(1.0);
                for (std::uint32_t i = 0; i < n.count; ++i) r *= child(i);
                return r;
            }
            case Op::Plus: {
                S r = S(0.0);
                for (std::uint32_t i = 0; i < n.count; ++i) r += child(i);
                return r;
            }
            case Op::Negate:
                return -child(0);
            // Operands are taken one after the other, so that a tape has the same
            // order of operations with every compiler.
            case Op::Minus: {
                const S a = child(0);
                return a - child(1);
            }
            case Op::Divide: {
                const S a = child(0);
                return a / child(1);
            }
            case Op::Power: {
                const S a = child(0);
                const S b = child(1);
                return pow(a, b);
            }
            case Op::Atan2: {
                const S a = child(0);
                const S b = child(1);
                return atan2(a, b);
            }
            case Op::Abs:
                return abs(child(0));
            case Op::Cos:
                return cos(child(0));
            case Op::Sin:
                return sin(child(0));
            case Op::Tan:
                return tan(child(0));
            case Op::Sqrt:
                return sqrt(child(0));
            case Op::Less:
            case Op::Greater:
            case Op::LessEqual:
            case Op::GreaterEqual:
            case Op::Equal: {
                const S a = child(0);
                const S b = child(1);
                if (n.op == Op::Less) return truth(a < b);
                if (n.op == Op::Greater) return truth(a > b);
                if (n.op == Op::LessEqual) return truth(a <= b);
                if (n.op == Op::GreaterEqual) return truth(a >= b);
                return truth(a == b);
            }
            case Op::Piecewise: {
                // The first piece whose condition holds, and only its value: an
                // expression that is not selected may divide by zero.
                std::uint32_t i = 0;
                for (; i + 1 < n.count; i += 2)
                    if (child(i + 1) != S(0.0)) return child(i);
                return i < n.count ? child(i) : S(0.0);
            }
            case Op::Unsupported:
                break;
        }
        throw std::runtime_error(m_messages[n.reference]);
    }

    template <class S>
    S Plan::interpolate(const TableUse& table, Workspace<S>& w) const
    {
        // Per axis the segment and the weight. The input is first held to the
        // axis's limits: by default the breakpoint range, so that past an edge the
        // edge value is returned; where extrapolation is allowed the edge
        // segment's line continues. The search compares S with the breakpoints, so
        // for AD each comparison is recorded; the index is a constant of the tape.
        const std::size_t axes = table.axes.size();
        for (std::size_t d = 0; d < axes; ++d) {
            const auto& axis = table.axes[d];
            const auto& bp = m_breakpoints[axis.breakpoints];
            const S x = clampToLimits<S>(w.values[axis.input], axis.lo, axis.hi); // zero if it has no value
            const std::size_t last = bp.size() - 2;
            std::size_t i = 0;
            while (i < last && !(x < S(bp[i + 1]))) ++i;
            w.segments[d] = i;
            w.weights[d] = (x - S(bp[i])) / S(bp[i + 1] - bp[i]);
        }

        const auto& data = m_data[table.data];
        S result = S(0.0);
        for (std::size_t vertex = 0; vertex < (std::size_t{ 1 } << axes); ++vertex) {
            std::size_t at = 0;
            std::size_t stride = 1;
            S weight = S(1.0);
            for (std::size_t d = axes; d-- > 0;) {
                const std::size_t corner = (vertex >> d) & 1U;
                at += (w.segments[d] + corner) * stride;
                weight *= corner != 0 ? w.weights[d] : (S(1.0) - w.weights[d]);
                stride *= m_breakpoints[table.axes[d].breakpoints].size();
            }
            result += weight * S(data[at]);
        }
        return result;
    }

} // namespace Aetherion::Serialization::DAVEMLDetail

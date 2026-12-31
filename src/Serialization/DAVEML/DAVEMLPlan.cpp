// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include "DAVEMLPlan.h"

#include "DAVEMLXml.h"

#include <algorithm>
#include <array>
#include <string>
#include <optional>
#include <set>
#include <utility>

namespace Aetherion::Serialization::DAVEMLDetail {

    namespace {

        struct Operator
        {
            std::string_view name;
            std::size_t operands; ///< 0: any number
            Op op;
        };
        constexpr std::array kOperators{
            Operator{ "times", 0, Op::Times }, Operator{ "plus", 0, Op::Plus }, Operator{ "minus", 1, Op::Negate },
            Operator{ "minus", 2, Op::Minus }, Operator{ "divide", 2, Op::Divide }, Operator{ "power", 2, Op::Power },
            Operator{ "abs", 1, Op::Abs }, Operator{ "cos", 1, Op::Cos }, Operator{ "sin", 1, Op::Sin },
            Operator{ "tan", 1, Op::Tan }, Operator{ "sqrt", 1, Op::Sqrt }, Operator{ "lt", 2, Op::Less },
            Operator{ "gt", 2, Op::Greater }, Operator{ "leq", 2, Op::LessEqual },
            Operator{ "geq", 2, Op::GreaterEqual }, Operator{ "eq", 2, Op::Equal }
        };

    } // namespace

    std::vector<std::size_t> dependencyOrder(const std::vector<std::vector<std::size_t>>& dependencies)
    {
        const std::size_t n = dependencies.size();
        std::vector<std::size_t> waiting(n, 0);
        std::vector<std::vector<std::size_t>> readers(n);
        std::set<std::size_t> ready;
        for (std::size_t i = 0; i < n; ++i) {
            waiting[i] = dependencies[i].size();
            for (const std::size_t d : dependencies[i]) readers[d].push_back(i);
            if (waiting[i] == 0) ready.insert(i);
        }
        std::vector<std::size_t> order;
        while (!ready.empty()) {
            const std::size_t i = *ready.begin();
            ready.erase(ready.begin());
            order.push_back(i);
            for (const std::size_t reader : readers[i])
                if (--waiting[reader] == 0) ready.insert(reader);
        }
        for (std::size_t i = 0; i < n; ++i)
            if (waiting[i] != 0) order.push_back(i);
        return order;
    }

    std::uint32_t Plan::addNode(Node n, const std::vector<std::uint32_t>& children)
    {
        n.first = static_cast<std::uint32_t>(m_children.size());
        n.count = static_cast<std::uint32_t>(children.size());
        m_children.insert(m_children.end(), children.begin(), children.end());
        const std::uint32_t index = add(m_nodes, n);
        if (children.empty() || !std::ranges::all_of(children, [this](auto c) { return m_nodes[c].op == Op::Constant; }))
            return index;
        // Left to the evaluation, which may never select it.
        if (n.op == Op::Divide && m_nodes[children.back()].value == 0.0) return index;

        // Numbers only: keep the value. The operands are constants, each a single node, and were added last.
        Node folded;
        folded.value = node(index, Workspace<double>{});
        m_children.resize(n.first);
        m_nodes.resize(children.front());
        return add(m_nodes, folded);
    }

    std::size_t Plan::bytes() const
    {
        const auto held = [](const auto& v) { return v.capacity() * sizeof(v[0]); };
        std::size_t total = sizeof(*this) + held(m_names) + held(m_steps) + held(m_nodes) + held(m_children) + held(m_messages) + held(m_tables) + held(m_breakpoints) + held(m_data);
        const std::size_t inside = std::string{}.capacity();                                          // a short name is stored in the string itself
        for (const auto& name : m_names) total += name.capacity() > inside ? 2 * name.capacity() : 0; // and its key
        for (const auto& t : m_tables) total += held(t.axes);
        for (const auto& b : m_breakpoints) total += held(b);
        for (const auto& d : m_data) total += held(d);
        total += m_slots.bucket_count() * sizeof(void*);
        return total + m_slots.size() * (sizeof(std::pair<const std::string, Slot>) + 2 * sizeof(void*));
    }

    std::uint32_t Plan::unsupported(std::string message)
    {
        Node n;
        n.op = Op::Unsupported;
        n.reference = add(m_messages, "DAVE-ML MathML: " + std::move(message));
        return addNode(n, {});
    }

    std::uint32_t Plan::lower(const pugi::xml_node& element)
    {
        const std::string_view tag = element.name();
        const auto parts = elementsOf(element);
        if (tag == "math") return parts.empty() ? unsupported("empty <math>") : lower(parts.front());
        if (tag == "apply") return lowerApply(element);
        if (tag == "piecewise") return lowerPiecewise(element);
        if (tag == "cn") {
            const auto value = parseReal(element.child_value());
            if (!value) return unsupported(std::format("'{}' is not a number", trim(element.child_value())));
            Node n;
            n.value = *value;
            return addNode(n, {});
        }
        if (tag == "ci") {
            Node n;
            const Slot slot = slotOf(std::string(trim(element.child_value())));
            if (const auto fixed = m_fixed.find(slot); fixed != m_fixed.end()) {
                n.value = fixed->second;
            } else {
                n.op = Op::Variable;
                n.reference = slot;
            }
            return addNode(n, {});
        }
        return unsupported(std::format("unexpected element <{}>", tag));
    }

    std::uint32_t Plan::lowerApply(const pugi::xml_node& element)
    {
        const auto parts = elementsOf(element);
        if (parts.empty()) return unsupported("empty <apply>");
        const std::string_view name = parts.front().name();
        if (name == "piecewise") return lower(parts.front());

        const std::size_t operands = parts.size() - 1;
        std::optional<Op> op;
        if (name == "csymbol") {
            const std::string_view function = trim(parts.front().child_value());
            if (function != "atan2" || operands != 2) return unsupported(std::format("unsupported csymbol '{}'", function));
            op = Op::Atan2;
        }
        for (const Operator& o : kOperators)
            if (o.name == name && (o.operands == 0 || o.operands == operands)) op = o.op;
        if (!op) return unsupported(std::format("unsupported operator <{}>", name));

        std::vector<std::uint32_t> children;
        for (std::size_t i = 1; i < parts.size(); ++i) children.push_back(lower(parts[i]));
        Node n;
        n.op = *op;
        return addNode(n, children);
    }

    std::uint32_t Plan::lowerPiecewise(const pugi::xml_node& element)
    {
        std::vector<std::uint32_t> children;
        for (const auto& part : elementsOf(element)) {
            const std::string_view tag = part.name();
            const auto inside = elementsOf(part);
            if (tag == "piece") {
                if (inside.size() != 2) return unsupported("<piece> needs a value and a condition");
                children.push_back(lower(inside[0]));
                children.push_back(lower(inside[1]));
            } else if (tag == "otherwise") {
                if (inside.size() != 1) return unsupported("<otherwise> needs one value");
                children.push_back(lower(inside[0]));
                break; // nothing after it can be selected
            }
        }
        Node n;
        n.op = Op::Piecewise;
        return addNode(n, children);
    }

} // namespace Aetherion::Serialization::DAVEMLDetail

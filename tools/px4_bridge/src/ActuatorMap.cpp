// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include "ActuatorMap.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <set>
#include <stdexcept>
#include <utility>

namespace Aetherion::Px4Bridge {

    ActuatorMap::ActuatorMap(std::vector<ActuatorEntry> entries, const std::function<double(const std::string&)>& trim)
        : m_entries(std::move(entries))
    {
        std::set<std::string> ports;
        for (auto& e : m_entries) {
            if (e.channel < 1 || e.channel > 16)
                throw std::invalid_argument(std::format("actuator '{}': channel {} is not 1 to 16", e.port, e.channel));
            if (!(e.min < e.max)) throw std::invalid_argument(std::format("actuator '{}': min must be below max", e.port));
            if (!ports.insert(e.port).second)
                throw std::invalid_argument(std::format("actuator '{}' is mapped twice", e.port));
            if (e.fromTrim) {
                e.offset += trim(e.port);
                if (!(e.offset >= e.min && e.offset <= e.max))
                    throw std::invalid_argument(
                        std::format("actuator '{}': its trim value {} is outside its limits", e.port, e.offset));
            }
        }
    }

    std::map<std::string, double> ActuatorMap::apply(const Controls& controls) const
    {
        std::map<std::string, double> out;
        for (const auto& e : m_entries) {
            const double u = controls[static_cast<std::size_t>(e.channel - 1)];
            if (!std::isfinite(u))
                throw std::invalid_argument(std::format("PX4 output {} ('{}') is not finite", e.channel, e.port));
            out[e.port] = std::clamp(e.offset + e.scale * u, e.min, e.max);
        }
        return out;
    }

} // namespace Aetherion::Px4Bridge

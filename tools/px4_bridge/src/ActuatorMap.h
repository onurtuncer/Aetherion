// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// PX4 outputs to plant inputs (ADR-0008, "Actuator map").

#pragma once

#include <array>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace Aetherion::Px4Bridge {

    /// The 16 outputs of HIL_ACTUATOR_CONTROLS: motors in [0, 1], others in [-1, 1].
    using Controls = std::array<double, 16>;

    /// @brief port = clamp(offset + scale * output, min, max).
    struct ActuatorEntry
    {
        int channel{ 0 }; ///< 1 to 16
        std::string port;
        double scale{ 1.0 };    ///< Signed.
        double offset{ 0.0 };   ///< Added to the trim value if @ref fromTrim.
        bool fromTrim{ false }; ///< A neutral output then means trim.
        double min{ 0.0 }, max{ 0.0 };
    };

    class ActuatorMap final
    {
    public:
        /// @param trim Value of a plant input after its trim solve.
        /// @throws std::invalid_argument for a channel outside 1 to 16, limits
        ///         the wrong way round, a trim outside them, or a port named twice.
        ActuatorMap(std::vector<ActuatorEntry> entries, const std::function<double(const std::string&)>& trim);

        /// @throws std::invalid_argument if a mapped output is not finite.
        [[nodiscard]] std::map<std::string, double> apply(const Controls& controls) const;

    private:
        std::vector<ActuatorEntry> m_entries; ///< with the trim added to the offset
    };

} // namespace Aetherion::Px4Bridge

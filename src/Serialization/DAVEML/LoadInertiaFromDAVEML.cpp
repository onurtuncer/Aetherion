// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include <Aetherion/Serialization/DAVEML/LoadInertiaFromDAVEML.h>
#include <Aetherion/Serialization/DAVEML/DAVEMLReader.h>
#include <Aetherion/RigidBody/InertialParameters.h>
#include <format>
#include <stdexcept>
#include <utility>

namespace Aetherion::Serialization {

    RigidBody::InertialParameters LoadInertiaFromDAVEML(
        const std::string& path,
        const std::unordered_map<std::string, double>& inputs,
        DAVEMLImportMode mode,
        std::vector<DAVEMLDiagnostic>* fallbacks)
    {
        DAVEMLReader reader(path, mode);
        if (fallbacks) *fallbacks = reader.fallbacks();

        // Set any user-supplied input overrides (e.g. CG position)
        for (const auto& [id, val] : inputs)
            reader.setInput(id, val);

        // A product of inertia or offset may be absent: zero by definition here.
        const auto optional = [&](const char* id, const char* units) {
            return reader.hasVar(id) ? reader.getValueIn(id, units) : 0.0;
        };
        const auto required = [&](const char* id, const char* units) {
            if (!reader.hasVar(id)) {
                if (mode == DAVEMLImportMode::Strict)
                    throw std::runtime_error(std::format("LoadInertiaFromDAVEML: '{}' does not declare {}", path, id));
                if (fallbacks)
                    fallbacks->push_back({ DAVEMLSeverity::Warning, "variableDef", id, "",
                        "is not declared; read as zero" });
            }
            return optional(id, units);
        };

        RigidBody::InertialParameters ip;

        ip.mass_kg = required("XMASS", "kg");

        ip.Ixx = required("XIXX", "kgm2");
        ip.Iyy = required("XIYY", "kgm2");
        ip.Izz = required("XIZZ", "kgm2");
        ip.Ixz = optional("XIZX", "kgm2"); // DAVE-ML sign: XIZX is the XZ cross-product
        ip.Ixy = optional("XIXY", "kgm2");
        ip.Iyz = optional("XIYZ", "kgm2");

        // CG offsets (DAVE-ML sign conventions vary by file;
        // DXCG is positive FORWARD, DYCG positive RIGHT, DZCG positive DOWN)
        ip.xbar_m = optional("DXCG", "m");
        ip.ybar_m = optional("DYCG", "m");
        ip.zbar_m = optional("DZCG", "m");

        return ip;
    }

} // namespace Aetherion::Serialization

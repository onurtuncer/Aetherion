// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include <Aetherion/Serialization/DAVEML/DAVEMLAeroModel.h>

#include <Aetherion/Config.h>
#if AETHERION_HAS_AD
#include <cppad/cppad.hpp>
#endif

#include <array>
#include <stdexcept>
#include <string>

namespace Aetherion::Serialization {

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

    namespace {

        // In the order of kAeroInputs.
        template <class S>
        std::array<S, kAeroInputs.size()> packed(const DAVEMLAeroModel::Inputs<S>& in)
        {
            return { in.vt_fps, in.alpha_deg, in.beta_deg, in.p_rps, in.q_rps, in.r_rps, in.el_deg, in.ail_deg, in.rdr_deg };
        }

        // In the order of kAeroOutputs; the last three are the reference geometry.
        template <class S>
        DAVEMLAeroModel::Outputs<S> unpacked(const std::array<S, kAeroOutputs.size()>& out)
        {
            return { out[0], out[1], out[2], out[3], out[4], out[5] };
        }

    } // namespace

    DAVEMLAeroModel::DAVEMLAeroModel(const std::string& path, DAVEMLImportMode mode)
        : DAVEMLModel(path, mode)
    {
        for (const auto& v : variables()) {
            const double value = v.initialValue.value_or(0.0);
            if (v.varID == "sref") m_srefFt2 = value;
            if (v.varID == "cbar") m_cbarFt = value;
            if (v.varID == "bspan") m_bspanFt = value;
        }
        // Another file is only an error once evaluate() is used.
        try {
            m_aero = bindAero();
        } catch (const DAVEMLImportError& e) {
            m_aeroUnfit = e.what();
        }
    }

    DAVEMLBinding DAVEMLAeroModel::bindAero() const
    {
        return bind("aero coefficients", kAeroInputs, kAeroOutputs);
    }

    template <class S>
    DAVEMLAeroModel::Outputs<S> DAVEMLAeroModel::evaluate(const Inputs<S>& in) const
    {
        if (!m_aeroUnfit.empty()) throw std::runtime_error(m_aeroUnfit);
        std::array<S, kAeroOutputs.size()> out{};
        evaluateBound<S>(m_aero, packed(in), out);
        return unpacked(out);
    }

    template <class S>
    DAVEMLAeroModel::Outputs<S> DAVEMLAeroModel::evaluate(const Inputs<S>& in, DAVEMLWorkspace<S>& workspace) const
    {
        if (!m_aeroUnfit.empty()) throw std::runtime_error(m_aeroUnfit);
        std::array<S, kAeroOutputs.size()> out{};
        evaluateBound<S>(m_aero, packed(in), out, workspace);
        return unpacked(out);
    }

    template DAVEMLAeroModel::Outputs<double> DAVEMLAeroModel::evaluate(const Inputs<double>&) const;
    template DAVEMLAeroModel::Outputs<double> DAVEMLAeroModel::evaluate(const Inputs<double>&,
        DAVEMLWorkspace<double>&) const;
#if AETHERION_HAS_AD
    template DAVEMLAeroModel::Outputs<CppAD::AD<double>> DAVEMLAeroModel::evaluate(
        const Inputs<CppAD::AD<double>>&) const;
    template DAVEMLAeroModel::Outputs<CppAD::AD<double>> DAVEMLAeroModel::evaluate(const Inputs<CppAD::AD<double>>&,
        DAVEMLWorkspace<CppAD::AD<double>>&) const;
#endif

} // namespace Aetherion::Serialization

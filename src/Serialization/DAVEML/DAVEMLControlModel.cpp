// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include <Aetherion/Serialization/DAVEML/DAVEMLControlModel.h>

#include <array>

namespace Aetherion::Serialization {

    namespace {

        constexpr std::array kInputs{
            DAVEMLPort{ "throttle", "frac" }, DAVEMLPort{ "longStk", "frac" }, DAVEMLPort{ "latStk", "frac" },
            DAVEMLPort{ "pedal", "frac" }, DAVEMLPort{ "sasOn", "nd" }, DAVEMLPort{ "apOn", "nd" },
            DAVEMLPort{ "altCmd", "ft" }, DAVEMLPort{ "keasCmd", "nmi_h" },
            DAVEMLPort{ "latOffset", "ft", false }, DAVEMLPort{ "baseChiCmd", "deg", false },
            DAVEMLPort{ "altMsl", "ft" }, DAVEMLPort{ "Vequiv", "nmi_h" }, DAVEMLPort{ "alpha", "deg" },
            DAVEMLPort{ "beta", "deg" }, DAVEMLPort{ "phi", "deg" }, DAVEMLPort{ "theta", "deg" },
            DAVEMLPort{ "psi", "deg" }, DAVEMLPort{ "pb", "rad_s" }, DAVEMLPort{ "qb", "rad_s" },
            DAVEMLPort{ "rb", "rad_s" }, DAVEMLPort{ "throttleTrim", "frac" }, DAVEMLPort{ "longStkTrim", "frac" },
            DAVEMLPort{ "ownshipN_deg", "deg", false }, DAVEMLPort{ "ownshipE_deg", "deg", false },
            DAVEMLPort{ "circlePoleSW", "nd", false }
        };
        constexpr std::array kOutputs{
            DAVEMLPort{ "el", "deg" }, DAVEMLPort{ "ail", "deg" }, DAVEMLPort{ "rdr", "deg" },
            DAVEMLPort{ "PWR", "pct" }
        };

    } // namespace

    DAVEMLControlModel::DAVEMLControlModel(const std::string& path, DAVEMLImportMode mode)
        : m_impl(path, mode)
        , m_binding(m_impl.bind("DAVEMLControlModel", kInputs, kOutputs))
    {}

    DAVEMLControlModel::Outputs
    DAVEMLControlModel::evaluate(const Inputs& in) const
    {
        DAVEMLWorkspace<double> workspace;
        return evaluate(in, workspace);
    }

    DAVEMLControlModel::Outputs
    DAVEMLControlModel::evaluate(const Inputs& in, DAVEMLWorkspace<double>& workspace) const
    {
        // In the order of kInputs and kOutputs. Two of the inputs, the trim values, replace
        // defaults of the file; F16_gnc.dml alone has the last three.
        const std::array<double, kInputs.size()> inputs{
            in.throttle_frac, in.longStk_frac, in.latStk_frac, in.pedal_frac, in.sasOn, in.apOn,
            in.altCmd_ft, in.keasCmd_kt, in.latOffset_ft, in.baseChiCmd_deg,
            in.altMsl_ft, in.Vequiv_kt, in.alpha_deg, in.beta_deg, in.phi_deg, in.theta_deg,
            in.psi_deg, in.pb_rad_s, in.qb_rad_s, in.rb_rad_s, in.throttleTrim, in.longStkTrim,
            in.ownshipN_deg, in.ownshipE_deg, in.circlePoleSW
        };
        std::array<double, kOutputs.size()> out{};
        m_impl.evaluateBound<double>(m_binding, inputs, out, workspace);
        return { out[0], out[1], out[2], out[3] };
    }

} // namespace Aetherion::Serialization

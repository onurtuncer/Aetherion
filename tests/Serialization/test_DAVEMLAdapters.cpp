// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// test_DAVEMLAdapters.cpp
//
// The F-16 adapters and the inertia loader over Aetherion::DAVEML: a file that
// does not fit is refused, and the inertia arrives in SI units.
// ------------------------------------------------------------------------------

#include "../DAVEML/DAVEMLFixtures.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <Aetherion/Serialization/DAVEML/DAVEMLAeroModel.h>
#include <Aetherion/Serialization/DAVEML/DAVEMLControlModel.h>
#include <Aetherion/Serialization/DAVEML/DAVEMLPropModel.h>
#include <Aetherion/Serialization/DAVEML/LoadInertiaFromDAVEML.h>

#include <stdexcept>
#include <string>
#include <vector>

using namespace Aetherion::Serialization;
using namespace Aetherion::Serialization::DAVEMLFixtures;
using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

    const std::string kData = DAVEML_DATA_DIR;
    const std::string kAero = kData + "/F16_S119_source/F16_aero.dml";
    const std::string kProp = kData + "/F16_S119_source/F16_prop.dml";
    const std::string kFile = kData + "/F16_S119_source/F16_inertia.dml";

    constexpr double kSlugFt2_to_kgm2 = 1.355817948329279;
    constexpr double kSlug_to_kg = 14.593902937206364;
    constexpr double kFt_to_m = 0.3048;

} // namespace

TEST_CASE("DAVE-ML adapters: a file that does not fit fails when it is loaded", "[daveml_import][daveml_data]")
{
    const std::string prop = read(kProp);
    const std::string inertia = read(kData + "/F16_S119_source/F16_inertia.dml");
    const std::string control = read(kData + "/F16_S119_source/F16_control.dml");

    CHECK_NOTHROW(DAVEMLPropModel(kProp));
    CHECK_NOTHROW(DAVEMLControlModel(kData + "/F16_S119_source/F16_control.dml"));
    CHECK_NOTHROW(DAVEMLControlModel(kData + "/F16_S119_source/F16_gnc.dml"));
    CHECK_NOTHROW(DAVEMLAeroModel(kAero).bindAero());
    CHECK_THROWS_AS(DAVEMLAeroModel(kProp).bindAero(), DAVEMLImportError);

    // The thrust output under another name used to be zero thrust.
    const TempFile renamed("prop_renamed", replacedAll(prop, "FEX", "FEXX"));
    CHECK_THROWS_WITH(DAVEMLPropModel(renamed.path()), ContainsSubstring("'FEX'"));
    const DAVEMLPropModel legacy(renamed.path(), DAVEMLImportMode::Legacy);
    REQUIRE(legacy.binding().fallbacks.size() == 1);
    CHECK(legacy.binding().fallbacks.front().identifier == "FEX");
    CHECK(legacy.evaluate(DAVEMLPropModel::Inputs<double>{ 50.0, 0.0, 0.0 }).fx_N == 0.0);

    const TempFile newtons("prop_units", replacedAll(prop, "units=\"lbf\"", "units=\"N\""));
    CHECK_THROWS_WITH(DAVEMLPropModel(newtons.path()), ContainsSubstring("exchanges this output in 'lbf'"));

    const TempFile sticks("control_renamed", replacedAll(control, "altMsl", "altitude"));
    CHECK_THROWS_WITH(DAVEMLControlModel(sticks.path()),
        ContainsSubstring("'altMsl'") && ContainsSubstring("'altitude'"));

    const TempFile noMass("inertia_renamed", replacedAll(inertia, "XMASS", "MASS"));
    CHECK_THROWS_WITH(LoadInertiaFromDAVEML(noMass.path()), ContainsSubstring("XMASS"));
    std::vector<DAVEMLDiagnostic> fallbacks;
    CHECK(LoadInertiaFromDAVEML(noMass.path(), {}, DAVEMLImportMode::Legacy, &fallbacks).mass_kg == 0.0);
    CHECK(fallbacks.size() == 1);
    const TempFile weight("inertia_units", replaced(inertia, "units=\"slug\"", "units=\"lbf\""));
    CHECK_THROWS_WITH(LoadInertiaFromDAVEML(weight.path()), ContainsSubstring("do not convert to 'kg'"));
    CHECK_THROWS_AS(LoadInertiaFromDAVEML(kData + "/F16_S119_source/F16_inertia.dml", { { "CG_PCT", 30.0 } }),
        std::out_of_range);
}

TEST_CASE("DAVE-ML adapters: evaluate() of a file that is no aero model names what is missing", "[daveml_import]")
{
    const TempFile f("no_aero", kValid);
    const DAVEMLAeroModel model(f.path());
    CHECK_THROWS_WITH(model.evaluate(DAVEMLAeroModel::Inputs<double>{}),
        ContainsSubstring("'cz'") && ContainsSubstring("'alpha'") && ContainsSubstring("'x'"));
}

TEST_CASE("DAVE-ML adapters: a kept workspace gives what a fresh one gives", "[daveml_import][daveml_data]")
{
    // One workspace for three models in turn: each evaluation starts from a clean one.
    const DAVEMLAeroModel aero(kAero);
    const DAVEMLPropModel prop(kProp);
    const DAVEMLControlModel control(kData + "/F16_S119_source/F16_control.dml");
    DAVEMLWorkspace<double> w;
    for (int k = 0; k < 20; ++k) {
        DAVEMLAeroModel::Inputs<double> a;
        a.vt_fps = 400.0 + k;
        a.alpha_deg = 0.5 * k;
        a.el_deg = -0.2 * k;
        const DAVEMLPropModel::Inputs<double> p{ 5.0 * k, 1000.0 * k, 0.04 * k };
        DAVEMLControlModel::Inputs c;
        c.sasOn = 1.0;
        c.altMsl_ft = 10000.0 + k;
        c.theta_deg = 0.3 * k;
        CHECK(aero.evaluate(a, w).cz == aero.evaluate(a).cz);
        CHECK(prop.evaluate(p, w).fx_N == prop.evaluate(p).fx_N);
        CHECK(control.evaluate(c, w).el_deg == control.evaluate(c).el_deg);
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// LoadInertiaFromDAVEML — end-to-end
// ─────────────────────────────────────────────────────────────────────────────

TEST_CASE("LoadInertiaFromDAVEML: F-16 inertia at reference CG", "[daveml][smoke]")
{
    const auto ip = LoadInertiaFromDAVEML(kFile);

    CHECK_THAT(ip.mass_kg, WithinRel(637.1595 * kSlug_to_kg, 1e-6));
    CHECK_THAT(ip.Ixx, WithinRel(9496.0 * kSlugFt2_to_kgm2, 1e-9));
    CHECK_THAT(ip.Iyy, WithinRel(55814.0 * kSlugFt2_to_kgm2, 1e-9));
    CHECK_THAT(ip.Izz, WithinRel(63100.0 * kSlugFt2_to_kgm2, 1e-9));
    CHECK_THAT(ip.Ixz, WithinRel(982.0 * kSlugFt2_to_kgm2, 1e-9));
    CHECK_THAT(ip.Ixy, WithinAbs(0.0, 1e-12));
    CHECK_THAT(ip.Iyz, WithinAbs(0.0, 1e-12));
    CHECK_THAT(ip.xbar_m, WithinAbs(0.0, 1e-12)); // at reference CG
    CHECK_THAT(ip.ybar_m, WithinAbs(0.0, 1e-12));
    CHECK_THAT(ip.zbar_m, WithinAbs(0.0, 1e-12));
}

TEST_CASE("LoadInertiaFromDAVEML: F-16 inertia at non-reference CG", "[daveml][smoke]")
{
    const auto ip = LoadInertiaFromDAVEML(kFile, { { "CG_PCT_MAC", 30.0 } });

    // xbar_m = (35 - 30) * 0.01 * 11.32 ft → m (forward = positive)
    const double expected_xbar = 0.01 * 11.32 * (35.0 - 30.0) * kFt_to_m;
    CHECK_THAT(ip.xbar_m, WithinRel(expected_xbar, 1e-9));
}

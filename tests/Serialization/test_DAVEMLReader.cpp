// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// test_DAVEMLReader.cpp
//
// Smoke tests for the minimal DAVE-ML reader.
//
// Reads the F-16 inertia file (F16_inertia.dml) and checks that:
//   1. All declared varIDs are accessible.
//   2. Constant values match the <initialValue> attributes.
//   3. The calculated DXCG is evaluated correctly via MathML.
//   4. getValueSI() applies the correct unit conversions.
//   5. setInput() re-evaluates calculated outputs.
//   6. LoadInertiaFromDAVEML maps to InertialParameters correctly.
// ------------------------------------------------------------------------------

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <Aetherion/Serialization/DAVEML/DAVEMLReader.h>
#include <Aetherion/Serialization/DAVEML/LoadInertiaFromDAVEML.h>

#include <cstdint>
#include <string>
#include <fstream>
#include <filesystem>
#include <random>

using namespace Aetherion::Serialization;
using Catch::Matchers::WithinRel;
using Catch::Matchers::WithinAbs;

// Path injected by CMake via -DDAVEML_TEST_FILE=...
// AV Rule 30 deviation (#define for constants): CMake-injected path constant via
// target_compile_definitions; see CODING_STANDARDS.md, Pre-Processing Directives.
#ifndef DAVEML_TEST_FILE
#define DAVEML_TEST_FILE ""
#endif

static const std::string kFile = DAVEML_TEST_FILE;

// ── Minimal self-contained DML used for unit-factor and evalMathML tests ─────
namespace {

    const char* const kMinDML = R"(<?xml version="1.0" encoding="UTF-8"?>
<DAVEfunc xmlns="http://daveml.org/2010/DAVEML">
  <variableDef varID="x_pct"   units="pct"      initialValue="50.0"/>
  <variableDef varID="x_plain" units="nd"        initialValue="7.0"/>
  <variableDef varID="x_ft"    units="ft"        initialValue="10.0"/>
  <variableDef varID="x_slug"  units="slug"      initialValue="2.0"/>
  <variableDef varID="x_sft2"  units="slug*ft^2" initialValue="4.0"/>
  <variableDef varID="x_sft2b" units="slug-ft2"  initialValue="5.0"/>
  <variableDef varID="x_bogus" units="furlong"   initialValue="3.0"/>
  <variableDef varID="x_none"  units="nd"/>
</DAVEfunc>)";

    // catch_discover_tests runs every TEST_CASE as its own process, so under
    // `ctest -j` several cases write this file at once: each gets its own name, or
    // one case's remove() deletes the file another is still reading.
    std::string writeMinDML()
    {
        std::random_device rd;
        const auto tag = (static_cast<std::uint64_t>(rd()) << 32U) | rd();
        const std::string path =
            (std::filesystem::temp_directory_path() / ("_ae_test_reader_min_" + std::to_string(tag) + ".dml")).string();
        std::ofstream f(path);
        f << kMinDML;
        return path;
    }

} // namespace

// ── Unit conversion constants ────────────────────────────────────────────────
constexpr double kSlugFt2_to_kgm2 = 1.355817948329279;
constexpr double kSlug_to_kg = 14.593902937206364;
constexpr double kFt_to_m = 0.3048;

// ─────────────────────────────────────────────────────────────────────────────
// Guard: skip all tests if no file path is configured
// ─────────────────────────────────────────────────────────────────────────────

TEST_CASE("DAVEMLReader: F-16 inertia file found", "[daveml][smoke]")
{
    REQUIRE_FALSE(kFile.empty());
}

// ─────────────────────────────────────────────────────────────────────────────
// Constant variableDef values
// ─────────────────────────────────────────────────────────────────────────────

TEST_CASE("DAVEMLReader: constant varIDs are present", "[daveml][smoke]")
{
    if (kFile.empty()) return;
    DAVEMLReader r(kFile);

    CHECK(r.hasVar("XIXX"));
    CHECK(r.hasVar("XIYY"));
    CHECK(r.hasVar("XIZZ"));
    CHECK(r.hasVar("XIZX"));
    CHECK(r.hasVar("XIXY"));
    CHECK(r.hasVar("XIYZ"));
    CHECK(r.hasVar("XMASS"));
    CHECK(r.hasVar("DYCG"));
    CHECK(r.hasVar("DZCG"));
    CHECK(r.hasVar("DXCG"));
}

TEST_CASE("DAVEMLReader: native values match Stevens & Lewis table", "[daveml][smoke]")
{
    if (kFile.empty()) return;
    DAVEMLReader r(kFile);

    CHECK_THAT(r.getValue("XIXX"), WithinRel(9496.0, 1e-9));
    CHECK_THAT(r.getValue("XIYY"), WithinRel(55814.0, 1e-9));
    CHECK_THAT(r.getValue("XIZZ"), WithinRel(63100.0, 1e-9));
    CHECK_THAT(r.getValue("XIZX"), WithinRel(982.0, 1e-9));
    CHECK_THAT(r.getValue("XIXY"), WithinAbs(0.0, 1e-15));
    CHECK_THAT(r.getValue("XIYZ"), WithinAbs(0.0, 1e-15));
    CHECK_THAT(r.getValue("XMASS"), WithinRel(637.1595, 1e-6));
    CHECK_THAT(r.getValue("DYCG"), WithinAbs(0.0, 1e-15));
    CHECK_THAT(r.getValue("DZCG"), WithinAbs(0.0, 1e-15));
}

// ─────────────────────────────────────────────────────────────────────────────
// SI conversion
// ─────────────────────────────────────────────────────────────────────────────

TEST_CASE("DAVEMLReader: getValueSI converts slugft2 to kgm2", "[daveml][smoke]")
{
    if (kFile.empty()) return;
    DAVEMLReader r(kFile);

    CHECK_THAT(r.getValueSI("XIXX"),
        WithinRel(9496.0 * kSlugFt2_to_kgm2, 1e-9));
    CHECK_THAT(r.getValueSI("XIYY"),
        WithinRel(55814.0 * kSlugFt2_to_kgm2, 1e-9));
    CHECK_THAT(r.getValueSI("XIZZ"),
        WithinRel(63100.0 * kSlugFt2_to_kgm2, 1e-9));
    CHECK_THAT(r.getValueSI("XIZX"),
        WithinRel(982.0 * kSlugFt2_to_kgm2, 1e-9));
}

TEST_CASE("DAVEMLReader: getValueSI converts slug to kg", "[daveml][smoke]")
{
    if (kFile.empty()) return;
    DAVEMLReader r(kFile);
    CHECK_THAT(r.getValueSI("XMASS"),
        WithinRel(637.1595 * kSlug_to_kg, 1e-6));
}

// ─────────────────────────────────────────────────────────────────────────────
// MathML calculation: DXCG = 0.01 * CBAR * (35 - CG_PCT_MAC)
// ─────────────────────────────────────────────────────────────────────────────

TEST_CASE("DAVEMLReader: DXCG = 0 at reference CG (35% MAC)", "[daveml][smoke]")
{
    if (kFile.empty()) return;
    DAVEMLReader r(kFile);
    // Default CG_PCT_MAC = 35.0 → DXCG = 0.01 * 11.32 * (35 - 35) = 0
    CHECK_THAT(r.getValue("DXCG"), WithinAbs(0.0, 1e-12));
}

TEST_CASE("DAVEMLReader: DXCG re-evaluates after setInput", "[daveml][smoke]")
{
    if (kFile.empty()) return;
    DAVEMLReader r(kFile);

    // Move CG forward by 5% MAC:  DXCG = 0.01 * 11.32 * (35 - 30) = 0.566 ft
    r.setInput("CG_PCT_MAC", 30.0);
    const double expected_ft = 0.01 * 11.32 * (35.0 - 30.0); // 0.566 ft
    CHECK_THAT(r.getValue("DXCG"), WithinRel(expected_ft, 1e-9));

    // In SI
    CHECK_THAT(r.getValueSI("DXCG"),
        WithinRel(expected_ft * kFt_to_m, 1e-9));
}

// ─────────────────────────────────────────────────────────────────────────────
// LoadInertiaFromDAVEML — end-to-end
// ─────────────────────────────────────────────────────────────────────────────

TEST_CASE("LoadInertiaFromDAVEML: F-16 inertia at reference CG", "[daveml][smoke]")
{
    if (kFile.empty()) return;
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
    if (kFile.empty()) return;
    const auto ip = LoadInertiaFromDAVEML(kFile, { { "CG_PCT_MAC", 30.0 } });

    // xbar_m = (35 - 30) * 0.01 * 11.32 ft → m (forward = positive)
    const double expected_xbar = 0.01 * 11.32 * (35.0 - 30.0) * kFt_to_m;
    CHECK_THAT(ip.xbar_m, WithinRel(expected_xbar, 1e-9));
}

// ─────────────────────────────────────────────────────────────────────────────
// Error paths — no real file required
// ─────────────────────────────────────────────────────────────────────────────

TEST_CASE("DAVEMLReader: constructor throws for non-existent file", "[daveml]")
{
    REQUIRE_THROWS_AS(DAVEMLReader("_nonexistent_file_xyz.dml"), std::runtime_error);
}

TEST_CASE("DAVEMLReader: getValue throws out_of_range for unknown varID", "[daveml]")
{
    if (kFile.empty()) return;
    DAVEMLReader r(kFile);
    REQUIRE_THROWS_AS(r.getValue("NONEXISTENT_VAR_XYZ"), std::out_of_range);
}

TEST_CASE("DAVEMLReader: getValueSI throws out_of_range for unknown varID", "[daveml]")
{
    if (kFile.empty()) return;
    DAVEMLReader r(kFile);
    REQUIRE_THROWS_AS(r.getValueSI("NONEXISTENT_VAR_XYZ"), std::out_of_range);
}

// ─────────────────────────────────────────────────────────────────────────────
// evalMathML — arithmetic operators via minimal DML
// ─────────────────────────────────────────────────────────────────────────────

TEST_CASE("DAVEMLReader: evalMathML plus", "[daveml][evalMathML]")
{
    const auto path = writeMinDML();
    DAVEMLReader r(path);
    std::filesystem::remove(path);

    CHECK_THAT(r.evalMathML(
                   "<math><apply><plus/><cn>3</cn><cn>4</cn></apply></math>"),
        WithinAbs(7.0, 1e-12));
}

TEST_CASE("DAVEMLReader: evalMathML unary minus", "[daveml][evalMathML]")
{
    const auto path = writeMinDML();
    DAVEMLReader r(path);
    std::filesystem::remove(path);

    CHECK_THAT(r.evalMathML(
                   "<math><apply><minus/><cn>5</cn></apply></math>"),
        WithinAbs(-5.0, 1e-12));
}

TEST_CASE("DAVEMLReader: evalMathML divide", "[daveml][evalMathML]")
{
    const auto path = writeMinDML();
    DAVEMLReader r(path);
    std::filesystem::remove(path);

    CHECK_THAT(r.evalMathML(
                   "<math><apply><divide/><cn>10</cn><cn>4</cn></apply></math>"),
        WithinAbs(2.5, 1e-12));
}

TEST_CASE("DAVEMLReader: evalMathML power", "[daveml][evalMathML]")
{
    const auto path = writeMinDML();
    DAVEMLReader r(path);
    std::filesystem::remove(path);

    CHECK_THAT(r.evalMathML(
                   "<math><apply><power/><cn>2</cn><cn>10</cn></apply></math>"),
        WithinAbs(1024.0, 1e-9));
}

TEST_CASE("DAVEMLReader: evalMathML unsupported operator throws", "[daveml][evalMathML]")
{
    const auto path = writeMinDML();
    DAVEMLReader r(path);
    std::filesystem::remove(path);

    REQUIRE_THROWS_AS(r.evalMathML(
                          "<math><apply><modulo/><cn>7</cn><cn>3</cn></apply></math>"),
        std::runtime_error);
}

TEST_CASE("DAVEMLReader: evalMathML unexpected element throws", "[daveml][evalMathML]")
{
    const auto path = writeMinDML();
    DAVEMLReader r(path);
    std::filesystem::remove(path);

    REQUIRE_THROWS_AS(r.evalMathML("<math><bogus_elem/></math>"),
        std::runtime_error);
}

TEST_CASE("DAVEMLReader: evalMathML ci with unknown varID throws", "[daveml][evalMathML]")
{
    const auto path = writeMinDML();
    DAVEMLReader r(path);
    std::filesystem::remove(path);

    REQUIRE_THROWS_AS(r.evalMathML(
                          "<math><apply><plus/><ci>NONEXISTENT</ci><cn>1</cn></apply></math>"),
        std::runtime_error);
}

// ─────────────────────────────────────────────────────────────────────────────
// getValueSI unit-factor coverage — pct and unknown
// ─────────────────────────────────────────────────────────────────────────────

TEST_CASE("DAVEMLReader: getValueSI applies pct factor", "[daveml][units]")
{
    const auto path = writeMinDML();
    DAVEMLReader r(path);
    std::filesystem::remove(path);

    // x_pct = 50.0, units="pct" → factor 0.01 → SI = 0.5
    CHECK_THAT(r.getValueSI("x_pct"), WithinAbs(0.5, 1e-12));
}

TEST_CASE("DAVEMLReader: an SI request for an unknown unit is an error", "[daveml][units]")
{
    const auto path = writeMinDML();
    const DAVEMLReader r(path);
    std::filesystem::remove(path);

    CHECK_THAT(r.getValueSI("x_plain"), WithinAbs(7.0, 1e-12)); // nd: known, factor 1
    CHECK_THAT(r.getValue("x_bogus"), WithinAbs(3.0, 1e-12));   // native value is still readable
    CHECK_THROWS_AS(r.getValueSI("x_bogus"), std::runtime_error);
    CHECK_THAT(r.getValueIn("x_ft", "m"), WithinAbs(3.048, 1e-12));
    CHECK_THROWS_AS(r.getValueIn("x_ft", "kg"), std::runtime_error);
}

TEST_CASE("DAVEMLReader: a value the file does not give is an error until it is set", "[daveml]")
{
    const auto path = writeMinDML();
    DAVEMLReader r(path);
    const DAVEMLReader legacy(path, DAVEMLImportMode::Legacy);
    std::filesystem::remove(path);

    CHECK_THROWS_AS(r.getValue("x_none"), std::runtime_error);
    r.setInput("x_none", 4.0);
    CHECK_THAT(r.getValue("x_none"), WithinAbs(4.0, 1e-12));

    CHECK_THAT(legacy.getValue("x_none"), WithinAbs(0.0, 1e-12));
    REQUIRE(legacy.fallbacks().size() == 1);
    CHECK(legacy.fallbacks().front().identifier == "x_none");
}

// ─────────────────────────────────────────────────────────────────────────────
// evalMathML — missing operator coverage (times, binary minus, ci valid var)
// ─────────────────────────────────────────────────────────────────────────────

TEST_CASE("DAVEMLReader: evalMathML times", "[daveml][evalMathML]")
{
    const auto path = writeMinDML();
    DAVEMLReader r(path);
    std::filesystem::remove(path);

    CHECK_THAT(r.evalMathML(
                   "<math><apply><times/><cn>3</cn><cn>7</cn></apply></math>"),
        WithinAbs(21.0, 1e-12));
}

TEST_CASE("DAVEMLReader: evalMathML binary minus", "[daveml][evalMathML]")
{
    const auto path = writeMinDML();
    DAVEMLReader r(path);
    std::filesystem::remove(path);

    CHECK_THAT(r.evalMathML(
                   "<math><apply><minus/><cn>10</cn><cn>4</cn></apply></math>"),
        WithinAbs(6.0, 1e-12));
}

TEST_CASE("DAVEMLReader: evalMathML ci references valid variable", "[daveml][evalMathML]")
{
    const auto path = writeMinDML();
    DAVEMLReader r(path);
    std::filesystem::remove(path);

    CHECK_THAT(r.evalMathML("<math><ci>x_plain</ci></math>"),
        WithinAbs(7.0, 1e-12));
}

// ─────────────────────────────────────────────────────────────────────────────
// getValueSI — unit-factor branches: ft, slug, slug*ft^2, slug-ft2
// ─────────────────────────────────────────────────────────────────────────────

TEST_CASE("DAVEMLReader: getValueSI applies ft factor", "[daveml][units]")
{
    const auto path = writeMinDML();
    DAVEMLReader r(path);
    std::filesystem::remove(path);

    CHECK_THAT(r.getValueSI("x_ft"), WithinAbs(10.0 * kFt_to_m, 1e-12));
}

TEST_CASE("DAVEMLReader: getValueSI applies slug factor", "[daveml][units]")
{
    const auto path = writeMinDML();
    DAVEMLReader r(path);
    std::filesystem::remove(path);

    CHECK_THAT(r.getValueSI("x_slug"), WithinAbs(2.0 * kSlug_to_kg, 1e-12));
}

TEST_CASE("DAVEMLReader: getValueSI applies slug*ft^2 alias factor", "[daveml][units]")
{
    const auto path = writeMinDML();
    DAVEMLReader r(path);
    std::filesystem::remove(path);

    CHECK_THAT(r.getValueSI("x_sft2"), WithinAbs(4.0 * kSlugFt2_to_kgm2, 1e-12));
}

TEST_CASE("DAVEMLReader: getValueSI applies slug-ft2 alias factor", "[daveml][units]")
{
    const auto path = writeMinDML();
    DAVEMLReader r(path);
    std::filesystem::remove(path);

    CHECK_THAT(r.getValueSI("x_sft2b"), WithinAbs(5.0 * kSlugFt2_to_kgm2, 1e-12));
}

// ─────────────────────────────────────────────────────────────────────────────
// setInput — varID not found
// ─────────────────────────────────────────────────────────────────────────────

TEST_CASE("DAVEMLReader: setInput with non-existent varID throws", "[daveml]")
{
    const auto path = writeMinDML();
    DAVEMLReader r(path);
    std::filesystem::remove(path);

    CHECK_THROWS_AS(r.setInput("NONEXISTENT_VAR", 999.0), std::out_of_range);
    CHECK_THAT(r.getValue("x_plain"), WithinAbs(7.0, 1e-12));
}

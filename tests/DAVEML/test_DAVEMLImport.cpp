// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// test_DAVEMLImport.cpp
//
// Strict DAVE-ML import and the embedded check cases (ADR-0014). The bundled
// files are required, not optional: a missing one fails the suite. Negative
// fixtures start from one valid file and change one thing, so each rejection
// is for the reason it names.
// ------------------------------------------------------------------------------

#include "DAVEMLFixtures.h"

#include <Aetherion/Config.h>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <Aetherion/Serialization/DAVEML/DAVEMLModel.h>
#include <Aetherion/Serialization/DAVEML/DAVEMLCheckRunner.h>
#include <Aetherion/Serialization/DAVEML/DAVEMLImport.h>
#include <Aetherion/Serialization/DAVEML/DAVEMLReader.h>

#if AETHERION_HAS_AD
#include <cppad/cppad.hpp>
#endif

#include <algorithm>
#include <array>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

using namespace Aetherion::Serialization;
using namespace Aetherion::Serialization::DAVEMLFixtures;
using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;

namespace {

    const std::string kData = DAVEML_DATA_DIR;
    const std::string kAero = kData + "/F16_S119_source/F16_aero.dml";
    const std::string kProp = kData + "/F16_S119_source/F16_prop.dml";

    struct Rejection
    {
        const char* tag;
        const char* from;
        const char* to;
        const char* reason;
    };

} // namespace

TEST_CASE("DAVE-ML import: every bundled file is inside the profile", "[daveml_import][daveml_data]")
{
    const std::string file = GENERATE(as<std::string>{}, "F16_S119_source/F16_aero.dml", "F16_S119_source/F16_prop.dml",
        "F16_S119_source/F16_inertia.dml", "F16_S119_source/F16_control.dml", "F16_S119_source/F16_gnc.dml",
        "TwoStageRocket_S119_source/twostage_aero.dml", "TwoStageRocket_S119_source/twostage_inertia.dml",
        "TwoStageRocket_S119_source/twostage_prop.dml");
    const auto report = ValidateDAVEML(kData + "/" + file);
    INFO(report.format());
    CHECK(report.ok());
    CHECK(report.profile == kDAVEMLProfileVersion);
    CHECK(report.fingerprint.starts_with("fnv1a64:"));
}

#if AETHERION_HAS_AD
TEST_CASE("DAVE-ML check cases: all 25 F-16 shots pass at the file's own tolerances", "[daveml_import][daveml_data]")
{
    const auto scalar = GENERATE(DAVEMLCheckScalar::Double, DAVEMLCheckScalar::CppADTape);

    const auto aero = RunDAVEMLChecks(kAero, scalar);
    INFO(aero.format());
    CHECK(aero.verified());
    CHECK(aero.shots == 16);
    CHECK(aero.outputs.size() == 144);
    CHECK(aero.internals.size() == 800);
    INFO("largest internal difference " << aero.maxInternalError());
    CHECK(aero.maxInternalError() < 1e-9);

    const auto prop = RunDAVEMLChecks(kProp, scalar);
    INFO(prop.format());
    CHECK(prop.verified());
    CHECK(prop.shots == 9);
    CHECK(prop.outputs.size() == 54);
    CHECK(prop.internals.size() == 39);
    INFO("largest internal difference " << prop.maxInternalError());
    CHECK(prop.maxInternalError() < 1e-9);
}
#endif

TEST_CASE("DAVE-ML check cases: a 1e-5 error in one force coefficient is caught and named",
    "[daveml_import][daveml_data]")
{
    // cz of the nominal shot, seen from the check side: 1e-5 is ten times the
    // file's tolerance and a tenth of the 1e-4 the hand-written test allows.
    const TempFile f("seeded",
        replaced(read(kAero), "-0.41600000000000</signalValue>", "-0.41601000000000</signalValue>"));
    const auto report = RunDAVEMLChecks(f.path());
    CHECK_FALSE(report.verified());
    REQUIRE(report.failedOutputs() == 1);
    const auto bad = std::ranges::find(report.outputs, false, &DAVEMLCheckValue::passed);
    CHECK(bad->shot == "1 'Nominal'");
    CHECK(bad->signal == "aeroBodyForceCoefficient_Z");
    CHECK(bad->varID == "cz");
    CHECK_THAT(bad->error, WithinAbs(1e-5, 1e-9));
    CHECK_THAT(report.format(), ContainsSubstring("aeroBodyForceCoefficient_Z") && ContainsSubstring("Nominal"));
}

TEST_CASE("DAVE-ML check cases: a perturbed model fails", "[daveml_import][daveml_data]")
{
    // Idle thrust at sea level, static: 1e-3 lbf against a tolerance of 1e-5.
    const TempFile thrust("model_prop", replaced(read(kProp), "1060.0", "1060.001"));
    const auto prop = RunDAVEMLChecks(thrust.path());
    REQUIRE(prop.failedOutputs() > 0);
    CHECK(std::ranges::find(prop.outputs, false, &DAVEMLCheckValue::passed)->varID == "FEX");

    // The table entry behind the nominal cz, off by 1e-5.
    const TempFile force("model_aero", replaced(read(kAero), "-.416", "-.41601"));
    const auto aero = RunDAVEMLChecks(force.path());
    REQUIRE(aero.failedOutputs() > 0);
    const auto bad = std::ranges::find(aero.outputs, false, &DAVEMLCheckValue::passed);
    CHECK(bad->shot == "1 'Nominal'");
    CHECK(bad->varID == "cz");
}

#if AETHERION_HAS_AD
TEST_CASE("DAVE-ML import: the fixture passes, with unit conversion", "[daveml_import]")
{
    const TempFile f("valid", kValid);
    const auto import = ValidateDAVEML(f.path());
    INFO(import.format());
    CHECK(import.diagnostics.empty());
    CHECK(import.modelRevision == "7");
    const auto scalar = GENERATE(DAVEMLCheckScalar::Double, DAVEMLCheckScalar::CppADTape);
    const auto report = RunDAVEMLChecks(f.path(), scalar);
    INFO(report.format());
    CHECK(report.verified());
}
#endif

TEST_CASE("DAVE-ML import: each violation is rejected with its reason", "[daveml_import]")
{
    const auto r = GENERATE(values<Rejection>({
        { "root", "<DAVEfunc xmlns=\"http://daveml.org/2010/DAVEML\">", "<DAVEfunc>", "default namespace" },
        { "xml", "</DAVEfunc>", "", "not well-formed" },
        { "dupvar", "varID=\"b\"", "varID=\"x\"", "duplicate varID" },
        { "noid", "varID=\"b\"", "varID=\"\"", "varID is missing" },
        { "nounits", "varID=\"b\" units=\"nd\"", "varID=\"b\"", "units is missing" },
        { "junk", "initialValue=\"0.5\"", "initialValue=\"0.5abc\"", "initialValue is not a finite number" },
        { "nan", "initialValue=\"0.5\"", "initialValue=\"nan\"", "initialValue is not a finite number" },
        { "overflow", "initialValue=\"0.5\"", "initialValue=\"1e999\"", "initialValue is not a finite number" },
        { "limits", "initialValue=\"0.5\"", "initialValue=\"0.5\" minValue=\"2\" maxValue=\"1\"", "minValue is above" },
        { "attr", "initialValue=\"0.5\"", "initalValue=\"0.5\"", "attribute 'initalValue' is not in the profile" },
        { "element", "<isInput/>", "<isInput/><isSpecial/>", "unknown child element" },
        { "state", "<isInput/>", "<isState/>", "not supported by the profile" },
        { "control", "<isInput/>", "<isControl/>", "not supported by the profile" },
        { "unsorted", "0, 1, 2</bpVals>", "0, 2, 1</bpVals>", "not strictly increasing" },
        { "onebp", "0, 1, 2</bpVals>", "0</bpVals>", "at least two breakpoints" },
        { "bptoken", "0, 1, 2</bpVals>", "0, 1, x2</bpVals>", "is not a finite number" },
        { "short", "0, 10, 30<", "0, 10<", "the breakpoints need 3 values" },
        { "long", "0, 10, 30<", "0, 10, 30, 40<", "the breakpoints need 3 values" },
        { "split", "0, 10, 30<", "0, 10, <b/>30<", "single run of text" },
        { "bpref", "<bpRef bpID=\"X\"/>", "<bpRef bpID=\"Z\"/>", "breakpointDef that is not defined" },
        { "gtref", "griddedTableRef gtID=\"T\"", "griddedTableRef gtID=\"U\"", "griddedTableDef that is not defined" },
        { "axes", "<dependentVarRef", "<independentVarRef varID=\"b\"/><dependentVarRef",
            "independentVarRef must match" },
        { "indep", "independentVarRef varID=\"x\"", "independentVarRef varID=\"q\"",
            "variableDef that is not defined" },
        { "dep", "dependentVarRef varID=\"f\"", "dependentVarRef varID=\"q\"", "variableDef that is not defined" },
        { "discrete", "extrapolate=\"neither\"", "interpolate=\"discrete\"", "only interpolate=\"linear\"" },
        { "spline", "extrapolate=\"neither\"", "interpolate=\"cubicSpline\"", "only interpolate=\"linear\"" },
        { "extrap", "extrapolate=\"neither\"", "extrapolate=\"none\"", "extrapolate must be" },
        { "range", "extrapolate=\"neither\"", "min=\"3\"", "no usable range" },
        { "ungridded", "<griddedTableRef gtID=\"T\"/>", "<ungriddedTableRef utID=\"T\"/>",
            "not supported by the profile" },
        { "operator", "<plus/>", "<exp/>", "unknown operator" },
        { "arity", "<plus/><ci>f</ci><ci>b</ci>", "<divide/><ci>f</ci>", "wrong number of operands" },
        { "unresolved", "<ci>b</ci>", "<ci>nope</ci>", "variableDef that is not defined" },
        // An inactive branch counts as much as the one taken.
        { "inactive", "<otherwise><cn>0</cn>", "<otherwise><apply><exp/><cn>0</cn></apply>", "unknown operator" },
        { "cn", "<cn>10</cn>", "<cn>10 0</cn>", "is not a finite number" },
        { "noelse", "<otherwise><cn>0</cn></otherwise>", "", "must end with <otherwise>" },
        { "cond", "<apply><lt/><ci>x</ci><cn>10</cn></apply>", "<ci>x</ci>", "the condition is not a comparison" },
        { "producers", "varID=\"f\"/>", "varID=\"y\"/>", "more than one producer" },
        { "inputcalc", "<isOutput/>", "<isInput/>", "an input is also computed" },
        { "mathns", " xmlns=\"http://www.w3.org/1998/Math/MathML\"", "", "the namespace is not" },
    }));
    CAPTURE(r.tag);
    const TempFile f(r.tag, replaced(kValid, r.from, r.to));
    const auto report = ValidateDAVEML(f.path());
    CHECK_FALSE(report.ok());
    CHECK_THAT(report.format(), ContainsSubstring(r.reason));
    CHECK_THROWS_AS(DAVEMLModel(f.path(), DAVEMLImportMode::Strict), DAVEMLImportError);
}

TEST_CASE("DAVE-ML import: a comment inside a list of numbers is allowed", "[daveml_import]")
{
    // F16_prop.dml labels its table rows this way.
    const TempFile f("comment", replaced(kValid, "0, 10, 30<", "0, 10, <!-- last --> 30<"));
    CHECK(RunDAVEMLChecks(f.path()).verified());
}

TEST_CASE("DAVE-ML import: a same-step cycle is reported with its path", "[daveml_import]")
{
    // f = table(y) closes y -> f -> y through a table and an expression.
    const TempFile f("cycle", replaced(kValid, "independentVarRef varID=\"x\"", "independentVarRef varID=\"y\""));
    const auto report = ValidateDAVEML(f.path());
    CHECK_FALSE(report.ok());
    CHECK_THAT(report.format(), ContainsSubstring("f -> y -> f"));
}

TEST_CASE("DAVE-ML import: all violations are listed at once", "[daveml_import]")
{
    const TempFile f("many", replaced(replaced(kValid, "0, 1, 2</bpVals>", "0, 2, 1</bpVals>"), "<plus/>", "<exp/>"));
    const auto report = ValidateDAVEML(f.path());
    CHECK(std::ranges::count(report.diagnostics, DAVEMLSeverity::Error, &DAVEMLDiagnostic::severity) == 2);
    CHECK_FALSE(ValidateDAVEML(f.path() + ".missing").ok());
}

#if AETHERION_HAS_AD
TEST_CASE("DAVE-ML model: strict is the default, and a missing input is an error, not zero", "[daveml_import]")
{
    using AD = CppAD::AD<double>;
    const TempFile f("strict", kValid);
    const DAVEMLModel strict(f.path());
    const DAVEMLModel unchecked(f.path(), DAVEMLImportMode::Unchecked);

    CHECK_THROWS_WITH(strict.evaluateRaw(std::unordered_map<std::string, double>{}), ContainsSubstring("'x'"));
    CHECK_THROWS_WITH(strict.evaluateRaw(std::unordered_map<std::string, AD>{}), ContainsSubstring("'x'"));
    const auto all = strict.evaluateRaw(std::unordered_map<std::string, double>{ { "x", 1.0 } });
    CHECK_THAT(all.at("y"), WithinAbs(10.5, 1e-12));
    CHECK_THAT(unchecked.evaluateRaw(std::unordered_map<std::string, double>{}).at("y"), WithinAbs(0.5, 1e-12));

    const TempFile discrete("legacy_discrete",
        replaced(kValid, "extrapolate=\"neither\"", "interpolate=\"discrete\""));
    CHECK_THROWS_AS(DAVEMLModel(discrete.path()), DAVEMLImportError);
    CHECK_THROWS_AS(DAVEMLModel(discrete.path(), DAVEMLImportMode::Legacy), DAVEMLImportError);
}
#endif

TEST_CASE("DAVE-ML binding: an adapter's ports are checked when it is bound", "[daveml_import]")
{
    const TempFile f("bind", kValid);
    const DAVEMLModel strict(f.path());
    const DAVEMLModel legacy(f.path(), DAVEMLImportMode::Legacy);
    const std::array x{ DAVEMLPort{ "x", "rad" } };
    const std::array y{ DAVEMLPort{ "y", "frac" } }; // nd in the file: the same number
    const std::array xDegrees{ DAVEMLPort{ "x", "deg" } };
    const std::array missing{ DAVEMLPort{ "y", "nd" }, DAVEMLPort{ "z", "nd" } };
    const std::array optional{ DAVEMLPort{ "y", "nd" }, DAVEMLPort{ "z", "nd", false } };

    CHECK(strict.bind("test", x, y).fallbacks.empty());
    CHECK(strict.bind("test", x, optional).fallbacks.empty());
    CHECK_THROWS_WITH(strict.bind("test", x, missing),
        ContainsSubstring("'z'") && ContainsSubstring("does not declare"));
    CHECK_THROWS_WITH(strict.bind("test", {}, y), ContainsSubstring("'x'") && ContainsSubstring("does not supply"));
    CHECK_THROWS_WITH(strict.bind("test", xDegrees, y), ContainsSubstring("exchanges this input in 'deg'"));

    // A value for something the file defines itself would be ignored.
    const std::array constant{ DAVEMLPort{ "x", "rad" }, DAVEMLPort{ "b", "nd" } };
    const std::array result{ DAVEMLPort{ "x", "rad" }, DAVEMLPort{ "y", "nd" } };
    CHECK_THROWS_WITH(strict.bind("test", constant, y), ContainsSubstring("'b'") && ContainsSubstring("defines it"));
    CHECK_THROWS_WITH(strict.bind("test", result, y), ContainsSubstring("'y'") && ContainsSubstring("defines it"));
    CHECK(legacy.bind("test", constant, y).fallbacks.size() == 1);
    // An optional port says that the adapter also takes such a file, as F16_gnc.dml computes its own lateral offset.
    const std::array either{ DAVEMLPort{ "x", "rad" }, DAVEMLPort{ "b", "nd", false } };
    CHECK(strict.bind("test", either, y).fallbacks.empty());

    // Legacy reports each replacement, and still refuses the wrong units.
    const auto binding = legacy.bind("test", {}, missing);
    CHECK(binding.zeroInputs == std::vector<std::string>{ "x" });
    CHECK(binding.fallbacks.size() == 2);
    CHECK_THROWS_AS(legacy.bind("test", xDegrees, y), DAVEMLImportError);
}

TEST_CASE("DAVEMLReader: tables are refused, and a chain of calculations settles", "[daveml_import]")
{
    const TempFile table("reader_table", kValid);
    CHECK_THROWS_WITH(DAVEMLReader(table.path()), ContainsSubstring("lookup tables"));

    // v0 = 1, v(k) = v(k-1) + 1, declared from the last to the first. A single
    // pass over the unordered map left some of them stale.
    std::string body;
    for (int k = 20; k > 0; --k)
        body += "<variableDef varID=\"v" + std::to_string(k) +
                "\" units=\"nd\"><calculation><math xmlns=\"http://www.w3.org/1998/Math/MathML\">"
                "<apply><plus/><ci>v" +
                std::to_string(k - 1) + "</ci><cn>1</cn></apply></math></calculation></variableDef>\n";
    const TempFile chain("reader_chain", R"(<DAVEfunc xmlns="http://daveml.org/2010/DAVEML">)" + body +
                                             R"(<variableDef varID="v0" units="nd" initialValue="1"/></DAVEfunc>)");
    DAVEMLReader r(chain.path());
    CHECK(r.getValue("v20") == 21.0);
    r.setInput("v0", 5.0);
    CHECK(r.getValue("v20") == 25.0);
}

#if AETHERION_HAS_AD
TEST_CASE("DAVE-ML check cases: what cannot be compared is a failure", "[daveml_import]")
{
    const auto r = GENERATE(values<Rejection>({
        { "sigmissing", "<signalName>result<", "<signalName>nothing<", "no variableDef has this name" },
        { "sigunits", "<signalName>angle</signalName><signalUnits>deg<",
            "<signalName>angle</signalName><signalUnits>ft<",
            "converts from units" },
        { "sigbogus", "<signalName>angle</signalName><signalUnits>deg<",
            "<signalName>angle</signalName><signalUnits>furlong<", "converts from units" },
        { "sigambiguous", "name=\"lookup\"", "name=\"result\"", "matches more than one" },
        { "tolneg", "<tol>1e-9<", "<tol>-1<", "no valid tolerance" },
        { "tolmissing", "<tol>1e-9</tol>", "", "no valid tolerance" },
        { "valuejunk", "<signalValue>10.5<", "<signalValue>10.5x<", "is not a finite number" },
        { "internal", "<varID>f<", "<varID>g<", "not defined" },
        { "noinput", "<signalName>angle<", "<signalName>bias<", "no input of this name" },
        { "nonfinite", "<apply><plus/><ci>f</ci><ci>b</ci></apply>", "<apply><power/><cn>0</cn><cn>-1</cn></apply>",
            "is not finite" },
    }));
    CAPTURE(r.tag);
    const TempFile f(r.tag, replaced(kValid, r.from, r.to));
    const auto scalar = GENERATE(DAVEMLCheckScalar::Double, DAVEMLCheckScalar::CppADTape);
    const auto report = RunDAVEMLChecks(f.path(), scalar);
    CHECK_FALSE(report.verified());
    CHECK_THAT(report.format(), ContainsSubstring(r.reason));
}
#endif

TEST_CASE("DAVE-ML check cases: a file without any is unverified", "[daveml_import][daveml_data]")
{
    const auto report = RunDAVEMLChecks(kData + "/F16_S119_source/F16_inertia.dml");
    CHECK(report.shots == 0);
    CHECK_FALSE(report.verified());
    CHECK_THAT(report.format(), ContainsSubstring("no check cases"));
}

// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// test_DAVEMLModel.cpp
//
// The model as an engine for any file (ADR-0015): what variables() describes,
// working memory owned by the caller, and expressions of numbers only.
// ------------------------------------------------------------------------------

#include "DAVEMLFixtures.h"

#include <Aetherion/Config.h>
#include <Aetherion/Serialization/DAVEML/DAVEMLCheckRunner.h>
#include <Aetherion/Serialization/DAVEML/DAVEMLModel.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#if AETHERION_HAS_AD
#include <cppad/cppad.hpp>
#endif

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

using namespace Aetherion::Serialization;
using namespace Aetherion::Serialization::DAVEMLFixtures;

namespace {

    using Raw = std::unordered_map<std::string, double>;

    DAVEMLModel load(const std::string& tag, const std::string& body)
    {
        const TempFile file(tag, "<DAVEfunc>\n" + body + "\n</DAVEfunc>\n");
        return DAVEMLModel(file.path(), DAVEMLImportMode::Unchecked);
    }

    DAVEMLVariable described(const DAVEMLModel& model, const std::string& varID)
    {
        const auto all = model.variables();
        const auto at = std::ranges::find(all, varID, &DAVEMLVariable::varID);
        REQUIRE(at != all.end());
        return *at;
    }

    // y = x / 3 where x < 1, else x * 5; a branch, so that two inputs differ in more than their value.
    const std::string kBranch = R"(<calculation><math><piecewise>
        <piece><apply><divide/><ci>x</ci><cn>3</cn></apply><apply><lt/><ci>x</ci><cn>1</cn></apply></piece>
        <otherwise><apply><times/><ci>x</ci><cn>5</cn></apply></otherwise></piecewise></math></calculation>)";

} // namespace

TEST_CASE("DAVE-ML model: variables() describes what the file declares", "[daveml_model]")
{
    const TempFile file("described",
        replaced(kValid, R"(units="nd" initialValue="0.5")", R"(units="nd" initialValue="0.5" minValue="-1")"));
    const DAVEMLModel model(file.path());
    REQUIRE(model.variables().size() == 4);

    const auto x = described(model, "x");
    CHECK((x.role == DAVEMLVariableRole::Input && !x.hasValue && !x.initialValue));
    CHECK((x.name == "angle" && x.units == "rad" && x.line == 4));

    const auto b = described(model, "b");
    CHECK((b.role == DAVEMLVariableRole::Constant && b.hasValue && b.initialValue == 0.5 && b.line == 5));
    CHECK((b.minValue == -1.0 && b.maxValue == std::numeric_limits<double>::infinity()));

    CHECK(described(model, "f").role == DAVEMLVariableRole::Table);
    const auto y = described(model, "y");
    CHECK((y.role == DAVEMLVariableRole::Calculated && y.hasValue && y.line == 7));

    // In the order of evaluation.
    const auto position = [&](const std::string& id) {
        return std::ranges::find(model.variables(), id, &DAVEMLVariable::varID) - model.variables().begin();
    };
    CHECK((position("x") < position("f") && position("f") < position("y") && position("b") < position("y")));
}

TEST_CASE("DAVE-ML model: an input with a default is an input that need not be supplied", "[daveml_model]")
{
    const auto model = load("default",
        R"(<variableDef name="x" varID="x" units="nd" initialValue="2"><isInput/></variableDef>)" +
            calculated("y", binary("plus", ci("x"), "<cn>1</cn>")));
    const auto x = described(model, "x");
    CHECK((x.role == DAVEMLVariableRole::Input && x.hasValue && x.initialValue == 2.0));
    CHECK(model.evaluateRaw(Raw{}).at("y") == 3.0);
    CHECK(model.evaluateRaw(Raw{ { "x", 5.0 } }).at("y") == 6.0);
}

TEST_CASE("DAVE-ML model: a path that is no file is an error", "[daveml_model]")
{
    const auto directory = std::filesystem::temp_directory_path().string();
    for (const auto mode : { DAVEMLImportMode::Strict, DAVEMLImportMode::Unchecked }) {
        CHECK_THROWS_AS(DAVEMLModel(directory + "/_ae_no_such_file.dml", mode), std::runtime_error);
        CHECK_THROWS_AS(DAVEMLModel(directory, mode), std::runtime_error);
    }
}

TEST_CASE("DAVE-ML workspace: evaluations in turn do not see each other", "[daveml_model][workspace]")
{
    const auto model = load("interleaved",
        input("x") + R"(<variableDef name="y" varID="y" units="nd">)" + kBranch + "</variableDef>");
    constexpr std::array in{ DAVEMLPort{ "x", "nd" } };
    constexpr std::array out{ DAVEMLPort{ "y", "nd" } };
    const auto binding = model.bind("test", in, out);
    DAVEMLWorkspace<double> a, b;
    const auto at = [&](double x, DAVEMLWorkspace<double>& w) {
        std::array<double, 1> y{};
        model.evaluateBound<double>(binding, std::array{ x }, y, w);
        return y[0];
    };
    CHECK(at(0.3, a) == 0.3 / 3.0);
    CHECK(at(2.0, b) == 10.0);
    CHECK(at(0.6, a) == 0.6 / 3.0);
    CHECK(at(4.0, a) == 20.0); // the other branch, in the same memory
    CHECK(at(0.3, b) == 0.3 / 3.0);

    // It grows once, moves, and is usable again after a move.
    const auto bytes = a.bytes();
    CHECK(bytes > 0);
    at(0.1, a);
    CHECK(a.bytes() == bytes);
    DAVEMLWorkspace<double> moved = std::move(a);
    CHECK(moved.bytes() == bytes);
    a = DAVEMLWorkspace<double>{};
    CHECK(at(4.0, a) == 20.0);
    CHECK(at(4.0, moved) == 20.0);
}

TEST_CASE("DAVE-ML workspace: an evaluation that fails leaves it usable", "[daveml_model][workspace]")
{
    const TempFile file("strict_ws", kValid);
    const DAVEMLModel model(file.path());
    constexpr std::array in{ DAVEMLPort{ "x", "rad" } };
    constexpr std::array out{ DAVEMLPort{ "y", "nd" } };
    const auto binding = model.bind("test", in, out);
    DAVEMLWorkspace<double> w;
    std::array<double, 1> y{};
    CHECK_THROWS_AS(model.evaluateBound<double>(binding, std::array{ 1.0, 0.5 }, y, w), std::invalid_argument);
    model.evaluateBound<double>(binding, std::array{ 1.0 }, y, w);
    CHECK(y[0] == 10.5);
}

#if AETHERION_HAS_AD
TEST_CASE("DAVE-ML workspace: one workspace serves one tape after another", "[daveml_model][workspace][cppad]")
{
    using AD = CppAD::AD<double>;
    const auto model = load("tapes",
        input("x") + R"(<variableDef name="y" varID="y" units="nd">)" + kBranch + "</variableDef>");
    constexpr std::array in{ DAVEMLPort{ "x", "nd" } };
    constexpr std::array out{ DAVEMLPort{ "y", "nd" } };
    const auto binding = model.bind("test", in, out);
    DAVEMLWorkspace<AD> w; // outlives both tapes
    const auto record = [&](double at) {
        std::vector<AD> x{ AD(at) }, y(1);
        CppAD::Independent(x);
        model.evaluateBound<AD>(binding, x, y, w);
        return CppAD::ADFun<double>(x, y);
    };
    auto low = record(0.3);
    auto high = record(2.0);
    CHECK(low.Jacobian(std::vector<double>{ 0.3 })[0] == 1.0 / 3.0);
    CHECK(high.Jacobian(std::vector<double>{ 2.0 })[0] == 5.0);

    // The branch belongs to the tape: CppAD counts the comparison that would now go the other way.
    low.compare_change_count(1);
    low.Forward(0, std::vector<double>{ 0.5 });
    CHECK(low.compare_change_number() == 0);
    low.Forward(0, std::vector<double>{ 2.0 });
    CHECK(low.compare_change_number() == 1);
}
#endif

TEST_CASE("DAVE-ML plan: an expression of numbers becomes its value", "[daveml_model][plan]")
{
    const std::string degrees = binary("divide", "<cn>180</cn>", "<cn>3.141592653589793</cn>");
    const std::string sum = binary("plus", binary("times", "<cn>0.1</cn>", "<cn>3</cn>"), "<cn>0.2</cn>");
    const auto folded = load("folded",
        input("x") + calculated("y", binary("times", ci("x"), binary("plus", degrees, sum))) +
            calculated("z", sum) + R"(<variableDef name="k" varID="k" units="nd" initialValue="2"/>)" +
            calculated("fixed", binary("times", ci("k"), "<cn>3</cn>")) +
            R"(<variableDef name="d" varID="d" units="nd" initialValue="2"><isInput/></variableDef>)" +
            calculated("live", binary("times", ci("d"), "<cn>3</cn>")));
    const auto values = folded.evaluateRaw(Raw{ { "x", 0.7 } });
    CHECK(values.at("y") == 0.7 * (180.0 / 3.141592653589793 + (0.1 * 3.0 + 0.2)));
    CHECK(values.at("z") == 0.1 * 3.0 + 0.2);

    // So does a constant of the file, which no caller can replace; an input with a default is not one.
    CHECK(values.at("fixed") == 6.0);
    CHECK(values.at("live") == 6.0);
    CHECK(folded.evaluateRaw(Raw{ { "x", 0.7 }, { "d", 5.0 } }).at("live") == 15.0);

    // The limits of a constant are applied before it is used.
    const auto limited = load("limited",
        R"(<variableDef name="k" varID="k" units="nd" initialValue="9" maxValue="4"/>)" +
            calculated("y", binary("times", ci("k"), "<cn>2</cn>")));
    CHECK((limited.evaluateRaw(Raw{}).at("k") == 4.0 && limited.evaluateRaw(Raw{}).at("y") == 8.0));

    // An undefined operation is what it was: the value, not an error at load.
    const auto undefined = load("undefined", calculated("y", "<apply><sqrt/><cn>-1</cn></apply>"));
    CHECK(std::isnan(undefined.evaluateRaw(Raw{}).at("y")));

    // A division by zero is not done at load; here it is never selected. The sanitizer job stops if it is done.
    const auto guarded = load("guarded",
        input("x") + calculated("y",
                         "<piecewise><piece>" + binary("divide", "<cn>1</cn>", "<cn>0</cn>") +
                             binary("lt", ci("x"), "<cn>0</cn>") + "</piece><otherwise><cn>7</cn></otherwise></piecewise>"));
    CHECK(guarded.evaluateRaw(Raw{ { "x", 1.0 } }).at("y") == 7.0);
}

TEST_CASE("DAVE-ML model: every bundled file is described and evaluates with a kept workspace",
    "[daveml_model][daveml_data]")
{
    const std::string file = GENERATE("F16_S119_source/F16_aero.dml", "F16_S119_source/F16_prop.dml",
        "F16_S119_source/F16_control.dml", "F16_S119_source/F16_gnc.dml", "TwoStageRocket_S119_source/twostage_aero.dml",
        "TwoStageRocket_S119_source/twostage_prop.dml");
    CAPTURE(file);
    const DAVEMLModel model(std::string(DAVEML_DATA_DIR) + "/" + file);
    CHECK(model.planBytes() > sizeof(double) * model.variables().size());

    std::vector<DAVEMLPort> in, out;
    Raw named;
    std::vector<double> x;
    for (const auto& v : model.variables()) {
        CHECK(v.line > 0);
        if (v.role == DAVEMLVariableRole::Input) {
            x.push_back(v.initialValue.value_or(1.0 + 0.1 * static_cast<double>(x.size())));
            in.push_back({ v.varID, v.units });
            named[v.varID] = x.back();
        } else if (v.role != DAVEMLVariableRole::Constant) {
            out.push_back({ v.varID, v.units });
        }
    }
    REQUIRE((!in.empty() && !out.empty()));
    const auto binding = model.bind("test", in, out);
    const auto expected = model.evaluateRaw(named);
    DAVEMLWorkspace<double> w;
    std::vector<double> y(out.size());
    for (int repeat = 0; repeat < 2; ++repeat) {
        model.evaluateBound<double>(binding, x, y, w);
        for (std::size_t i = 0; i < y.size(); ++i) CHECK(y[i] == expected.at(std::string(out[i].varID)));
    }
}

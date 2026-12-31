// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// ADR-0015: a model evaluates the same whatever order its file declares things
// in, an expression that is not selected cannot spoil a result, two uses of one
// table keep limits of their own, and evaluations do not see each other.

#include <Aetherion/Config.h>
#include <Aetherion/Serialization/DAVEML/DAVEMLAeroModel.h>
#include <Aetherion/Serialization/DAVEML/DAVEMLReader.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#if AETHERION_HAS_AD
#include <cppad/cppad.hpp>
#endif

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <random>
#include <string>
#include <system_error>
#include <thread>
#include <unordered_map>
#include <vector>

using namespace Aetherion::Serialization;
using Catch::Matchers::ContainsSubstring;

namespace {

    using Raw = std::unordered_map<std::string, double>;

    /// The file in a temporary directory, removed again.
    class TempFile final
    {
    public:
        TempFile(const std::string& tag, const std::string& text)
            : m_path(std::filesystem::temp_directory_path() / ("_ae_test_daveml_plan_" + tag + ".dml"))
        {
            std::ofstream(m_path) << text;
        }
        ~TempFile()
        {
            std::error_code ignored;
            std::filesystem::remove(m_path, ignored);
        }
        TempFile(const TempFile&) = delete;
        TempFile& operator=(const TempFile&) = delete;
        TempFile(TempFile&&) = delete;
        TempFile& operator=(TempFile&&) = delete;
        [[nodiscard]] std::string path() const { return m_path.string(); }

    private:
        std::filesystem::path m_path;
    };

    DAVEMLAeroModel load(const std::string& tag, const std::string& body)
    {
        const TempFile file(tag, "<DAVEfunc>\n" + body + "\n</DAVEfunc>\n");
        return DAVEMLAeroModel(file.path(), DAVEMLImportMode::Unchecked);
    }

    std::string input(const std::string& id)
    {
        return std::format(R"(<variableDef name="{0}" varID="{0}" units="nd"><isInput/></variableDef>)", id);
    }
    std::string calculated(const std::string& id, const std::string& math)
    {
        return std::format(R"(<variableDef name="{0}" varID="{0}" units="nd"><calculation><math>{1}</math></calculation></variableDef>)", id, math);
    }
    std::string binary(const std::string& op, const std::string& a, const std::string& b)
    {
        return std::format("<apply><{}/>{}{}</apply>", op, a, b);
    }
    std::string ci(const std::string& id) { return "<ci>" + id + "</ci>"; }

    std::string joined(const std::vector<std::string>& parts)
    {
        std::string out;
        for (const auto& p : parts) out += p + "\n";
        return out;
    }

} // namespace

TEST_CASE("DAVE-ML plan: the order of declaration does not matter", "[daveml_aero][plan]")
{
    // x -> c1 = x / 3 -> c2 = c1 / 3 + x -> ... : rounding shows any stale or repeated step.
    constexpr int kLength = 12;
    std::vector<std::string> parts{ input("x") };
    for (int i = 1; i <= kLength; ++i) {
        const std::string before = i == 1 ? "x" : std::format("c{}", i - 1);
        parts.push_back(calculated(std::format("c{}", i),
            binary("plus", binary("divide", ci(before), "<cn>3</cn>"), ci("x"))));
    }
    double expected = 0.7;
    for (int i = 0; i < kLength; ++i) expected = expected / 3.0 + 0.7;

    const auto evaluated = [&](const std::string& tag) {
        const auto model = load(tag, joined(parts));
        CHECK(model.evaluateRaw(Raw{ { "x", -4.0 } }).at("c12") != expected); // then with another input
        return model.evaluateRaw(Raw{ { "x", 0.7 } }).at("c12");
    };
    CHECK(evaluated("forward") == expected);
    std::ranges::reverse(parts);
    CHECK(evaluated("backward") == expected);
    std::mt19937 g(3);
    for (int n = 0; n < 5; ++n) {
        std::ranges::shuffle(parts, g);
        CHECK(evaluated("shuffled") == expected);
    }
}

TEST_CASE("DAVE-ML plan: an expression that is not selected is not evaluated", "[daveml_aero][plan]")
{
    // x > 0: 1 / x, otherwise 0; and the missing variable of the second piece is never read.
    const auto model = load("inactive", input("x") + calculated("y", "<piecewise><piece>" + binary("divide", "<cn>1</cn>", ci("x")) + binary("gt", ci("x"), "<cn>0</cn>") + "</piece><piece>" + ci("ghost") + binary("lt", ci("x"), "<cn>-5</cn>") + "</piece><otherwise><cn>0</cn></otherwise></piecewise>"));
    CHECK(model.evaluateRaw(Raw{ { "x", 4.0 } }).at("y") == 0.25);
    CHECK(model.evaluateRaw(Raw{ { "x", 0.0 } }).at("y") == 0.0);
    REQUIRE_THROWS_WITH(model.evaluateRaw(Raw{ { "x", -6.0 } }), ContainsSubstring("ghost"));

#if AETHERION_HAS_AD
    // The derivative at the point where the other branch would be infinite.
    using AD = CppAD::AD<double>;
    std::vector<AD> x{ 0.0 };
    CppAD::Independent(x);
    const std::vector<AD> y{ model.evaluateRaw(std::unordered_map<std::string, AD>{ { "x", x[0] } }).at("y") };
    CppAD::ADFun<double> f(x, y);
    CHECK(f.Reverse(1, std::vector<double>{ 1.0 })[0] == 0.0);
#endif
}

TEST_CASE("DAVE-ML plan: two uses of one table keep limits of their own", "[daveml_aero][plan]")
{
    const std::string function = R"(<function name="{0}">
        <independentVarRef varID="x" extrapolate="{1}"/><dependentVarRef varID="{0}"/>
        <functionDefn><griddedTableRef gtID="square"/></functionDefn></function>)";
    const auto model = load("shared", input("x") + R"(
        <variableDef name="held" varID="held" units="nd"/><variableDef name="free" varID="free" units="nd"/>
        <breakpointDef bpID="b"><bpVals>0, 1, 2</bpVals></breakpointDef>
        <griddedTableDef gtID="square"><breakpointRefs><bpRef bpID="b"/></breakpointRefs>
            <dataTable>0, 1, 4</dataTable></griddedTableDef>)" +
                                          std::vformat(function, std::make_format_args("held", "neither")) + std::vformat(function, std::make_format_args("free", "both")));
    const auto at = [&](double x) { return model.evaluateRaw(Raw{ { "x", x } }); };
    CHECK((at(1.5).at("held") == 2.5 && at(1.5).at("free") == 2.5));
    CHECK((at(3.0).at("held") == 4.0 && at(3.0).at("free") == 7.0));
    CHECK((at(-1.0).at("held") == 0.0 && at(-1.0).at("free") == -1.0));
}

TEST_CASE("DAVE-ML plan: evaluations of one model do not see each other", "[daveml_aero][plan]")
{
    // The F-16 file, evaluated by several threads at points of their own, against one after the other.
    const DAVEMLAeroModel model(DAVEML_AERO_FILE);
    const DAVEMLAeroModel copy = model; // shares the plan
    constexpr int kThreads = 4, kPoints = 200;
    const auto point = [](int thread, int k) {
        DAVEMLAeroModel::Inputs<double> in;
        in.vt_fps = 300.0 + thread;
        in.alpha_deg = -15.0 + 0.3 * k + thread;
        in.beta_deg = 0.1 * (k % 60) - 3.0;
        in.q_rps = 0.01 * thread;
        in.el_deg = 10.0 - 0.1 * k;
        return in;
    };
    std::vector<std::vector<double>> together(kThreads, std::vector<double>(kPoints));
    {
        std::vector<std::jthread> threads;
        threads.reserve(kThreads);
        for (int t = 0; t < kThreads; ++t)
            threads.emplace_back([&, t] {
                for (int k = 0; k < kPoints; ++k) together[t][k] = (t % 2 ? copy : model).evaluate(point(t, k)).cm;
            });
    }
    for (int t = 0; t < kThreads; ++t)
        for (int k = 0; k < kPoints; ++k) REQUIRE(together[t][k] == model.evaluate(point(t, k)).cm);
}

TEST_CASE("DAVE-ML plan: ports bound by position give what names give", "[daveml_aero][plan]")
{
    const DAVEMLAeroModel model(DAVEML_AERO_FILE);
    // Another order than the file's, an optional port it does not have on each side.
    constexpr std::array inputs{ DAVEMLPort{ "el", "deg" }, DAVEMLPort{ "nothing", "nd", false },
        DAVEMLPort{ "alpha", "deg" }, DAVEMLPort{ "vt", "ft_s" }, DAVEMLPort{ "beta", "deg" }, DAVEMLPort{ "p", "rad_s" },
        DAVEMLPort{ "q", "rad_s" }, DAVEMLPort{ "r", "rad_s" }, DAVEMLPort{ "ail", "deg" }, DAVEMLPort{ "rdr", "deg" } };
    constexpr std::array outputs{ DAVEMLPort{ "cn", "nd" }, DAVEMLPort{ "absent", "nd", false }, DAVEMLPort{ "cz", "nd" } };
    const auto binding = model.bind("test", inputs, outputs);

    const std::array<double, inputs.size()> x{ -3.0, 7.0, 4.0, 500.0, 1.5, 0.1, -0.05, 0.02, 2.0, -1.0 };
    Raw named;
    for (std::size_t i = 0; i < x.size(); ++i) named[std::string(inputs[i].varID)] = x[i];
    const auto expected = model.evaluateRaw(named);

    std::array<double, outputs.size()> y{ 9.0, 9.0, 9.0 };
    const DAVEMLAeroModel copy = model; // NOLINT(performance-unnecessary-copy-initialization): a copy is the same model
    copy.evaluateBound<double>(binding, x, y);
    CHECK((y[0] == expected.at("cn") && y[1] == 0.0 && y[2] == expected.at("cz")));

    // The same file loaded again may be another revision of it.
    const DAVEMLAeroModel other(DAVEML_AERO_FILE);
    REQUIRE_THROWS_WITH(other.evaluateBound<double>(binding, x, y), ContainsSubstring("another model"));
    REQUIRE_THROWS_WITH(model.evaluateBound<double>(DAVEMLBinding{}, x, y), ContainsSubstring("another model"));
    std::array<double, 2> tooFew{};
    REQUIRE_THROWS_WITH(model.evaluateBound<double>(binding, x, tooFew), ContainsSubstring("10 and 3 bound"));
}

TEST_CASE("DAVE-ML plan: copies of a reader are independent", "[daveml][plan]")
{
    std::string body = calculated("c", binary("plus", ci("b"), "<cn>1</cn>")) + calculated("b", binary("times", ci("a"), ci("x"))) + R"(<variableDef name="a" varID="a" units="nd" initialValue="2"/>)" + input("x");
    for (std::size_t at = 0; (at = body.find("<math>", at)) != std::string::npos; at += 6)
        body.replace(at, 6, R"(<math xmlns="http://www.w3.org/1998/Math/MathML">)");
    const TempFile file("reader", R"(<DAVEfunc xmlns="http://daveml.org/2010/DAVEML">)" + body + "</DAVEfunc>");
    DAVEMLReader r(file.path());
    CHECK_THROWS(r.getValue("c")); // x has no value yet
    DAVEMLReader copy = r;
    r.setInput("x", 3.0);
    copy.setInput("x", 10.0);
    CHECK((r.getValue("b") == 6.0 && r.getValue("c") == 7.0));
    CHECK((copy.getValue("b") == 20.0 && copy.getValue("c") == 21.0));
    r.setInput("a", 4.0);
    CHECK((r.getValue("c") == 13.0 && copy.getValue("c") == 21.0));
}

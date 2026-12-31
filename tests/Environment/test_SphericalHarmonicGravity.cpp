// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// test_SphericalHarmonicGravity.cpp
//
// Reference values: tests/Environment/data/gravity_reference.py, which sums the
// textbook series with 40 digits and differentiates the potential numerically.
// ------------------------------------------------------------------------------

#include <Aetherion/Config.h>
#include <Aetherion/Environment/Gravity.h>
#include <Aetherion/Environment/SphericalHarmonicGravity.h>
#include <Aetherion/Environment/WGS84.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#if AETHERION_HAS_AD
#include <cppad/cppad.hpp>
#endif

#include <cmath>
#include <cstddef>
#include <filesystem>
#include <format>
#include <fstream>
#include <numbers>
#include <random>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

using Aetherion::Environment::SphericalHarmonicField;
using Vec = Aetherion::Environment::Vec3<double>;
using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

    struct Reference
    {
        std::size_t degree;
        Vec r;
        Vec g;
        double U;
    };

    const std::vector<Reference> kReference{
        { 4, { -4292653.41, 955168.47, 5139356.57 }, { 5.51389488132750008, -1.22687630618174291, -6.62060285846681249 }, 58908565.7375772552 },
        { 4, { 6778137.0, 0.0, 0.0 }, { -8.6884700974763224, 0.0000229991736451619011, 0.0000741184788315438416 }, 58835110.6013035858 },
        { 4, { 1000.0, -2000.0, 6700000.0 }, { -0.0012536591729552874, 0.0026146837867944614, -8.85349283479249565 }, 59434439.5264023304 },
        { 4, { 3000000.0, -5000000.0, -3500000.0 }, { -3.80009327689184624, 6.33344713618986251, 4.44611533236173713 }, 58617180.0890874316 },
        { 8, { -4292653.41, 955168.47, 5139356.57 }, { 5.5139600969193566, -1.22684901435399204, -6.62057873844044368 }, 58908602.8167698707 },
        { 8, { 6778137.0, 0.0, 0.0 }, { -8.68849766613257644, -0.0000378541272968705251, 0.0000221254395873832813 }, 58835151.078305763 },
        { 8, { 1000.0, -2000.0, 6700000.0 }, { -0.00122771971883209893, 0.00262960230278123102, -8.85350547403921133 }, 59434448.8628060147 },
        { 8, { 3000000.0, -5000000.0, -3500000.0 }, { -3.80011018261965534, 6.33342961489746255, 4.44611128845346592 }, 58617169.8627604045 },
    };

    /// A model file, removed again on destruction.
    class TempFile final
    {
    public:
        explicit TempFile(const std::string& text)
            : m_path(std::filesystem::temp_directory_path() / std::format("_ae_gravity_{:08x}.gfc", std::random_device{}()))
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

        [[nodiscard]] const std::filesystem::path& path() const noexcept { return m_path; }

    private:
        std::filesystem::path m_path;
    };

    const std::string kHeader = "a comment\nproduct_type gravity_field\nmodelname TINY\nearth_gravity_constant 0.3986004415E+15\n"
                                "radius 6378136.3\nmax_degree 2\nerrors no\nnorm fully_normalized\nend_of_head ===\n";
    const std::string kDegree2 = "gfc 2 0 -0.484165D-03 0.0\ngfc 2 1 -0.2E-09 +0.14E-08\ngfc 2 2 0.2439E-05 -0.1400E-05\n";

} // namespace

TEST_CASE("SphericalHarmonicField: agrees with an independent evaluation", "[gravity][harmonics]")
{
    for (const auto& ref : kReference) {
        CAPTURE(ref.degree, ref.r[0], ref.r[1], ref.r[2]);
        const auto field = SphericalHarmonicField::GemT1(ref.degree);
        const Vec g = field.acceleration(ref.r);
        for (std::size_t i = 0; i < 3; ++i) CHECK_THAT(g[i], WithinAbs(ref.g[i], 2e-14));
        CHECK_THAT(field.potential(ref.r), WithinRel(ref.U, 1e-15));
    }
}

TEST_CASE("SphericalHarmonicField: contains the models that were there before", "[gravity][harmonics]")
{
    namespace Env = Aetherion::Environment;
    const Vec r{ 4.1e6, -3.3e6, 4.4e6 };
    const double mu = Env::WGS84::kGM_m3_s2, a = Env::WGS84::kSemiMajorAxis_m;

    const SphericalHarmonicField central("central", mu, a, 0, {});
    const SphericalHarmonicField oblate("J2", mu, a, 2, { { 2, 0, -Env::WGS84::kJ2 / std::sqrt(5.0), 0.0 } });
    const Vec g0 = central.acceleration(r), g2 = oblate.acceleration(r);
    const Vec e0 = Env::CentralGravity(r), e2 = Env::J2(r);
    for (std::size_t i = 0; i < 3; ++i) {
        CHECK_THAT(g0[i], WithinAbs(e0[i], 1e-14));
        CHECK_THAT(g2[i], WithinAbs(e2[i], 1e-14));
    }
}

TEST_CASE("SphericalHarmonicField: regular on the polar axis", "[gravity][harmonics]")
{
    const auto field = SphericalHarmonicField::GemT1();
    const Vec at = field.acceleration(Vec{ 0.0, 0.0, 6.7e6 });
    const Vec near = field.acceleration(Vec{ 1e-3, 0.0, 6.7e6 });
    for (std::size_t i = 0; i < 3; ++i) {
        CHECK(std::isfinite(at[i]));
        CHECK_THAT(at[i], WithinAbs(near[i], 1e-8));
    }
}

#if AETHERION_HAS_AD
TEST_CASE("SphericalHarmonicField: the acceleration is the gradient of a harmonic potential", "[gravity][harmonics][cppad]")
{
    using AD = CppAD::AD<double>;
    const auto field = SphericalHarmonicField::GemT1();
    const auto at = GENERATE(std::vector<double>{ -4.3e6, 0.9e6, 5.1e6 }, std::vector<double>{ 10.0, 20.0, -6.8e6 });

    std::vector<AD> x(at.begin(), at.end());
    CppAD::Independent(x);
    const std::vector<AD> u{ field.potential(Aetherion::Environment::Vec3<AD>{ x[0], x[1], x[2] }) };
    CppAD::ADFun<double> U(x, u);
    std::vector<AD> y(at.begin(), at.end());
    CppAD::Independent(y);
    const auto a = field.acceleration(Aetherion::Environment::Vec3<AD>{ y[0], y[1], y[2] });
    CppAD::ADFun<double> G(y, std::vector<AD>{ a[0], a[1], a[2] });

    const auto gradient = U.Jacobian(at);
    const Vec g = field.acceleration(Vec{ at[0], at[1], at[2] });
    for (std::size_t i = 0; i < 3; ++i) CHECK_THAT(gradient[i], WithinAbs(g[i], 5e-14));

    // Laplace's equation and a symmetric gradient; the terms are about 3e-6 1/s^2.
    const auto J = G.Jacobian(at);
    CHECK_THAT(J[0] + J[4] + J[8], WithinAbs(0.0, 1e-19));
    CHECK_THAT(J[1], WithinAbs(J[3], 1e-19));
    CHECK_THAT(J[2], WithinAbs(J[6], 1e-19));
    CHECK_THAT(J[5], WithinAbs(J[7], 1e-19));
}
#endif

TEST_CASE("SphericalHarmonicField: a high degree stays finite at every latitude", "[gravity][harmonics]")
{
    std::vector<SphericalHarmonicField::Coefficient> c;
    for (std::size_t n = 2; n <= 180; ++n)
        for (std::size_t m = 0; m <= n; ++m)
            c.push_back({ n, m, 1e-5 / static_cast<double>(n * n), -1e-5 / static_cast<double>(n * n) });
    const SphericalHarmonicField field("kaula", 3.986004415e14, 6378136.3, 180, c);
    for (int k = 0; k <= 180; ++k) {
        const double latitude = (k - 90) * std::numbers::pi / 180.0;
        const Vec g = field.acceleration(Vec{ 6.6e6 * std::cos(latitude), 0.0, 6.6e6 * std::sin(latitude) });
        CHECK_THAT(std::hypot(g[0], g[1], g[2]), WithinAbs(9.15, 0.1));
    }
}

TEST_CASE("SphericalHarmonicField: a model file is read, and truncated", "[gravity][icgem]")
{
    const TempFile file(kHeader + kDegree2);
    const auto field = SphericalHarmonicField::FromIcgem(file.path(), 2);
    CHECK((field.name() == "TINY" && field.maxDegree() == 2));
    CHECK((field.mu() == 0.3986004415e15 && field.radius() == 6378136.3));
    CHECK((field.C(0, 0) == 1.0 && field.C(2, 0) == -0.484165e-3 && field.S(2, 1) == 0.14e-8 && field.S(2, 2) == -0.14e-5));
    CHECK(SphericalHarmonicField::FromIcgem(file.path(), 0).maxDegree() == 0);
}

TEST_CASE("SphericalHarmonicField: a file that cannot be used says why", "[gravity][icgem]")
{
    const auto read = [](const std::string& text, std::size_t degree) {
        const TempFile file(text);
        return SphericalHarmonicField::FromIcgem(file.path(), degree);
    };
    CHECK_THROWS_WITH(read(kHeader + kDegree2, 3), ContainsSubstring("(3,0)"));
    CHECK_THROWS_WITH(read(kHeader + kDegree2 + "gfct 2 0 1 0\n", 2), ContainsSubstring("time-variable"));
    CHECK_THROWS_WITH(read(kHeader + "gfc 2 0 abc 0\n", 2), ContainsSubstring("not a number"));
    CHECK_THROWS_WITH(read("norm unnormalized\nend_of_head\n", 2), ContainsSubstring("fully normalised"));
    CHECK_THROWS_WITH(read("gfc 2 0 1 0\n", 2), ContainsSubstring("end_of_head"));
    CHECK_THROWS_AS(SphericalHarmonicField::FromIcgem("_ae_no_such_file.gfc", 2), std::runtime_error);
}

TEST_CASE("SphericalHarmonicField: rejects values that make no field", "[gravity][harmonics]")
{
    CHECK_THROWS_AS(SphericalHarmonicField::GemT1(9), std::invalid_argument);
    CHECK_THROWS_AS(SphericalHarmonicField("x", -1.0, 1.0, 2, {}), std::invalid_argument);
    CHECK_THROWS_AS(SphericalHarmonicField("x", 1.0, 1.0, 2, { { 1, 2, 0.0, 0.0 } }), std::invalid_argument);
    CHECK_THROWS_AS(SphericalHarmonicField("x", 1.0, 1.0, 2, { { 2, 2, NAN, 0.0 } }), std::invalid_argument);
}

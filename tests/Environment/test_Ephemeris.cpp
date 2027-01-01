// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// test_Ephemeris.cpp
//
// Positions of the Sun and the Moon, and their gravity (ADR-0019).
// ------------------------------------------------------------------------------

#include <Aetherion/Config.h>
#include <Aetherion/Environment/Ephemeris.h>

#include <catch2/catch_test_macros.hpp>

#if AETHERION_HAS_AD
#include <cppad/cppad.hpp>
#endif

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

using namespace Aetherion::Environment;

namespace {

    using V = Vec3<double>;

    double distance(const V& a, const V& b)
    {
        return std::hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    }

    std::vector<EphemerisArc> nasaEpoch()
    {
        return ReadEphemerisArcs(EPHEMERIS_DATA_DIR "/de405_2007-11-19.txt");
    }

    /// Writes a file for the reader; removed at the end of the test.
    class TempFile
    {
    public:
        explicit TempFile(const std::string& text)
            : m_path(std::filesystem::temp_directory_path() / "aetherion_test_ephemeris.txt")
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
        [[nodiscard]] const std::filesystem::path& path() const { return m_path; }

    private:
        std::filesystem::path m_path;
    };

    constexpr double kSunMu = 1.3271244e20, kMoonMu = 4.90266e12; // NASA/TM-2015-218675 Vol. II, Table 73

} // namespace

TEST_CASE("EphemerisTime: seconds past J2000", "[ephemeris]")
{
    using namespace std::chrono;
    // J2000 itself is 2000-01-01 11:58:55.816 UTC, with 32 leap seconds.
    CHECK(std::abs(EphemerisTime(sys_days{ year{ 2000 } / 1 / 1 } + 11h + 58min + 55s + 816ms, 32)) < 1e-6);
    // The epoch of NASA's orbital cases: Julian date 2454424.5 UTC.
    CHECK(std::abs(EphemerisTime(sys_days{ year{ 2007 } / 11 / 20 }, 33) - (2879.5 * 86400.0 + 65.184)) < 1e-6);
}

TEST_CASE("EphemerisArc: DE405 as jplephem reads it", "[ephemeris]")
{
    const auto arcs = nasaEpoch();
    REQUIRE(arcs.size() == 2);
    REQUIRE(arcs[0].body() == "SUN");
    REQUIRE(arcs[1].body() == "MOON");

    // tools/ephemeris/make_arc.py, geocentric(): 0, 0.123456 and 3 days into the window. The epoch is
    // the start of the window, or zero.
    const double begin = arcs[0].begin();
    CHECK(distance(arcs[0].position(begin, 0.0), { -82345727773.446, -112675967448.412, -48848309428.625 }) < 0.2);
    CHECK(distance(arcs[0].position(begin, 10666.5984), { -82076406357.115, -112836857771.966, -48918048374.849 }) < 0.2);
    CHECK(distance(arcs[0].position(0.0, begin + 259200.0), { -75696370111.245, -116434645753.764, -50477560897.344 }) < 0.2);
    CHECK(distance(arcs[1].position(begin, 0.0), { 351823939.632, -123507261.546, -49561931.105 }) < 0.1);
    CHECK(distance(arcs[1].position(begin, 10666.5984), { 354896174.869, -114123763.865, -44449562.836 }) < 0.1);
    CHECK(distance(arcs[1].position(0.0, begin + 259200.0), { 333528744.586, 115206466.194, 76074575.433 }) < 0.1);
}

TEST_CASE("EphemerisArc: nothing outside the window", "[ephemeris]")
{
    const auto moon = nasaEpoch().at(1);
    CHECK_NOTHROW(moon.position(moon.begin(), 0.0));
    CHECK_NOTHROW(moon.position(moon.end(), 0.0));
    CHECK_THROWS_AS(moon.position(moon.begin(), -1.0), std::out_of_range);
    CHECK_THROWS_AS(moon.position(moon.end(), 1.0), std::out_of_range);
    CHECK_THROWS_AS(moon.position(0.0, std::nan("")), std::out_of_range);

    CHECK_THROWS_AS(EphemerisArc("X", 1.0, 1.0, { { 1.0, 0.0, 0.0 } }), std::invalid_argument);
    CHECK_THROWS_AS(EphemerisArc("X", 0.0, 1.0, {}), std::invalid_argument);
    CHECK_THROWS_AS(EphemerisArc("X", 0.0, 1.0, { { std::nan(""), 0.0, 0.0 } }), std::invalid_argument);
}

TEST_CASE("ReadEphemerisArcs: refuses what it does not understand", "[ephemeris]")
{
    CHECK_THROWS_AS(ReadEphemerisArcs("no_such_file.txt"), std::runtime_error);
    for (const char* text : { "", "# only a comment\n", "orbit SUN 0 1 0\n1 2 3\n", "arc SUN 0 1\n1 2 3\n",
             "arc SUN 0 1 1\n1 2 3\n", "arc SUN 0 1 0\n1 2\n" }) {
        const TempFile file(text);
        CAPTURE(text);
        CHECK_THROWS_AS(ReadEphemerisArcs(file.path()), std::runtime_error);
    }
    const TempFile file("arc SUN 0 2 1\n1 2 3\n4 5 6\n");
    CHECK(ReadEphemerisArcs(file.path()).at(0).position(0.0, 2.0) == V{ 5.0, 7.0, 9.0 });
}

TEST_CASE("ThirdBodyGravity: agrees with the difference of the two attractions in 40 digits", "[ephemeris][gravity]")
{
    const V r{ -4292653.41, 955168.47, 5139356.57 };
    const V sun{ -80151704400.0, -113964914000.0, -49407012700.0 }, moon{ 367611533.0, -45008158.0, -7246230.0 };
    // mpmath. The last body is at 36000 km, where the series in r/s would be useless.
    CHECK(distance(ThirdBodyGravity(r, sun, kSunMu),
              { 1.8481202853776324943e-7, -2.7197401391809369395e-8, -2.0590604886550935363e-7 }) < 1e-21);
    CHECK(distance(ThirdBodyGravity(r, moon, kMoonMu),
              { -8.65167285300820174e-7, 6.5966580291238596467e-8, -4.5311207488653082465e-7 }) < 1e-21);
    CHECK(distance(ThirdBodyGravity(r, V{ -3e7, 1e6, 2e7 }, kMoonMu),
              { -0.0016796749242087842469, -0.000096080691701187432717, 0.00069328292231067053477 }) < 1e-17);
    CHECK(distance(ThirdBodyGravity(V{ 0.0, 0.0, 0.0 }, sun, kSunMu), { 0.0, 0.0, 0.0 }) == 0.0);
}

#if AETHERION_HAS_AD
TEST_CASE("ThirdBodyGravity: derivatives by position and time through CppAD", "[ephemeris][gravity][ad]")
{
    using AD = CppAD::AD<double>;
    const auto moon = nasaEpoch().at(1);
    const double epoch = moon.begin() + 86400.0;

    std::vector<AD> x{ -4292653.41, 955168.47, 5139356.57, 1000.0 };
    CppAD::Independent(x);
    const auto a = ThirdBodyGravity(Vec3<AD>{ x[0], x[1], x[2] }, moon.position(epoch, x[3]), kMoonMu);
    CppAD::ADFun<double> f(x, std::vector<AD>{ a[0], a[1], a[2] });

    // The tape was made at 1000 s and is used at 50000 s: nothing in it depends on the time it was made at.
    const V r{ 3.1e6, -6.2e6, 1.4e6 };
    const double t = 50000.0;
    const std::vector<double> at{ r[0], r[1], r[2], t };
    const auto value = f.Forward(0, at);
    const auto direct = ThirdBodyGravity(r, moon.position(epoch, t), kMoonMu);
    CHECK(distance({ value[0], value[1], value[2] }, direct) < 1e-20);

    const auto J = f.Jacobian(at); // 3x4 by rows
    const auto j = [&](std::size_t i, std::size_t k) { return J.at((4 * i) + k); };
    const double size = 2.0 * kMoonMu / std::pow(std::hypot(direct[0], 3.8e8), 3);
    CHECK(std::abs(j(0, 0) + j(1, 1) + j(2, 2)) < 1e-12 * size);
    CHECK(std::abs(j(0, 1) - j(1, 0)) < 1e-12 * size);
    CHECK(std::abs(j(0, 2) - j(2, 0)) < 1e-12 * size);
    CHECK(std::abs(j(1, 2) - j(2, 1)) < 1e-12 * size);

    const double h = 100.0;
    const auto later = ThirdBodyGravity(r, moon.position(epoch, t + h), kMoonMu);
    const auto earlier = ThirdBodyGravity(r, moon.position(epoch, t - h), kMoonMu);
    for (std::size_t i = 0; i < 3; ++i) {
        CAPTURE(i);
        CHECK(std::abs(j(i, 3) - ((later[i] - earlier[i]) / (2.0 * h))) < 1e-16);
        CHECK(std::abs(j(i, 3)) > 1e-14);
    }
}
#endif

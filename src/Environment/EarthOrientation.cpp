// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include <Aetherion/Environment/EarthOrientation.h>
#include <Aetherion/Environment/Ephemeris.h> // EphemerisTime

#include <Eigen/Geometry>

#include <array>
#include <cmath>
#include <numbers>
#include <ranges>

namespace Aetherion::Environment {

    namespace {

        constexpr double kArcsec = std::numbers::pi / 648000.0; // [rad]
        constexpr double kDay_s = 86400.0;
        constexpr double kCentury_s = 36525.0 * kDay_s;

        /// The rate of the Earth rotation angle: one turn and 0.00273781191135448 in a day of UT1.
        constexpr double kRate_rad_s = 2.0 * std::numbers::pi * 1.00273781191135448 / kDay_s;

        /// One term of the IAU 1980 theory of nutation (Seidelmann, Celestial Mechanics 27, 1982).
        struct NutationTerm
        {
            int l, lPrime, F, D, Omega; // multiples of the arguments
            double psi, psiRate;        // longitude, sine [0.1 mas, and per century]
            double eps, epsRate;        // obliquity, cosine
        };

        // clang-format off
        constexpr auto kNutation = std::to_array<NutationTerm>({
            { 0, 0, 0, 0, 1, -171996.0, -174.2, 92025.0, 8.9 },
            { 0, 0, 0, 0, 2, 2062.0, 0.2, -895.0, 0.5 },
            { -2, 0, 2, 0, 1, 46.0, 0.0, -24.0, 0.0 },
            { 2, 0, -2, 0, 0, 11.0, 0.0, 0.0, 0.0 },
            { -2, 0, 2, 0, 2, -3.0, 0.0, 1.0, 0.0 },
            { 1, -1, 0, -1, 0, -3.0, 0.0, 0.0, 0.0 },
            { 0, -2, 2, -2, 1, -2.0, 0.0, 1.0, 0.0 },
            { 2, 0, -2, 0, 1, 1.0, 0.0, 0.0, 0.0 },
            { 0, 0, 2, -2, 2, -13187.0, -1.6, 5736.0, -3.1 },
            { 0, 1, 0, 0, 0, 1426.0, -3.4, 54.0, -0.1 },
            { 0, 1, 2, -2, 2, -517.0, 1.2, 224.0, -0.6 },
            { 0, -1, 2, -2, 2, 217.0, -0.5, -95.0, 0.3 },
            { 0, 0, 2, -2, 1, 129.0, 0.1, -70.0, 0.0 },
            { 2, 0, 0, -2, 0, 48.0, 0.0, 1.0, 0.0 },
            { 0, 0, 2, -2, 0, -22.0, 0.0, 0.0, 0.0 },
            { 0, 2, 0, 0, 0, 17.0, -0.1, 0.0, 0.0 },
            { 0, 1, 0, 0, 1, -15.0, 0.0, 9.0, 0.0 },
            { 0, 2, 2, -2, 2, -16.0, 0.1, 7.0, 0.0 },
            { 0, -1, 0, 0, 1, -12.0, 0.0, 6.0, 0.0 },
            { -2, 0, 0, 2, 1, -6.0, 0.0, 3.0, 0.0 },
            { 0, -1, 2, -2, 1, -5.0, 0.0, 3.0, 0.0 },
            { 2, 0, 0, -2, 1, 4.0, 0.0, -2.0, 0.0 },
            { 0, 1, 2, -2, 1, 4.0, 0.0, -2.0, 0.0 },
            { 1, 0, 0, -1, 0, -4.0, 0.0, 0.0, 0.0 },
            { 2, 1, 0, -2, 0, 1.0, 0.0, 0.0, 0.0 },
            { 0, 0, -2, 2, 1, 1.0, 0.0, 0.0, 0.0 },
            { 0, 1, -2, 2, 0, -1.0, 0.0, 0.0, 0.0 },
            { 0, 1, 0, 0, 2, 1.0, 0.0, 0.0, 0.0 },
            { -1, 0, 0, 1, 1, 1.0, 0.0, 0.0, 0.0 },
            { 0, 1, 2, -2, 0, -1.0, 0.0, 0.0, 0.0 },
            { 0, 0, 2, 0, 2, -2274.0, -0.2, 977.0, -0.5 },
            { 1, 0, 0, 0, 0, 712.0, 0.1, -7.0, 0.0 },
            { 0, 0, 2, 0, 1, -386.0, -0.4, 200.0, 0.0 },
            { 1, 0, 2, 0, 2, -301.0, 0.0, 129.0, -0.1 },
            { 1, 0, 0, -2, 0, -158.0, 0.0, -1.0, 0.0 },
            { -1, 0, 2, 0, 2, 123.0, 0.0, -53.0, 0.0 },
            { 0, 0, 0, 2, 0, 63.0, 0.0, -2.0, 0.0 },
            { 1, 0, 0, 0, 1, 63.0, 0.1, -33.0, 0.0 },
            { -1, 0, 0, 0, 1, -58.0, -0.1, 32.0, 0.0 },
            { -1, 0, 2, 2, 2, -59.0, 0.0, 26.0, 0.0 },
            { 1, 0, 2, 0, 1, -51.0, 0.0, 27.0, 0.0 },
            { 0, 0, 2, 2, 2, -38.0, 0.0, 16.0, 0.0 },
            { 2, 0, 0, 0, 0, 29.0, 0.0, -1.0, 0.0 },
            { 1, 0, 2, -2, 2, 29.0, 0.0, -12.0, 0.0 },
            { 2, 0, 2, 0, 2, -31.0, 0.0, 13.0, 0.0 },
            { 0, 0, 2, 0, 0, 26.0, 0.0, -1.0, 0.0 },
            { -1, 0, 2, 0, 1, 21.0, 0.0, -10.0, 0.0 },
            { -1, 0, 0, 2, 1, 16.0, 0.0, -8.0, 0.0 },
            { 1, 0, 0, -2, 1, -13.0, 0.0, 7.0, 0.0 },
            { -1, 0, 2, 2, 1, -10.0, 0.0, 5.0, 0.0 },
            { 1, 1, 0, -2, 0, -7.0, 0.0, 0.0, 0.0 },
            { 0, 1, 2, 0, 2, 7.0, 0.0, -3.0, 0.0 },
            { 0, -1, 2, 0, 2, -7.0, 0.0, 3.0, 0.0 },
            { 1, 0, 2, 2, 2, -8.0, 0.0, 3.0, 0.0 },
            { 1, 0, 0, 2, 0, 6.0, 0.0, 0.0, 0.0 },
            { 2, 0, 2, -2, 2, 6.0, 0.0, -3.0, 0.0 },
            { 0, 0, 0, 2, 1, -6.0, 0.0, 3.0, 0.0 },
            { 0, 0, 2, 2, 1, -7.0, 0.0, 3.0, 0.0 },
            { 1, 0, 2, -2, 1, 6.0, 0.0, -3.0, 0.0 },
            { 0, 0, 0, -2, 1, -5.0, 0.0, 3.0, 0.0 },
            { 1, -1, 0, 0, 0, 5.0, 0.0, 0.0, 0.0 },
            { 2, 0, 2, 0, 1, -5.0, 0.0, 3.0, 0.0 },
            { 0, 1, 0, -2, 0, -4.0, 0.0, 0.0, 0.0 },
            { 1, 0, -2, 0, 0, 4.0, 0.0, 0.0, 0.0 },
            { 0, 0, 0, 1, 0, -4.0, 0.0, 0.0, 0.0 },
            { 1, 1, 0, 0, 0, -3.0, 0.0, 0.0, 0.0 },
            { 1, 0, 2, 0, 0, 3.0, 0.0, 0.0, 0.0 },
            { 1, -1, 2, 0, 2, -3.0, 0.0, 1.0, 0.0 },
            { -1, -1, 2, 2, 2, -3.0, 0.0, 1.0, 0.0 },
            { -2, 0, 0, 0, 1, -2.0, 0.0, 1.0, 0.0 },
            { 3, 0, 2, 0, 2, -3.0, 0.0, 1.0, 0.0 },
            { 0, -1, 2, 2, 2, -3.0, 0.0, 1.0, 0.0 },
            { 1, 1, 2, 0, 2, 2.0, 0.0, -1.0, 0.0 },
            { -1, 0, 2, -2, 1, -2.0, 0.0, 1.0, 0.0 },
            { 2, 0, 0, 0, 1, 2.0, 0.0, -1.0, 0.0 },
            { 1, 0, 0, 0, 2, -2.0, 0.0, 1.0, 0.0 },
            { 3, 0, 0, 0, 0, 2.0, 0.0, 0.0, 0.0 },
            { 0, 0, 2, 1, 2, 2.0, 0.0, -1.0, 0.0 },
            { -1, 0, 0, 0, 2, 1.0, 0.0, -1.0, 0.0 },
            { 1, 0, 0, -4, 0, -1.0, 0.0, 0.0, 0.0 },
            { -2, 0, 2, 2, 2, 1.0, 0.0, -1.0, 0.0 },
            { -1, 0, 2, 4, 2, -2.0, 0.0, 1.0, 0.0 },
            { 2, 0, 0, -4, 0, -1.0, 0.0, 0.0, 0.0 },
            { 1, 1, 2, -2, 2, 1.0, 0.0, -1.0, 0.0 },
            { 1, 0, 2, 2, 1, -1.0, 0.0, 1.0, 0.0 },
            { -2, 0, 2, 4, 2, -1.0, 0.0, 1.0, 0.0 },
            { -1, 0, 4, 0, 2, 1.0, 0.0, 0.0, 0.0 },
            { 1, -1, 0, -2, 0, 1.0, 0.0, 0.0, 0.0 },
            { 2, 0, 2, -2, 1, 1.0, 0.0, -1.0, 0.0 },
            { 2, 0, 2, 2, 2, -1.0, 0.0, 0.0, 0.0 },
            { 1, 0, 0, 2, 1, -1.0, 0.0, 0.0, 0.0 },
            { 0, 0, 4, -2, 2, 1.0, 0.0, 0.0, 0.0 },
            { 3, 0, 2, -2, 2, 1.0, 0.0, 0.0, 0.0 },
            { 1, 0, 2, -2, 0, -1.0, 0.0, 0.0, 0.0 },
            { 0, 1, 2, 0, 1, 1.0, 0.0, 0.0, 0.0 },
            { -1, -1, 0, 2, 1, 1.0, 0.0, 0.0, 0.0 },
            { 0, 0, -2, 0, 1, -1.0, 0.0, 0.0, 0.0 },
            { 0, 0, 2, -1, 2, -1.0, 0.0, 0.0, 0.0 },
            { 0, 1, 0, 2, 0, -1.0, 0.0, 0.0, 0.0 },
            { 1, 0, -2, -2, 0, -1.0, 0.0, 0.0, 0.0 },
            { 0, -1, 2, 0, 1, -1.0, 0.0, 0.0, 0.0 },
            { 1, 1, 0, -2, 1, -1.0, 0.0, 0.0, 0.0 },
            { 1, 0, -2, 2, 0, -1.0, 0.0, 0.0, 0.0 },
            { 2, 0, 0, 2, 0, 1.0, 0.0, 0.0, 0.0 },
            { 0, 0, 2, 4, 2, -1.0, 0.0, 0.0, 0.0 },
            { 0, 1, 0, 1, 0, 1.0, 0.0, 0.0, 0.0 },
        });
        // clang-format on

        /// Polynomial in arc seconds, as an angle.
        double arcsec(double t, double c0, double c1, double c2, double c3)
        {
            return (c0 + (t * (c1 + (t * (c2 + (t * c3)))))) * kArcsec;
        }

        /// The rotation of the axes by @p angle, as in the astronomical texts: the transpose of Eigen's.
        Eigen::Matrix3d axes(double angle, const Eigen::Vector3d& axis)
        {
            return Eigen::AngleAxisd(-angle, axis).toRotationMatrix();
        }

    } // namespace

    EarthOrientation ComputeEarthOrientation(std::chrono::sys_time<std::chrono::milliseconds> utc, int taiMinusUtc,
        const EarthOrientationParameters& observed)
    {
        const auto X = Eigen::Vector3d::UnitX();
        const auto Y = Eigen::Vector3d::UnitY();
        const auto Z = Eigen::Vector3d::UnitZ();
        const double t = EphemerisTime(utc, taiMinusUtc) / kCentury_s;

        // Precession, Lieske 1979, from J2000.
        const double zeta = arcsec(t, 0.0, 2306.2181, 0.30188, 0.017998);
        const double z = arcsec(t, 0.0, 2306.2181, 1.09468, 0.018203);
        const double theta = arcsec(t, 0.0, 2004.3109, -0.42665, -0.041833);
        const Eigen::Matrix3d precession = axes(-z, Z) * axes(theta, Y) * axes(-zeta, Z);

        // Nutation. The arguments are those of the 1980 theory; one turn is 1296000 arc seconds.
        constexpr double turn = 1296000.0;
        const double l = arcsec(t, 485866.733, (1325.0 * turn) + 715922.633, 31.310, 0.064);
        // NOLINTNEXTLINE(modernize-use-std-numbers): a coefficient of the theory, not Euler's constant.
        const double lPrime = arcsec(t, 1287099.804, (99.0 * turn) + 1292581.224, -0.577, -0.012);
        const double F = arcsec(t, 335778.877, (1342.0 * turn) + 295263.137, -13.257, 0.011);
        const double D = arcsec(t, 1072261.307, (1236.0 * turn) + 1105601.328, -6.891, 0.019);
        const double node = arcsec(t, 450160.280, (-5.0 * turn) - 482890.539, 7.455, 0.008);
        double dPsi = 0.0, dEps = 0.0;
        for (const NutationTerm& n : kNutation | std::views::reverse) { // small terms first
            const double argument = (n.l * l) + (n.lPrime * lPrime) + (n.F * F) + (n.D * D) + (n.Omega * node);
            dPsi += (n.psi + (n.psiRate * t)) * std::sin(argument);
            dEps += (n.eps + (n.epsRate * t)) * std::cos(argument);
        }
        dPsi *= 1e-4 * kArcsec;
        dEps *= 1e-4 * kArcsec;
        const double obliquity = arcsec(t, 84381.448, -46.8150, -0.00059, 0.001813);
        const Eigen::Matrix3d nutation = axes(-obliquity - dEps, X) * axes(-dPsi, Z) * axes(obliquity, X);

        // Sidereal time. Whole days since J2000 add whole turns, so only the time of day is kept beside the series.
        using namespace std::chrono;
        const auto midnight = floor<days>(utc);
        const double ofDay = (static_cast<double>((utc - midnight).count()) * 1e-3) + observed.ut1MinusUtc_s;
        const double ut1Days = static_cast<double>((midnight - sys_days{ year{ 2000 } / January / 1 }).count()) - 0.5 +
                               (ofDay / kDay_s);
        const double u = ut1Days / 36525.0;
        const double gmst_s = ofDay + 24110.54841 + (u * (8640184.812866 + (u * (0.093104 - (u * 6.2e-6)))));
        const double equinoxes = (dPsi * std::cos(obliquity)) +
                                 (((0.00264 * std::sin(node)) + (0.000063 * std::sin(2.0 * node))) * kArcsec);
        const double angle = std::fmod((gmst_s * 2.0 * std::numbers::pi / kDay_s) + equinoxes, 2.0 * std::numbers::pi);

        return { .angle_rad = angle < 0.0 ? angle + (2.0 * std::numbers::pi) : angle,
            .rate_rad_s = kRate_rad_s,
            .poleFromInertial = nutation * precession,
            .fixedFromPole = axes(-observed.poleY_arcsec * kArcsec, X) * axes(-observed.poleX_arcsec * kArcsec, Y) };
    }

} // namespace Aetherion::Environment

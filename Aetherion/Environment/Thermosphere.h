// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// Thermosphere.h -- density of the air from 90 km up, by NASA's Marshall
// Engineering Thermosphere model (ADR-0020).
//
// Equation numbers are those of J. K. Owens, "NASA Marshall Engineering
// Thermosphere Model -- Version 2.0", NASA/TM-2002-211786. Two of them are
// misprinted there and are used here as in Jacchia's SAO Special Report 313:
// the sign of the exponential in (11), and eta in (20), which has phi - delta.
// ------------------------------------------------------------------------------

#pragma once

#include <Aetherion/Environment/Gravity.h> // Vec3
#include <Aetherion/Environment/WGS84.h>
#include <Aetherion/Environment/detail/MathWrappers.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <format>
#include <numbers>
#include <stdexcept>
#include <type_traits>

namespace Aetherion::Environment {

    /// @brief How active the Sun and the Earth's magnetic field are.
    struct SolarActivity
    {
        double f107{ 0.0 };     ///< 10.7 cm radio flux of the day before [1e-22 W/m^2/Hz].
        double f107Mean{ 0.0 }; ///< Its mean over 162 days about the day.
        double ap{ 0.0 };       ///< Planetary index, linear, 6 to 7 hours before.
    };

    /// @brief How the season counts the days of the year.
    enum class DayCount : std::uint8_t
    {
        SinceNewYear,     ///< Days and their parts since 1 January 0 h, as the report of the model has it.
        WholeDaysFromOne, ///< 1 January is day 1, and the day does not change during a run: NASA's programs.
    };

    template <class S>
    struct ThermosphereState
    {
        S density_kg_m3;
        S temperature_K;
        S exosphericTemperature_K;
        S pressure_Pa;
    };

    namespace detail {

        struct QuadraturePoint
        {
            double at; ///< In [0, 1].
            double weight;
        };

        /// Gauss-Legendre, 6 points.
        inline constexpr std::array kGauss6{
            QuadraturePoint{ 0.03376524289842403, 0.085662246189585137 },
            QuadraturePoint{ 0.16939530676686776, 0.18038078652406936 },
            QuadraturePoint{ 0.38069040695840156, 0.23395696728634552 },
            QuadraturePoint{ 0.61930959304159849, 0.23395696728634552 },
            QuadraturePoint{ 0.83060469323313224, 0.18038078652406936 },
            QuadraturePoint{ 0.96623475710157591, 0.085662246189585137 }
        };

        /// Gauss-Legendre with 16 points in the square root of the position: dense where the temperature still rises.
        inline constexpr std::array kGauss16Squared{
            QuadraturePoint{ 2.8085044762807674e-05, 0.00014389534122088451 },
            QuadraturePoint{ 0.00076798201683317467, 0.0017252000639547487 },
            QuadraturePoint{ 0.0045137434429349576, 0.006393167398669998 },
            QuadraturePoint{ 0.014956750863041532, 0.015241848480177341 },
            QuadraturePoint{ 0.036504641147957012, 0.028582090534445197 },
            QuadraturePoint{ 0.073436453325263829, 0.045839997730995626 },
            QuadraturePoint{ 0.1290233645632422, 0.0655908224919272 },
            QuadraturePoint{ 0.20475058933759308, 0.085725216232730009 },
            QuadraturePoint{ 0.29976309917523059, 0.10372539422233865 },
            QuadraturePoint{ 0.41062691534250112, 0.11701259255299644 },
            QuadraturePoint{ 0.53145323098249109, 0.12331652166400701 },
            QuadraturePoint{ 0.65438088555060081, 0.12101389828213151 },
            QuadraturePoint{ 0.7703611592180446, 0.10938712277535674 },
            QuadraturePoint{ 0.87014494583076685, 0.088765344283822614 },
            QuadraturePoint{ 0.94534300509006575, 0.060528323874692709 },
            QuadraturePoint{ 0.98942902003641275, 0.027008564070533293 }
        };

        /// @brief A place by the normal of the WGS-84 ellipsoid.
        template <class S>
        struct GeodeticPlace
        {
            S fromAxis_m;
            S latitude_rad;
            S sinLatitude;
            S altitude_m;
        };

        /// Geodetic latitude by Bowring's formula, then the height along the normal. The distance from the axis is
        /// kept above zero, so an arc tangent of one argument will do. That of two divides by both, and on the equator
        /// one is zero.
        template <class S>
        [[nodiscard]] GeodeticPlace<S> ToGeodeticPlace(const Vec3<S>& ecef)
        {
            const auto cube = [](const S& v) -> S { return v * v * v; };
            constexpr double a = WGS84::kSemiMajorAxis_m, e2 = WGS84::kEccentricitySq;
            constexpr double b = a * (1.0 - WGS84::kFlattening), ep2 = e2 / (1.0 - e2);
            const S p = SquareRoot(S((ecef[0] * ecef[0]) + (ecef[1] * ecef[1]) + 1e-6));
            const S beta = ArcTangent(S(ecef[2] * a / (p * b)));
            const S latitude = ArcTangent(S((ecef[2] + (ep2 * b * cube(Sine(beta)))) / (p - (e2 * a * cube(Cosine(beta))))));
            const S sinLat = Sine(latitude), cosLat = Cosine(latitude);
            return { p, latitude, sinLat, (p * cosLat) + (ecef[2] * sinLat) - (a * SquareRoot(S(1.0 - (e2 * sinLat * sinLat)))) };
        }

    } // namespace detail

    /// @brief Density and temperature of the thermosphere, MET Version 2.0.
    ///
    /// Valid from 90 km to 2500 km; the formulas go on above. The density of such
    /// models is good to about 15 %.
    ///
    /// No branch on position or time: a tape that is recorded at one altitude is
    /// right at every other. Read-only after construction.
    class MarshallThermosphere final
    {
    public:
        static constexpr double kLowest_m = 90e3;

        /// @param activity  Held constant over the run.
        /// @param utc       Civil time of t = 0.
        /// @param count     Use WholeDaysFromOne only to compare with NASA's check cases; it is 0.6 % of the density.
        /// @throws std::invalid_argument for a flux that is not positive or a negative index.
        MarshallThermosphere(const SolarActivity& activity, std::chrono::sys_time<std::chrono::milliseconds> utc,
            DayCount count = DayCount::SinceNewYear);

        [[nodiscard]] const SolarActivity& activity() const noexcept { return m_activity; }

        /// @param ecef  Position in Earth-fixed axes [m].
        /// @param t     Time since the construction's @p utc [s].
        /// @throws std::out_of_range below 90 km, for S = double. A tape does not
        ///         check; the integrators evaluate every step in double as well.
        template <class S>
        [[nodiscard]] ThermosphereState<S> evaluate(const Vec3<S>& ecef, const S& t) const;

    private:
        friend class GroundToSpaceAtmosphere;

        /// The air over @p place at the altitude @p z [km], which may differ from that of the place.
        template <class S>
        [[nodiscard]] ThermosphereState<S> over(const Vec3<S>& ecef, const detail::GeodeticPlace<S>& place, const S& z, const S& t) const;

        /// What the time alone decides.
        template <class S>
        struct Season
        {
            Vec3<S> sun;    ///< Direction of the Sun in Earth-fixed axes.
            S semiannual_K; ///< (23)
            S lower;        ///< P of (28)
        };

        template <class S>
        [[nodiscard]] Season<S> season(const S& t) const;

        SolarActivity m_activity;
        double m_base_K;        ///< (19)
        double m_geomagnetic_K; ///< (22)
        double m_days2000;      ///< n of (34) at t = 0.
        double m_dayOfYear;     ///< d at t = 0.
        double m_dayRuns;       ///< 1 if d grows during the run, else 0.
        double m_ofDay;         ///< UT as a fraction of a day.
    };

    template <class S>
    MarshallThermosphere::Season<S> MarshallThermosphere::season(const S& t) const
    {
        using detail::Cosine, detail::Power, detail::Sine;
        constexpr double deg = std::numbers::pi / 180.0, turn = 2.0 * std::numbers::pi;
        constexpr double tropicalYear = 365.2422;
        const S days = t / 86400.0;

        // (33), (35) to (37): the Sun on the ecliptic.
        const S n = m_days2000 + days;
        const S L = (280.460 + (0.9856474 * n)) * deg;
        const S anomaly = (357.528 + (0.9856003 * n)) * deg;
        const S lambda = L + ((1.915 * Sine(anomaly)) + (0.020 * Sine(S(2.0 * anomaly)))) * deg;
        const double obliquity = (23.439 - (4e-7 * m_days2000)) * deg;
        const S sinLambda = Sine(lambda);
        const S x = Cosine(lambda), y = std::cos(obliquity) * sinLambda, z = std::sin(obliquity) * sinLambda;

        // (38), (39): Greenwich stands at UT - 180 deg + L.
        const S greenwich = ((m_ofDay + days - 0.5) * turn) + L;
        const S c = Cosine(greenwich), s = Sine(greenwich);

        // (23), (24), (28).
        const S year = (m_dayOfYear + (m_dayRuns * days)) * (turn / tropicalYear);
        const S rise = Power(S(0.5 * (1.0 + Sine(S(year + (342.3 * deg)))) + 1e-30), S(2.16));
        const S tau = year + (turn * 0.1145 * (rise - 0.5));
        const S semiannual = 2.41 + (m_activity.f107Mean * (0.349 + (0.206 * Sine(S(tau + (226.5 * deg))))) *
                                        Sine(S((2.0 * tau) + (247.6 * deg))));
        return { { (c * x) + (s * y), (c * y) - (s * x), z }, semiannual,
            Sine(S(year + (turn * 100.0 / tropicalYear))) };
    }

    template <class S>
    ThermosphereState<S> MarshallThermosphere::evaluate(const Vec3<S>& ecef, const S& t) const
    {
        const auto place = detail::ToGeodeticPlace(ecef);
        if constexpr (std::is_same_v<S, double>) {
            if (!(place.altitude_m >= kLowest_m))
                throw std::out_of_range(std::format("thermosphere: {} km is below the 90 km where the model starts", place.altitude_m / 1e3));
        }
        return over(ecef, place, S(place.altitude_m * 1e-3), t);
    }

    template <class S>
    ThermosphereState<S> MarshallThermosphere::over(const Vec3<S>& ecef, const detail::GeodeticPlace<S>& place, const S& z, const S& t) const
    {
        using detail::ArcSine, detail::ArcTangent, detail::Cosine, detail::Exponential,
            detail::Maximum, detail::Minimum, detail::Power, detail::SelectLess, detail::Sine, detail::SquareRoot;
        constexpr double ln10 = std::numbers::ln10;
        constexpr double tiny = 1e-30; // keeps the derivative of a root finite at zero
        const auto cube = [](const S& v) -> S { return v * v * v; };
        const auto square = [](const S& v) -> S { return v * v; };
        const auto log10 = [](const S& v) -> S {
            using std::log;
            return log(v) / std::numbers::ln10;
        };
        const auto& [p, latitude, sinLat, _] = place;

        // (20), (25): the exospheric temperature. The cosine of the hour angle comes from the two
        // directions, so there is no angle to wrap.
        const Season<S> now = season(t);
        const S sunXY = SquareRoot(S((now.sun[0] * now.sun[0]) + (now.sun[1] * now.sun[1])));
        const S cosH = ((ecef[0] * now.sun[0]) + (ecef[1] * now.sun[1])) / (p * sunXY);
        const S sinH = ((ecef[1] * now.sun[0]) - (ecef[0] * now.sun[1])) / (p * sunXY);
        const S shift = -0.6457718 + (0.1047198 * ((sinH * std::cos(0.7504916)) + (cosH * std::sin(0.7504916))));
        const S half = Maximum(S(0.5 * (1.0 + (cosH * Cosine(shift)) - (sinH * Sine(shift)))), S(0.0)) + tiny; // cos^2(tau/2)
        const S declination = ArcSine(now.sun[2]);
        const S sin2Theta = square(Sine(S(0.5 * (latitude + declination)))) + tiny;
        const S cos2Eta = square(Cosine(S(0.5 * (latitude - declination))));
        const S night = sin2Theta * SquareRoot(SquareRoot(sin2Theta));
        const S day = cos2Eta * SquareRoot(SquareRoot(cos2Eta));
        const S T = (m_base_K * (1.0 + (0.31 * (night + (half * SquareRoot(half) * (day - night)))))) + m_geomagnetic_K +
                    now.semiannual_K;

        // (11), (12), (18): the temperature over the altitude.
        constexpr double T90 = 183.0;
        const S Tx = 444.3807 + (0.02385 * T) - (392.8292 * Exponential(S(-0.0021357 * T)));
        const S rise = Tx - T90;
        const S A = (2.0 / std::numbers::pi) * (T - Tx);
        const S slope = 1.9 * rise / (35.0 * A);
        const auto below125 = [&](const S& at) -> S {
            const S u = (at - 125.0) / 35.0;
            return Tx + (rise * u * (1.9 - (u * u * (1.7 + (0.8 * u)))));
        };
        const auto above125 = [&](const S& at) -> S {
            const S u = at - 125.0;
            return Tx + (A * ArcTangent(S(slope * u * (1.0 + (4.5e-6 * u * u * SquareRoot(S(u + tiny)))))));
        };

        // The integral of g / (R T) over z [km] per unit of molar mass [g/mol].
        const auto integral = [](const auto& rule, const S& from, const S& to, const auto& temperature, const auto& mass) -> S {
            S sum(0.0);
            for (const auto& q : rule) {
                const S at = from + (q.at * (to - from));
                const S gravity = 1.0 + (at / 6356.766); // (10)
                sum += q.weight * mass(at) / (temperature(at) * gravity * gravity);
            }
            return sum * (to - from) * (9.80665 / 8.31432);
        };
        const auto one = [](const S&) -> S { return S(1.0); };
        const auto mixed = [](const S& at) -> S { // (7)
            const S u = at - 100.0;
            return 28.15204 + (u * (-0.085586 + (u * (1.284e-4 + (u * (-1.0056e-5 + (u * (-1.021e-5 + (u * (1.0544e-6 + (u * 9.9826e-8)))))))))));
        };

        // Three layers, each clamped to its own range: mixing to 105 km, diffusion to 125 km and above.
        const S z1 = Minimum(z, S(105.0)), z2 = Maximum(Minimum(z, S(125.0)), S(105.0)), z3 = Maximum(z, S(125.0));
        const S M = mixed(z1), T1 = below125(z1);
        const S temperature = SelectLess(z, S(125.0), below125(Minimum(z, S(125.0))), above125(z3));
        const S mixing = integral(detail::kGauss6, S(90.0), z1, below125, mixed);
        const S moles = 3.46e-3 * (T90 / 28.878) * Exponential(S(-mixing)) / T1; // rho / M [mol/m^3], (1)
        const S diffusion = integral(detail::kGauss6, S(105.0), z2, below125, one) +
                            integral(detail::kGauss16Squared, S(125.0), z3, above125, one);

        // (2) to (5): partial densities [kg/m^3], all from the same integral.
        constexpr double air = 28.96;
        const S cooling = T1 / SelectLess(z, S(105.0), T1, temperature);
        const auto species = [&](const S& amount, double molar) -> S {
            return amount * moles * cooling * (molar * 1e-3) * Exponential(S(-molar * diffusion));
        };
        const S share = M / air;
        const S helium = species(S(1.289e-5 * share), 4.0026) * Power(cooling, S(-0.38));
        S density = species(S(0.78110 * share), 28.0134) + species(S((share * 1.20955) - 1.0), 31.9988) +
                    species(S(2.0 * (1.0 - share)), 15.9994) + species(S(0.009343 * share), 39.948) + helium;
        density = SelectLess(z, S(105.0), S(moles * M * 1e-3), density);
        const auto count = [&](const S& amount, double molar) -> S {
            return amount * moles * cooling * Exponential(S(-molar * diffusion));
        };
        S particles = count(S(0.78110 * share), 28.0134) + count(S((share * 1.20955) - 1.0), 31.9988) +
                      count(S(2.0 * (1.0 - share)), 15.9994) + count(S(0.009343 * share), 39.948) + (helium / 4.0026e-3); // [mol/m^3]
        particles = SelectLess(z, S(105.0), moles, particles);

        // (26) to (28), below 170 km. sin|phi| without the sign that a branch would need.
        const S dz = z - 90.0;
        const S lower = 0.014 * dz * Exponential(S(-0.0013 * dz * dz)) * now.lower * sinLat * SquareRoot(S((sinLat * sinLat) + tiny));
        const S seasonal = Exponential(S(ln10 * SelectLess(z, S(170.0), lower, S(0.0))));
        density = density * seasonal;
        particles = particles * seasonal;

        // (29) to (31): helium over the winter pole, in full from 500 km, blended in from 440 km.
        const S summer = SelectLess(declination, S(0.0), S(-0.5 * latitude), S(0.5 * latitude));
        const S size = SquareRoot(S((declination * declination) + tiny)) * (0.65 / (23.439 * std::numbers::pi / 180.0));
        const S winter = size * (cube(Sine(S((std::numbers::pi / 4.0) - summer))) - 0.35355339059327373);
        const S ratio = 1.0 + ((helium / density) * (Exponential(S(ln10 * winter)) - 1.0));
        const S blend = square(Cosine(S((Minimum(Maximum(z, S(440.0)), S(500.0)) - 440.0) * (std::numbers::pi / 120.0))));
        const S more = density * (Power(ratio, S(1.0 - blend)) - 1.0);
        density = density + more;
        particles = particles + (more / 4.0026e-3);

        // (6): hydrogen, only above 500 km.
        const S high = Maximum(z, S(500.0));
        const S logT = log10(T);
        const S hydrogen = Exponential(S(ln10 * (79.13 + (logT * (-39.40 + (5.5 * logT)))))) * (1.00797e-3 / 6.02257e23) *
                           (above125(S(500.0)) / above125(high)) *
                           Exponential(S(-1.00797 * integral(detail::kGauss6, S(500.0), high, above125, one)));
        const S present = SelectLess(S(500.0), z, hydrogen, S(0.0));
        density = density + present;
        particles = particles + (present / 1.00797e-3);

        return { density, temperature, T, particles * 8.31432 * temperature };
    }

} // namespace Aetherion::Environment

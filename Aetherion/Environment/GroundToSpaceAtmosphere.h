// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// GroundToSpaceAtmosphere.h -- one atmosphere from the ground to orbit, for
// launch and reentry (ADR-0022).
// ------------------------------------------------------------------------------

#pragma once

#include <Aetherion/Environment/Atmosphere.h>
#include <Aetherion/Environment/Thermosphere.h>
#include <Aetherion/Environment/detail/MathWrappers.h>

#include <array>
#include <cstddef>
#include <numbers>
#include <type_traits>

namespace Aetherion::Environment {

    template <class S>
    struct GroundToSpaceState
    {
        S density_kg_m3;
        S temperature_K;
        S pressure_Pa;
        S speedOfSound_m_s; ///< sqrt(1.4 p / rho). It has no physical meaning in the free-molecular flow of an orbit.
    };

    namespace detail {

        template <class S>
        struct StandardAirState
        {
            S density_kg_m3;
            S temperature_K;
            S pressure_Pa;
        };

        /// @brief The US Standard Atmosphere 1976 from 0 to 120 km, without a branch on the altitude.
        ///
        /// Every layer adds its part of ln p for the altitude clamped to the layer, so one tape is right
        /// in all of them. Above 86 km the density and the pressure are a table of the equations of the
        /// standard (tests/Environment/data/us1976_upper.py), cubic between the nodes with equal slopes at
        /// them. It is constant above 120 km and below sea level.
        ///
        /// @param z        Geometric altitude [km].
        /// @param offsets  Another day, as in US1976Atmosphere. Above 86 km the density and the pressure keep
        ///                 the ratio to the standard day that they have there.
        template <class S>
        [[nodiscard]] StandardAirState<S> StandardAir(const S& z, const AtmosphereOffsets& offsets = {})
        {
            using L = Us1976Layers;
            struct Node
            {
                double z, p, dp, rho, drho; ///< ln(p / p(86 km)), ln(rho / rho(86 km)) and their slopes [1/km].
            };
            constexpr std::array nodes{
                Node{ 86.0, 0.000000000, -0.177807858, 0.000000000, -0.177947757 },
                Node{ 91.0, -0.886919875, -0.176956900, -0.889130330, -0.177848591 },
                Node{ 96.5, -1.854630478, -0.174224563, -1.880759320, -0.182102308 },
                Node{ 99.5, -2.371677447, -0.170138198, -2.427822690, -0.182345753 },
                Node{ 100.0, -2.456503295, -0.165349227, -2.518943687, -0.178333663 },
                Node{ 100.5, -2.538307340, -0.163161003, -2.607435524, -0.176927649 },
                Node{ 105.5, -3.325715860, -0.150554598, -3.485893558, -0.174006587 },
                Node{ 108.0, -3.690566288, -0.140822486, -3.919335758, -0.173316312 },
                Node{ 109.5, -3.896222606, -0.133018983, -4.181694926, -0.178161036 },
                Node{ 110.0, -3.961934347, -0.129737219, -4.272109488, -0.184354200 },
                Node{ 113.0, -4.321811310, -0.111086192, -4.785279617, -0.158885381 },
                Node{ 116.0, -4.633029888, -0.096999000, -5.231266576, -0.139259234 },
                Node{ 120.0, -4.991134418, -0.082774054, -5.746552600, -0.119395145 }
            };
            const auto clamp = [](const S& v, double low, double high) -> S {
                return Minimum(Maximum(v, S(low)), S(high));
            };

            // To 86 km: layers of constant lapse rate in geopotential altitude.
            const S below = clamp(z, 0.0, 86.0);
            const S H = 6356.766 * below / (6356.766 + below);
            S T(L::Tb_K[0] + offsets.deltaT_K), ln(0.0);
            for (std::size_t i = 0; i + 1 < L::Hb_km.size(); ++i) {
                const S dH = clamp(H, L::Hb_km[i], L::Hb_km[i + 1]) - L::Hb_km[i];
                const double Tb = L::Tb_K[i] + offsets.deltaT_K;
                if (L::Lb_K_per_km[i] == 0.0) {
                    ln -= dH * (1e3 * L::g0 / (L::R * Tb));
                } else {
                    ln -= Logarithm(S(1.0 + (dH * (L::Lb_K_per_km[i] / Tb)))) * (1e3 * L::g0 / (L::R * L::Lb_K_per_km[i]));
                    T += L::Lb_K_per_km[i] * dH;
                }
            }
            S lnRho = ln - Logarithm(S(L::R * T));

            // From 86 km.
            S lnP = ln;
            for (std::size_t i = 0; i + 1 < nodes.size(); ++i) {
                const Node &a = nodes[i], &b = nodes[i + 1];
                const double h = b.z - a.z;
                const S x = (clamp(z, a.z, b.z) - a.z) / h;
                const auto rise = [&](double y, double from, double to) -> S { // from 0 to y
                    return x * ((h * from) + (x * ((3.0 * y) - (h * ((2.0 * from) + to)) + (x * ((h * (from + to)) - (2.0 * y))))));
                };
                lnP += rise(b.p - a.p, a.dp, b.dp);
                lnRho += rise(b.rho - a.rho, a.drho, b.drho);
            }

            // The temperature of the standard above 86 km. Below, the molar mass begins to fall at 80 km,
            // which the layers leave out: 0.08 K at 86 km, taken off here.
            const S u = (clamp(z, 91.0, 110.0) - 91.0) / 19.9429;
            const S v = (clamp(z, 80.0, 86.0) - 80.0) / 6.0;
            T = T - ((186.946 - 186.8673) * v * v * v) + (76.3232 * (1.0 - SquareRoot(S(1.0 - (u * u))))) +
                (12.0 * (clamp(z, 110.0, 120.0) - 110.0));
            const double ground = L::p_sl + offsets.deltaP_sl_Pa;
            return { ground * Exponential(lnRho), T, ground * Exponential(lnP) };
        }

    } // namespace detail

    /// @brief One atmosphere from the ground to 2500 km, joined as in NASA's Earth-GRAM.
    ///
    /// The US Standard Atmosphere 1976 up to 90 km and the Marshall Engineering
    /// Thermosphere from 120 km. Between, density, pressure and temperature go from
    /// one to the other by the squared cosine of Earth-GRAM (NASA/TM-20230014404,
    /// equations 30 and 32), which has no kink at either end.
    ///
    /// No branch on position or time: a tape that is recorded at one altitude is
    /// right at every other. Read-only after construction.
    class GroundToSpaceAtmosphere final
    {
    public:
        static constexpr double kJoinFrom_km = 90.0;
        static constexpr double kJoinTo_km = 120.0;

        explicit GroundToSpaceAtmosphere(const MarshallThermosphere& upper)
            : m_upper(upper)
        {}

        [[nodiscard]] const MarshallThermosphere& thermosphere() const noexcept { return m_upper; }

        /// @param ecef  Position in Earth-fixed axes [m]. Below the ellipsoid it is the air at sea level.
        /// @param t     Time since the epoch of the thermosphere [s].
        /// @param offsets  A day that is not standard, for the lower model. It fades out from 90 to 120 km.
        template <class S>
        [[nodiscard]] GroundToSpaceState<S> evaluate(const Vec3<S>& ecef, const S& t, const AtmosphereOffsets& offsets = {}) const
        {
            using detail::Cosine, detail::Maximum, detail::Minimum, detail::SquareRoot;
            const auto place = detail::ToGeodeticPlace(ecef);
            const S z = place.altitude_m * 1e-3;
            const auto state = [](const S& rho, const S& T, const S& p) -> GroundToSpaceState<S> {
                return { rho, T, p, SquareRoot(S(detail::Us1976Layers::gamma * p / rho)) };
            };
            // The same numbers sooner. A tape needs both models.
            if constexpr (std::is_same_v<S, double>) {
                if (z <= kJoinFrom_km) {
                    const auto low = detail::StandardAir(z, offsets);
                    return state(low.density_kg_m3, low.temperature_K, low.pressure_Pa);
                }
                if (z >= kJoinTo_km) {
                    const auto high = m_upper.over(ecef, place, z, t);
                    return state(high.density_kg_m3, high.temperature_K, high.pressure_Pa);
                }
            }
            const auto low = detail::StandardAir(z, offsets);
            const auto high = m_upper.over(ecef, place, S(Maximum(z, S(kJoinFrom_km))), t);
            const S c = Cosine(S((Minimum(Maximum(z, S(kJoinFrom_km)), S(kJoinTo_km)) - kJoinFrom_km) *
                                 (std::numbers::pi / 2.0 / (kJoinTo_km - kJoinFrom_km))));
            const S f = c * c;
            const auto join = [&f](const S& a, const S& b) -> S { return b + (f * (a - b)); };
            return state(join(low.density_kg_m3, high.density_kg_m3), join(low.temperature_K, high.temperature_K),
                join(low.pressure_Pa, high.pressure_Pa));
        }

    private:
        MarshallThermosphere m_upper;
    };

} // namespace Aetherion::Environment

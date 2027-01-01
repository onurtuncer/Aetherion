// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// Ephemeris.h -- positions of the Sun, the Moon and other bodies over the time
// of a run, and the gravity they exert on a satellite (ADR-0019).
// ------------------------------------------------------------------------------

#pragma once

#include <Aetherion/Environment/Gravity.h> // Vec3
#include <Aetherion/Environment/detail/MathWrappers.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <filesystem>
#include <format>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

namespace Aetherion::Environment {

    /// @brief Ephemeris time, seconds past J2000 (2000-01-01 12 h) in TDB.
    ///
    /// @param utc          Civil time in UTC.
    /// @param taiMinusUtc  Leap seconds at that time: 33 from 2006, 37 from 2017.
    ///
    /// TT stands for TDB; they differ by less than 2 ms, in which the Moon moves 2 m.
    [[nodiscard]] constexpr double EphemerisTime(std::chrono::sys_time<std::chrono::milliseconds> utc, int taiMinusUtc)
    {
        using namespace std::chrono;
        constexpr sys_time<milliseconds> j2000 = sys_days{ year{ 2000 } / January / 1 } + hours{ 12 };
        return (static_cast<double>((utc - j2000).count()) * 1e-3) + taiMinusUtc + 32.184;
    }

    /// @brief The path of one body over a window of time, as one Chebyshev
    ///        polynomial per axis.
    ///
    /// One polynomial, not the sequence of short ones of an ephemeris file: to
    /// look up an interval is a branch on the time, which an AD tape would keep.
    /// This is smooth in the time, and so are its derivatives.
    ///
    /// Frame contract (ADR-0002): from the Earth's centre, in the axes of the
    /// source. For the JPL ephemerides those are ICRF, for orbits the same as J2000.
    class EphemerisArc final
    {
    public:
        /// @param begin_s, end_s  Window, ephemeris time.
        /// @param coefficients    Of T0, T1, ... over the window, x, y and z [m].
        /// @throws std::invalid_argument for an empty window or no coefficients.
        EphemerisArc(std::string body, double begin_s, double end_s, std::vector<std::array<double, 3>> coefficients);

        [[nodiscard]] const std::string& body() const noexcept { return m_body; }
        [[nodiscard]] double begin() const noexcept { return m_begin; }
        [[nodiscard]] double end() const noexcept { return m_end; }

        /// @brief Position [m] at the ephemeris time @p epoch_s + @p t.
        ///
        /// The start of a run and the time since then are separate, so that no
        /// digits of @p t are lost.
        /// @throws std::out_of_range outside the window, for S = double. A tape does
        ///         not check; the integrators evaluate every step in double as well.
        template <class S>
        [[nodiscard]] Vec3<S> position(double epoch_s, const S& t) const
        {
            const double half = 0.5 * (m_end - m_begin);
            const S tau = (t + (epoch_s - (m_begin + half))) / half;
            if constexpr (std::is_same_v<S, double>) {
                if (!(tau >= -1.0 - kSlack && tau <= 1.0 + kSlack))
                    throw std::out_of_range(std::format("ephemeris of {}: the time {} s is outside {} s to {} s", m_body,
                        epoch_s + t, m_begin, m_end));
            }
            // Clenshaw's recurrence.
            Vec3<S> b1{ S(0.0), S(0.0), S(0.0) }, b2 = b1;
            for (std::size_t k = m_coefficients.size(); k-- > 1;)
                for (std::size_t i = 0; i < 3; ++i) {
                    const S b0 = 2.0 * tau * b1[i] - b2[i] + m_coefficients[k][i];
                    b2[i] = b1[i];
                    b1[i] = b0;
                }
            Vec3<S> r{ S(0.0), S(0.0), S(0.0) };
            for (std::size_t i = 0; i < 3; ++i) r[i] = tau * b1[i] - b2[i] + m_coefficients[0][i];
            return r;
        }

    private:
        static constexpr double kSlack = 1e-9; ///< Of half the window, for rounding at its ends.

        std::string m_body;
        double m_begin;
        double m_end;
        std::vector<std::array<double, 3>> m_coefficients;
    };

    /// @brief Read the arcs written by tools/ephemeris/make_arc.py.
    /// @throws std::runtime_error with file and line for anything else.
    [[nodiscard]] std::vector<EphemerisArc> ReadEphemerisArcs(const std::filesystem::path& file);

    /// @brief Acceleration [m/s^2] of a satellite against the Earth's centre by
    ///        another body, taken as a point mass.
    ///
    /// @param r      Satellite from the Earth's centre [m].
    /// @param s      Body from the Earth's centre [m], same axes.
    /// @param mu     Gravitational parameter of the body [m^3/s^2].
    ///
    /// This is mu ((s-r)/|s-r|^3 - s/|s|^3). The two terms agree to four digits
    /// for the Sun, so it is computed in Battin's form, which has no difference of
    /// them (An Introduction to the Mathematics and Methods of Astrodynamics, 8.4).
    template <class S>
    [[nodiscard]] Vec3<S> ThirdBodyGravity(const Vec3<S>& r, const Vec3<S>& s, double mu)
    {
        const Vec3<S> d{ r[0] - s[0], r[1] - s[1], r[2] - s[2] };
        const S s2 = s[0] * s[0] + s[1] * s[1] + s[2] * s[2];
        const S d2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
        const S q = (r[0] * (r[0] - 2.0 * s[0]) + r[1] * (r[1] - 2.0 * s[1]) + r[2] * (r[2] - 2.0 * s[2])) / s2;
        const S p = 1.0 + q; // |d|^2 / |s|^2
        const S f = q * (3.0 + 3.0 * q + q * q) / (1.0 + p * detail::SquareRoot(p));
        const S k = -mu / (d2 * detail::SquareRoot(d2));
        return { k * (r[0] + f * s[0]), k * (r[1] + f * s[1]), k * (r[2] + f * s[2]) };
    }

} // namespace Aetherion::Environment

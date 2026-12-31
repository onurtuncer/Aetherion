// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// SphericalHarmonicGravity.h -- gravity of a body whose field is given by
// spherical-harmonic coefficients (ADR-0019).
// ------------------------------------------------------------------------------

#pragma once

#include <Aetherion/Environment/Gravity.h> // Vec3
#include <Aetherion/Environment/detail/MathWrappers.h>

#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

namespace Aetherion::Environment {

    /// @brief A gravity field as fully normalised Stokes coefficients.
    ///
    /// @f[ U = \frac{\mu}{r}\sum_{n=0}^{N}\left(\frac{a}{r}\right)^n\sum_{m=0}^{n}
    ///     \bar P_{nm}(\sin\varphi)\,(\bar C_{nm}\cos m\lambda + \bar S_{nm}\sin m\lambda) @f]
    ///
    /// "Fully normalised" is the geodetic convention (4 pi normalisation, no
    /// Condon-Shortley phase) of the published Earth models.
    ///
    /// Frame contract (ADR-0002): positions are from the body's centre in its
    /// **body-fixed** axes, for the Earth ECEF, and accelerations are in the same
    /// axes. ECI positions are wrong here as soon as a coefficient with m > 0
    /// is present; FlightDynamics::SphericalHarmonicGravityPolicy does the
    /// rotation.
    ///
    /// Read-only after construction, so threads may share one field.
    class SphericalHarmonicField final
    {
    public:
        struct Coefficient
        {
            std::size_t n{ 0 };
            std::size_t m{ 0 };
            double C{ 0.0 };
            double S{ 0.0 };
        };

        /// @brief Build a field from its coefficients.
        ///
        /// C(0,0) is 1 and every other coefficient is 0 unless given.
        /// @param name         For messages and reports.
        /// @param mu_m3_s2     Gravitational parameter the coefficients belong to.
        /// @param radius_m     Reference radius the coefficients belong to.
        /// @param maxDegree    N; coefficients above it are ignored.
        /// @throws std::invalid_argument for a value that is not finite, m > n,
        ///         or a mu or radius that is not positive.
        SphericalHarmonicField(std::string name, double mu_m3_s2, double radius_m, std::size_t maxDegree,
            const std::vector<Coefficient>& coefficients);

        /// @brief GEM-T1 (Goddard Earth Model T1, 1987) to degree and order 8.
        ///
        /// The coefficients, mu and radius are those of the NASA NESC orbital
        /// check cases (NASA/TM-2015-218675 Vol. II, Tables 73 and 74), in which
        /// C(2,1) and S(2,1) are zero.
        /// @param maxDegree  Truncation, at most 8.
        [[nodiscard]] static SphericalHarmonicField GemT1(std::size_t maxDegree = 8);

        /// @brief Read a static model in the ICGEM format (`.gfc`), in which the
        ///        published Earth and Moon models are distributed.
        /// @param maxDegree  Truncation; the file must reach this degree.
        /// @throws std::runtime_error for a file that is not fully normalised, has
        ///         time-variable terms up to @p maxDegree, or lacks a coefficient.
        [[nodiscard]] static SphericalHarmonicField FromIcgem(const std::filesystem::path& file, std::size_t maxDegree);

        [[nodiscard]] const std::string& name() const noexcept { return m_name; }
        [[nodiscard]] double mu() const noexcept { return m_mu; }         ///< [m^3/s^2]
        [[nodiscard]] double radius() const noexcept { return m_radius; } ///< [m]
        [[nodiscard]] std::size_t maxDegree() const noexcept { return m_degree; }
        [[nodiscard]] double C(std::size_t n, std::size_t m) const { return m_C.at(index(n, m)); }
        [[nodiscard]] double S(std::size_t n, std::size_t m) const { return m_S.at(index(n, m)); }

        /// @brief Acceleration [m/s^2] at @p r, both in body-fixed axes.
        ///
        /// No singularity at the poles. S = double or CppAD::AD\<double\>.
        template <class S>
        [[nodiscard]] Vec3<S> acceleration(const Vec3<S>& r) const
        {
            const Harmonics<S> h = harmonics(r, m_degree + 1);
            Vec3<S> sum{ S(0.0), S(0.0), S(0.0) };
            // From the small terms to the large one.
            for (std::size_t n = m_degree + 1; n-- > 0;)
                for (std::size_t m = n + 1; m-- > 0;) {
                    const std::size_t i = index(n, m);
                    const double c = m_C[i], s = m_S[i];
                    if (c == 0.0 && s == 0.0) continue;
                    const Factors& f = m_factors[i];
                    const std::size_t up = index(n + 1, m + 1), same = index(n + 1, m);
                    if (m == 0) {
                        sum[0] -= (f.up * c) * h.V[up];
                        sum[1] -= (f.up * c) * h.W[up];
                    } else {
                        const std::size_t down = index(n + 1, m - 1);
                        sum[0] += f.down * (c * h.V[down] + s * h.W[down]) - f.up * (c * h.V[up] + s * h.W[up]);
                        sum[1] += f.down * (s * h.V[down] - c * h.W[down]) + f.up * (s * h.V[up] - c * h.W[up]);
                    }
                    sum[2] -= f.same * (c * h.V[same] + s * h.W[same]);
                }
            const double k = m_mu / (m_radius * m_radius);
            return { k * sum[0], k * sum[1], k * sum[2] };
        }

        /// @brief Potential U [m^2/s^2], positive: the acceleration is its gradient.
        template <class S>
        [[nodiscard]] S potential(const Vec3<S>& r) const
        {
            const Harmonics<S> h = harmonics(r, m_degree);
            S sum(0.0);
            for (std::size_t i = m_C.size(); i-- > 0;) sum += m_C[i] * h.V[i] + m_S[i] * h.W[i];
            return (m_mu / m_radius) * sum;
        }

    private:
        /// Normalised V + iW = (a/r)^(n+1) P(n,m)(sin phi) exp(i m lambda).
        template <class S>
        struct Harmonics
        {
            std::vector<S> V, W;
        };

        /// Ratios of the normalisation in the derivative of one term.
        struct Factors
        {
            double up{}, down{}, same{};
        };
        /// Of the recurrence for (n,m), from (n-1,m) and (n-2,m), or from
        /// (m-1,m-1) if n = m.
        struct Recurrence
        {
            double first{}, second{};
        };

        [[nodiscard]] static constexpr std::size_t index(std::size_t n, std::size_t m) noexcept
        {
            return (n * (n + 1) / 2) + m;
        }

        /// Cunningham's recurrences, normalised.
        template <class S>
        [[nodiscard]] Harmonics<S> harmonics(const Vec3<S>& r, std::size_t degree) const
        {
            const S inv_r2 = S(1.0) / (r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
            const S x = m_radius * r[0] * inv_r2;
            const S y = m_radius * r[1] * inv_r2;
            const S z = m_radius * r[2] * inv_r2;
            const S q = (m_radius * m_radius) * inv_r2;

            Harmonics<S> h{ std::vector<S>(index(degree + 1, 0), S(0.0)), std::vector<S>(index(degree + 1, 0), S(0.0)) };
            h.V[0] = detail::SquareRoot(q);
            for (std::size_t m = 0; m <= degree; ++m) {
                const std::size_t mm = index(m, m);
                if (m > 0) {
                    const std::size_t p = index(m - 1, m - 1);
                    const double d = m_recurrence[mm].first;
                    h.V[mm] = d * (x * h.V[p] - y * h.W[p]);
                    h.W[mm] = d * (x * h.W[p] + y * h.V[p]);
                }
                for (std::size_t n = m + 1; n <= degree; ++n) {
                    const std::size_t i = index(n, m), one = index(n - 1, m);
                    const Recurrence& k = m_recurrence[i];
                    h.V[i] = k.first * z * h.V[one];
                    if (m > 0) h.W[i] = k.first * z * h.W[one];
                    if (n > m + 1) {
                        const std::size_t two = index(n - 2, m);
                        h.V[i] -= k.second * q * h.V[two];
                        if (m > 0) h.W[i] -= k.second * q * h.W[two];
                    }
                }
            }
            return h;
        }

        std::string m_name;
        double m_mu;
        double m_radius;
        std::size_t m_degree;
        std::vector<double> m_C, m_S;         // by index(n, m)
        std::vector<Factors> m_factors;       // to degree N
        std::vector<Recurrence> m_recurrence; // to degree N + 1
    };

} // namespace Aetherion::Environment

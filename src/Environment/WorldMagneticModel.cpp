// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// WorldMagneticModel.cpp
//
// Spherical-harmonic evaluation of the WMM: geodetic to geocentric conversion,
// Schmidt semi-normalised Legendre functions by recurrence, the field in
// geocentric components, then a rotation back to geodetic.
// ------------------------------------------------------------------------------

#include <Aetherion/Environment/WorldMagneticModel.h>

#include <Aetherion/Environment/WGS84.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <stdexcept>

namespace Aetherion::Environment {

    namespace {

        namespace wmm = detail::wmm;

        /// Geomagnetic reference radius [m] of the expansion; not the WGS-84 axis.
        constexpr double kReferenceRadius_m = 6'371'200.0;

        constexpr std::size_t kRows = wmm::kDegree + 1;
        using Table = std::array<std::array<double, kRows>, kRows>;

        /// Schmidt semi-normalised P(n,m)(cos theta) and dP/dtheta.
        ///
        /// The recurrence is the normalised one. Scaling the classical recurrence
        /// afterwards is not equivalent. (1,1) is seeded because the sectoral
        /// factor sqrt((2n-1)/(2n)) holds only from n = 2.
        void Legendre(double s, double c, Table& p, Table& dp)
        {
            p[0][0] = 1.0;
            p[1][0] = c;
            dp[1][0] = -s;
            p[1][1] = s;
            dp[1][1] = c;

            for (std::size_t n = 2; n < kRows; ++n)
            {
                const auto dn = static_cast<double>(n);
                const double sectoral = std::sqrt((2.0 * dn - 1.0) / (2.0 * dn));
                p[n][n] = sectoral * s * p[n - 1][n - 1];
                dp[n][n] = sectoral * (s * dp[n - 1][n - 1] + c * p[n - 1][n - 1]);

                for (std::size_t m = 0; m < n; ++m)
                {
                    const auto dm = static_cast<double>(m);
                    const double lead = std::sqrt(dn * dn - dm * dm);
                    const double trail = std::sqrt((dn - 1.0) * (dn - 1.0) - dm * dm);
                    // P(n-2,m) exists only for n - 2 >= m.
                    const double p2 = (n >= m + 2) ? p[n - 2][m] : 0.0;
                    const double dp2 = (n >= m + 2) ? dp[n - 2][m] : 0.0;
                    p[n][m] = ((2.0 * dn - 1.0) * c * p[n - 1][m] - trail * p2) / lead;
                    dp[n][m] = ((2.0 * dn - 1.0) * (c * dp[n - 1][m] - s * p[n - 1][m]) - trail * dp2) / lead;
                }
            }
        }

    } // namespace

    bool WorldMagneticModelCovers(double decimal_year) noexcept
    {
        return decimal_year >= kWmmValidFromYear && decimal_year <= kWmmValidUntilYear;
    }

    Eigen::Vector3d WorldMagneticField_NED_nT(double latitude_deg, double longitude_deg, double altitude_m,
        double decimal_year)
    {
        if (!WorldMagneticModelCovers(decimal_year))
            throw std::domain_error("WorldMagneticField_NED_nT: date outside the model's validity window");
        if (!std::isfinite(longitude_deg) || !std::isfinite(altitude_m) || !(std::abs(latitude_deg) <= 90.0))
            throw std::domain_error("WorldMagneticField_NED_nT: invalid position");

        const double lat = latitude_deg * std::numbers::pi / 180.0;
        const double lon = longitude_deg * std::numbers::pi / 180.0;

        // Geodetic to geocentric on the WGS-84 ellipsoid.
        const double rc = WGS84::kSemiMajorAxis_m / std::sqrt(1.0 - WGS84::kEccentricitySq * std::sin(lat) * std::sin(lat));
        const double axial = (rc * (1.0 - WGS84::kEccentricitySq) + altitude_m) * std::sin(lat);
        const double radial = (rc + altitude_m) * std::cos(lat);
        const double r = std::hypot(radial, axial);
        const double cosColat = axial / r;
        const double sinColat = radial / r;
        if (!(sinColat > 1e-10))
            throw std::domain_error("WorldMagneticField_NED_nT: east component is singular at the pole");

        Table p{};
        Table dp{};
        Legendre(sinColat, cosColat, p, dp);

        const double years = decimal_year - wmm::kEpochYear;
        const double ratio = kReferenceRadius_m / r;
        double ratioPow = ratio * ratio; // becomes (a/r)^(n+2)

        // Geocentric components: north, east, down.
        double bx = 0.0;
        double by = 0.0;
        double bz = 0.0;
        std::size_t index = 0;
        for (std::size_t n = 1; n < kRows; ++n)
        {
            ratioPow *= ratio;
            for (std::size_t m = 0; m <= n; ++m)
            {
                const wmm::Coefficient& k = wmm::kCoefficients[index++];
                const double g = k.g + years * k.g_dot;
                const double h = k.h + years * k.h_dot;
                const double cm = std::cos(static_cast<double>(m) * lon);
                const double sm = std::sin(static_cast<double>(m) * lon);
                bx += ratioPow * (g * cm + h * sm) * dp[n][m];
                by += ratioPow * static_cast<double>(m) * (g * sm - h * cm) * p[n][m];
                bz -= ratioPow * static_cast<double>(n + 1) * (g * cm + h * sm) * p[n][m];
            }
        }
        by /= sinColat;

        // Rotate by the angle between the geocentric and geodetic verticals.
        const double delta = std::atan2(axial, radial) - lat;
        return { bx * std::cos(delta) - bz * std::sin(delta), by, bx * std::sin(delta) + bz * std::cos(delta) };
    }

} // namespace Aetherion::Environment

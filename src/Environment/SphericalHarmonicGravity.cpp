// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include <Aetherion/Environment/SphericalHarmonicGravity.h>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <format>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <utility>

namespace Aetherion::Environment {

    namespace {

        /// 2 - delta(0,m) of the normalisation.
        double orderWeight(std::size_t m) noexcept { return m == 0 ? 1.0 : 2.0; }

        /// A real of an ICGEM file, whose exponent may be a Fortran d or D.
        double toReal(std::string text, const std::string& where)
        {
            std::ranges::replace(text, 'd', 'e');
            std::ranges::replace(text, 'D', 'e');
            const char* first = text.data() + (text.starts_with('+') ? 1 : 0);
            const char* last = text.data() + text.size();
            double value = 0.0;
            const auto [end, error] = std::from_chars(first, last, value);
            if (error != std::errc{} || end != last)
                throw std::runtime_error(std::format("{}: '{}' is not a number", where, text));
            return value;
        }

    } // namespace

    SphericalHarmonicField::SphericalHarmonicField(std::string name, double mu_m3_s2, double radius_m,
        std::size_t maxDegree, const std::vector<Coefficient>& coefficients)
        : m_name(std::move(name))
        , m_mu(mu_m3_s2)
        , m_radius(radius_m)
        , m_degree(maxDegree)
        , m_C(index(maxDegree + 1, 0), 0.0)
        , m_S(index(maxDegree + 1, 0), 0.0)
        , m_factors(index(maxDegree + 1, 0))
        , m_recurrence(index(maxDegree + 2, 0))
    {
        const auto positive = [](double value) { return std::isfinite(value) && value > 0.0; };
        if (!positive(m_mu) || !positive(m_radius))
            throw std::invalid_argument(std::format("gravity field '{}': mu and radius must be positive", m_name));

        m_C[0] = 1.0;
        for (const auto& c : coefficients) {
            if (c.m > c.n || !std::isfinite(c.C) || !std::isfinite(c.S))
                throw std::invalid_argument(std::format("gravity field '{}': coefficient ({},{}) is not valid", m_name, c.n, c.m));
            if (c.n > m_degree) continue;
            m_C[index(c.n, c.m)] = c.C;
            m_S[index(c.n, c.m)] = c.m == 0 ? 0.0 : c.S; // sin(0) = 0
        }

        // With N(n,m)^2 = (2 - delta(0,m)) (2n+1) (n-m)!/(n+m)!, the factorials cancel in every ratio needed.
        for (std::size_t n = 0; n <= m_degree; ++n)
            for (std::size_t m = 0; m <= n; ++m) {
                const auto dn = static_cast<double>(n), dm = static_cast<double>(m);
                const double degree = ((2.0 * dn) + 1.0) / ((2.0 * dn) + 3.0);
                Factors& f = m_factors[index(n, m)];
                // Terms with m > 0 carry the factor 1/2 of Re and Im of exp(i lambda).
                f.up = (m == 0 ? 1.0 : 0.5) * std::sqrt(orderWeight(m) / orderWeight(m + 1) * degree * (dn + dm + 1.0) * (dn + dm + 2.0));
                if (m > 0)
                    f.down = 0.5 * std::sqrt(orderWeight(m) / orderWeight(m - 1) * degree * (dn - dm + 1.0) * (dn - dm + 2.0));
                f.same = std::sqrt(degree * (dn + dm + 1.0) * (dn - dm + 1.0));
            }

        for (std::size_t n = 1; n <= m_degree + 1; ++n)
            for (std::size_t m = 0; m <= n; ++m) {
                const auto dn = static_cast<double>(n), dm = static_cast<double>(m);
                Recurrence& k = m_recurrence[index(n, m)];
                if (n == m) {
                    k.first = std::sqrt(orderWeight(m) / orderWeight(m - 1) * ((2.0 * dn) + 1.0) / (2.0 * dn));
                    continue;
                }
                const double common = ((2.0 * dn) + 1.0) / ((dn - dm) * (dn + dm));
                k.first = std::sqrt(common * ((2.0 * dn) - 1.0));
                if (n > m + 1) k.second = std::sqrt(common * (dn + dm - 1.0) * (dn - dm - 1.0) / ((2.0 * dn) - 3.0));
            }
    }

    SphericalHarmonicField SphericalHarmonicField::GemT1(std::size_t maxDegree)
    {
        if (maxDegree > 8) throw std::invalid_argument("GEM-T1 is built in to degree 8; read a file for more");
        static const std::vector<Coefficient> table{
            { 2, 0, -4.8416499e-4, 0.0 },
            { 2, 1, 0.0, 0.0 },
            { 2, 2, 2.4389280e-6, -1.3998397e-6 },
            { 3, 0, 9.5723751e-7, 0.0 },
            { 3, 1, 2.0297737e-6, 2.4959463e-7 },
            { 3, 2, 9.0354910e-7, -6.2041982e-7 },
            { 3, 3, 7.2098662e-7, 1.4131694e-6 },
            { 4, 0, 5.3873219e-7, 0.0 },
            { 4, 1, -5.3342722e-7, -4.7511891e-7 },
            { 4, 2, 3.4700208e-7, 6.6403042e-7 },
            { 4, 3, 9.9097790e-7, -2.0062149e-7 },
            { 4, 4, -1.9003480e-7, 3.0845955e-7 },
            { 5, 0, 6.8780161e-8, 0.0 },
            { 5, 1, -5.8950310e-8, -9.5543463e-8 },
            { 5, 2, 6.5579025e-7, -3.2340559e-7 },
            { 5, 3, -4.4820358e-7, -2.1513633e-7 },
            { 5, 4, -2.9482361e-7, 5.2408737e-8 },
            { 5, 5, 1.7775628e-7, -6.6602811e-7 },
            { 6, 0, -1.4810038e-7, 0.0 },
            { 6, 1, -8.1375094e-8, 2.3890050e-8 },
            { 6, 2, 5.1609578e-8, -3.7499560e-7 },
            { 6, 3, 6.1970909e-8, 4.6429830e-9 },
            { 6, 4, -9.2797469e-8, -4.7330695e-7 },
            { 6, 5, -2.6576497e-7, -5.3774724e-7 },
            { 6, 6, 9.0593110e-9, -2.3633442e-7 },
            { 7, 0, 9.0533705e-8, 0.0 },
            { 7, 1, 2.7709714e-7, 9.7817738e-8 },
            { 7, 2, 3.1771079e-7, 9.1608267e-8 },
            { 7, 3, 2.5074289e-7, -2.0916391e-7 },
            { 7, 4, -2.7374044e-7, -1.2202073e-7 },
            { 7, 5, 3.4749784e-9, 1.9651896e-8 },
            { 7, 6, -3.5785266e-7, 1.5091751e-7 },
            { 7, 7, 1.5976040e-9, 2.2001281e-8 },
            { 8, 0, 4.5902321e-8, 0.0 },
            { 8, 1, 2.8856051e-8, 5.4722278e-8 },
            { 8, 2, 7.0380074e-8, 6.8449357e-8 },
            { 8, 3, -1.9966400e-8, -8.6936688e-8 },
            { 8, 4, -2.4606388e-7, 6.7745274e-8 },
            { 8, 5, -2.4933453e-8, 8.5300324e-8 },
            { 8, 6, -6.6417800e-8, 3.1283228e-7 },
            { 8, 7, 7.0424829e-8, 7.4862572e-8 },
            { 8, 8, -1.1888272e-7, 1.2233200e-7 },
        };
        return { "GEM-T1", 3.98600436e14, 6378137.0, maxDegree, table };
    }

    SphericalHarmonicField SphericalHarmonicField::FromIcgem(const std::filesystem::path& file, std::size_t maxDegree)
    {
        const std::string where = file.string();
        std::ifstream in(file);
        if (!in) throw std::runtime_error(std::format("{}: cannot be opened", where));

        std::string name = file.stem().string();
        double mu = 0.0, radius = 0.0;
        std::vector<Coefficient> coefficients;
        std::vector<char> present(index(maxDegree + 1, 0), 0);
        bool header = true;
        std::string line;
        for (std::size_t number = 1; std::getline(in, line); ++number) {
            std::istringstream words(line);
            std::string key;
            if (!(words >> key)) continue;
            const std::string here = std::format("{}:{}", where, number);

            if (header) {
                std::string value;
                words >> value;
                if (key == "modelname")
                    name = value;
                else if (key == "earth_gravity_constant" || key == "gravity_constant")
                    mu = toReal(value, here);
                else if (key == "radius")
                    radius = toReal(value, here);
                else if (key == "norm" && value != "fully_normalized")
                    throw std::runtime_error(std::format("{}: only fully normalised coefficients are read, not '{}'", here, value));
                else if (key == "end_of_head")
                    header = false;
                continue;
            }

            Coefficient c;
            if (!(words >> c.n >> c.m)) throw std::runtime_error(std::format("{}: no degree and order", here));
            if (c.n > maxDegree) continue;
            if (key != "gfc")
                throw std::runtime_error(std::format("{}: '{}' is a time-variable term; only static models are read", here, key));
            std::string C, S;
            if (!(words >> C >> S) || c.m > c.n) throw std::runtime_error(std::format("{}: not a coefficient", here));
            c.C = toReal(C, here);
            c.S = toReal(S, here);
            coefficients.push_back(c);
            present[index(c.n, c.m)] = 1;
        }
        if (header) throw std::runtime_error(std::format("{}: no end_of_head; not an ICGEM file", where));

        // Degrees 0 and 1 are often left out: 1, and 0 with the origin at the centre of mass.
        for (std::size_t n = 2; n <= maxDegree; ++n)
            for (std::size_t m = 0; m <= n; ++m)
                if (present[index(n, m)] == 0)
                    throw std::runtime_error(std::format("{}: no coefficient ({},{}); degree {} was asked for", where, n, m, maxDegree));
        return { std::move(name), mu, radius, maxDegree, coefficients };
    }

} // namespace Aetherion::Environment

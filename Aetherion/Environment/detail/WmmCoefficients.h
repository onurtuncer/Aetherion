// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// WmmCoefficients.h
//
// Generated. Do not edit. Produced by tools/wmm/generate_wmm_coefficients.py
// from vendor/wmm/WMM.COF; --check fails if this file has drifted from it.
//
// Model WMM-2025, epoch 2025.0, released 11/13/2024.
// Source SHA-256 dfa8597825af4e0b87ff4198a5b4fb661b3c49f4cd090cd0164e0259b075582f.
//
// The coefficients are a work of the U.S. Government and are in the public
// domain. Cite as: NOAA NCEI Geomagnetic Modeling Team; British Geological
// Survey. 2024: World Magnetic Model 2025. See vendor/wmm/README.md.
// ------------------------------------------------------------------------------

#pragma once

#include <array>
#include <cstddef>

namespace Aetherion::Environment::detail::wmm {

    /// Degree and order of the expansion.
    inline constexpr std::size_t kDegree = 12;

    /// Number of (n, m) pairs with 1 <= n <= kDegree and 0 <= m <= n.
    inline constexpr std::size_t kCoefficientCount = 90;

    /// Reference epoch of the model [decimal year].
    inline constexpr double kEpochYear = 2025.0;

    /// The model is predictive and is not valid past this date [decimal year].
    inline constexpr double kValidUntilYear = 2030.0;

    /// Model name as the coefficient file declares it.
    inline constexpr const char* kModelName = "WMM-2025";

    /// One (n, m) term: the Gauss coefficients and their annual rates.
    struct Coefficient
    {
        double g;     ///< g(n,m) at the epoch [nT].
        double h;     ///< h(n,m) at the epoch [nT]; zero for m = 0.
        double g_dot; ///< Annual rate of change of g [nT/year].
        double h_dot; ///< Annual rate of change of h [nT/year].
    };

    /// Every term, ordered by degree then order, exactly as WMM.COF lists them.
    // clang-format off
    inline constexpr std::array<Coefficient, kCoefficientCount> kCoefficients = {{
        {   -29351.8,        0.0,    12.0,     0.0 }, // n = 1, m = 0
        {    -1410.8,     4545.4,     9.7,   -21.5 }, // n = 1, m = 1
        {    -2556.6,        0.0,   -11.6,     0.0 }, // n = 2, m = 0
        {     2951.1,    -3133.6,    -5.2,   -27.7 }, // n = 2, m = 1
        {     1649.3,     -815.1,    -8.0,   -12.1 }, // n = 2, m = 2
        {     1361.0,        0.0,    -1.3,     0.0 }, // n = 3, m = 0
        {    -2404.1,      -56.6,    -4.2,     4.0 }, // n = 3, m = 1
        {     1243.8,      237.5,     0.4,    -0.3 }, // n = 3, m = 2
        {      453.6,     -549.5,   -15.6,    -4.1 }, // n = 3, m = 3
        {      895.0,        0.0,    -1.6,     0.0 }, // n = 4, m = 0
        {      799.5,      278.6,    -2.4,    -1.1 }, // n = 4, m = 1
        {       55.7,     -133.9,    -6.0,     4.1 }, // n = 4, m = 2
        {     -281.1,      212.0,     5.6,     1.6 }, // n = 4, m = 3
        {       12.1,     -375.6,    -7.0,    -4.4 }, // n = 4, m = 4
        {     -233.2,        0.0,     0.6,     0.0 }, // n = 5, m = 0
        {      368.9,       45.4,     1.4,    -0.5 }, // n = 5, m = 1
        {      187.2,      220.2,     0.0,     2.2 }, // n = 5, m = 2
        {     -138.7,     -122.9,     0.6,     0.4 }, // n = 5, m = 3
        {     -142.0,       43.0,     2.2,     1.7 }, // n = 5, m = 4
        {       20.9,      106.1,     0.9,     1.9 }, // n = 5, m = 5
        {       64.4,        0.0,    -0.2,     0.0 }, // n = 6, m = 0
        {       63.8,      -18.4,    -0.4,     0.3 }, // n = 6, m = 1
        {       76.9,       16.8,     0.9,    -1.6 }, // n = 6, m = 2
        {     -115.7,       48.8,     1.2,    -0.4 }, // n = 6, m = 3
        {      -40.9,      -59.8,    -0.9,     0.9 }, // n = 6, m = 4
        {       14.9,       10.9,     0.3,     0.7 }, // n = 6, m = 5
        {      -60.7,       72.7,     0.9,     0.9 }, // n = 6, m = 6
        {       79.5,        0.0,    -0.0,     0.0 }, // n = 7, m = 0
        {      -77.0,      -48.9,    -0.1,     0.6 }, // n = 7, m = 1
        {       -8.8,      -14.4,    -0.1,     0.5 }, // n = 7, m = 2
        {       59.3,       -1.0,     0.5,    -0.8 }, // n = 7, m = 3
        {       15.8,       23.4,    -0.1,     0.0 }, // n = 7, m = 4
        {        2.5,       -7.4,    -0.8,    -1.0 }, // n = 7, m = 5
        {      -11.1,      -25.1,    -0.8,     0.6 }, // n = 7, m = 6
        {       14.2,       -2.3,     0.8,    -0.2 }, // n = 7, m = 7
        {       23.2,        0.0,    -0.1,     0.0 }, // n = 8, m = 0
        {       10.8,        7.1,     0.2,    -0.2 }, // n = 8, m = 1
        {      -17.5,      -12.6,     0.0,     0.5 }, // n = 8, m = 2
        {        2.0,       11.4,     0.5,    -0.4 }, // n = 8, m = 3
        {      -21.7,       -9.7,    -0.1,     0.4 }, // n = 8, m = 4
        {       16.9,       12.7,     0.3,    -0.5 }, // n = 8, m = 5
        {       15.0,        0.7,     0.2,    -0.6 }, // n = 8, m = 6
        {      -16.8,       -5.2,    -0.0,     0.3 }, // n = 8, m = 7
        {        0.9,        3.9,     0.2,     0.2 }, // n = 8, m = 8
        {        4.6,        0.0,    -0.0,     0.0 }, // n = 9, m = 0
        {        7.8,      -24.8,    -0.1,    -0.3 }, // n = 9, m = 1
        {        3.0,       12.2,     0.1,     0.3 }, // n = 9, m = 2
        {       -0.2,        8.3,     0.3,    -0.3 }, // n = 9, m = 3
        {       -2.5,       -3.3,    -0.3,     0.3 }, // n = 9, m = 4
        {      -13.1,       -5.2,     0.0,     0.2 }, // n = 9, m = 5
        {        2.4,        7.2,     0.3,    -0.1 }, // n = 9, m = 6
        {        8.6,       -0.6,    -0.1,    -0.2 }, // n = 9, m = 7
        {       -8.7,        0.8,     0.1,     0.4 }, // n = 9, m = 8
        {      -12.9,       10.0,    -0.1,     0.1 }, // n = 9, m = 9
        {       -1.3,        0.0,     0.1,     0.0 }, // n = 10, m = 0
        {       -6.4,        3.3,     0.0,     0.0 }, // n = 10, m = 1
        {        0.2,        0.0,     0.1,    -0.0 }, // n = 10, m = 2
        {        2.0,        2.4,     0.1,    -0.2 }, // n = 10, m = 3
        {       -1.0,        5.3,    -0.0,     0.1 }, // n = 10, m = 4
        {       -0.6,       -9.1,    -0.3,    -0.1 }, // n = 10, m = 5
        {       -0.9,        0.4,     0.0,     0.1 }, // n = 10, m = 6
        {        1.5,       -4.2,    -0.1,     0.0 }, // n = 10, m = 7
        {        0.9,       -3.8,    -0.1,    -0.1 }, // n = 10, m = 8
        {       -2.7,        0.9,    -0.0,     0.2 }, // n = 10, m = 9
        {       -3.9,       -9.1,    -0.0,    -0.0 }, // n = 10, m = 10
        {        2.9,        0.0,     0.0,     0.0 }, // n = 11, m = 0
        {       -1.5,        0.0,    -0.0,    -0.0 }, // n = 11, m = 1
        {       -2.5,        2.9,     0.0,     0.1 }, // n = 11, m = 2
        {        2.4,       -0.6,     0.0,    -0.0 }, // n = 11, m = 3
        {       -0.6,        0.2,     0.0,     0.1 }, // n = 11, m = 4
        {       -0.1,        0.5,    -0.1,    -0.0 }, // n = 11, m = 5
        {       -0.6,       -0.3,     0.0,    -0.0 }, // n = 11, m = 6
        {       -0.1,       -1.2,    -0.0,     0.1 }, // n = 11, m = 7
        {        1.1,       -1.7,    -0.1,    -0.0 }, // n = 11, m = 8
        {       -1.0,       -2.9,    -0.1,     0.0 }, // n = 11, m = 9
        {       -0.2,       -1.8,    -0.1,     0.0 }, // n = 11, m = 10
        {        2.6,       -2.3,    -0.1,     0.0 }, // n = 11, m = 11
        {       -2.0,        0.0,     0.0,     0.0 }, // n = 12, m = 0
        {       -0.2,       -1.3,     0.0,    -0.0 }, // n = 12, m = 1
        {        0.3,        0.7,    -0.0,     0.0 }, // n = 12, m = 2
        {        1.2,        1.0,    -0.0,    -0.1 }, // n = 12, m = 3
        {       -1.3,       -1.4,    -0.0,     0.1 }, // n = 12, m = 4
        {        0.6,       -0.0,    -0.0,    -0.0 }, // n = 12, m = 5
        {        0.6,        0.6,     0.1,    -0.0 }, // n = 12, m = 6
        {        0.5,       -0.1,    -0.0,    -0.0 }, // n = 12, m = 7
        {       -0.1,        0.8,     0.0,     0.0 }, // n = 12, m = 8
        {       -0.4,        0.1,     0.0,    -0.0 }, // n = 12, m = 9
        {       -0.2,       -1.0,    -0.1,    -0.0 }, // n = 12, m = 10
        {       -1.3,        0.1,    -0.0,     0.0 }, // n = 12, m = 11
        {       -0.7,        0.2,    -0.1,    -0.1 }, // n = 12, m = 12
    }};
    // clang-format on

} // namespace Aetherion::Environment::detail::wmm

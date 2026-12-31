// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#pragma once

#include <type_traits>
#include <cmath>

#include <Aetherion/Math/Scalar.h>

namespace Aetherion::Math::Lie::Math {

    // -------------------------------------------------------------------------
    // Scalar traits
    // -------------------------------------------------------------------------
    // The trait of Math/Scalar.h under its older name.
    template <class S>
    using is_ad = ::Aetherion::Math::is_cppad_ad<S>;

    template <class S>
    inline constexpr bool is_ad_v = is_ad<S>::value;

    // -------------------------------------------------------------------------
    // AD-friendly elementary functions (ADL finds CppAD overloads)
    // -------------------------------------------------------------------------
    template <class S>
    [[nodiscard]] inline S Sin(const S& x)
    {
        using std::sin;
        return sin(x);
    }

    template <class S>
    [[nodiscard]] inline S Cos(const S& x)
    {
        using std::cos;
        return cos(x);
    }

    template <class S>
    [[nodiscard]] inline S Sqrt(const S& x)
    {
        using std::sqrt;
        return sqrt(x);
    }

    template <class S>
    [[nodiscard]] inline S Abs(const S& x)
    {
        using std::abs;
        return abs(x);
    }

    template <class...>
    inline constexpr bool always_false_v = false;

} // namespace Aetherion::Math::Lie::Math

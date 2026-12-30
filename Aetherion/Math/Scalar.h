// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#pragma once

#include <type_traits>
#include <limits>
#include <cmath>

#include <Aetherion/Config.h>

#if AETHERION_HAS_AD
#include <cppad/cppad.hpp>
#endif

// Scalar layer of the Math component (ADR-0001, ADR-0003, ADR-0004): CppAD scalar detection, AD-friendly
// elementary functions and conditional expressions, and the small-angle-safe SO(3)/SE(3) coefficients.
//
// These helpers used to live in Aetherion::ODE::RKMK::Core, which made the Math group headers spell an ODE
// namespace. They now live in Aetherion::Math. The old spellings (Aetherion::ODE::RKMK::Core::sqrt_s, ...) still
// compile through using-declarations in the ODE-side forwarding header <Aetherion/ODE/RKMK/Core/Scalar.h>, so
// Math never names ODE; new code uses Aetherion::Math.
namespace Aetherion::Math {

    // -------------------- CppAD scalar detection --------------------

    template <class T>
    struct is_cppad_ad : std::false_type
    {};

    // Every CppAD::AD<Base>, not only AD<double>: the code generator tapes
    // with AD<CppAD::cg::CG<double>>, for which a trait limited to AD<double>
    // sent sqrt_s/sin_s/cos_s/abs_s to std:: (a compile error) and every
    // condexp_* to a C++ ternary -- a branch frozen at the taping point.
#if AETHERION_HAS_AD
    template <class Base>
    struct is_cppad_ad<CppAD::AD<Base>> : std::true_type
    {};
#endif

    template <class T>
    inline constexpr bool is_cppad_ad_v = is_cppad_ad<std::decay_t<T>>::value;

    // -------------------- AD-friendly elementary functions --------------------
    // (Use CppAD versions for AD, std for plain doubles.)
    //
    // The AD branches call sin(x), CondExpLt(...) unqualified: argument-dependent lookup finds the CppAD overload,
    // and the header names no CppAD function that an AD-free build (AETHERION_HAS_AD == 0) would not have.

    template <class S>
    [[nodiscard]] inline S sin_s(const S& x)
    {
        if constexpr (is_cppad_ad_v<S>)
            return sin(x);
        else
            return std::sin(x);
    }

    template <class S>
    [[nodiscard]] inline S cos_s(const S& x)
    {
        if constexpr (is_cppad_ad_v<S>)
            return cos(x);
        else
            return std::cos(x);
    }

    template <class S>
    [[nodiscard]] inline S sqrt_s(const S& x)
    {
        if constexpr (is_cppad_ad_v<S>)
            return sqrt(x);
        else
            return std::sqrt(x);
    }

    template <class S>
    [[nodiscard]] inline S abs_s(const S& x)
    {
        if constexpr (is_cppad_ad_v<S>)
            return abs(x);
        else
            return std::abs(x);
    }

    template <class S>
    [[nodiscard]] inline S atan2_s(const S& y, const S& x)
    {
        if constexpr (is_cppad_ad_v<S>)
            return atan2(y, x);
        else
            return std::atan2(y, x);
    }

    // -------------------- Positive guard for sqrt(x + tiny) --------------------
    // A strictly positive value added under a square root so that d/dx sqrt stays finite on the dead branch of
    // a CondExp at an exact zero, without changing any live value. 1e-300 is below double resolution for every
    // live value, and it is kept exactly for double and for the CppAD scalars (AD<double>, AD<CG<double>>), so
    // nothing taped or generated from them changes. For float, 1e-300 underflows to 0
    // and the guard would vanish, so the smallest normal float is used instead (ADR-0005 inventory, finding 5).
    // An AD scalar takes the guard of its base type (AD<float> gets the float value, not a 1e-300 that its
    // float base rounds to 0); AD<double> and AD<CG<double>> get exactly the 1e-300 they were taped with before.
    template <class S>
    [[nodiscard]] inline S tiny_s()
    {
        if constexpr (is_cppad_ad_v<S>)
            return S(tiny_s<typename S::value_type>());
        else if constexpr (std::is_floating_point_v<S>)
        {
            if constexpr (static_cast<double>(std::numeric_limits<S>::min()) > 1e-300)
                return std::numeric_limits<S>::min(); // float: 1e-300 would underflow to 0
            else
                return S(1e-300);
        } else
            return S(1e-300); // e.g. CppAD::cg::CG<double>
    }

    // -------------------- AD-friendly conditional expression --------------------
    // For AD, use CondExp (keeps graph differentiable piecewise).
    // For double, normal branch is fine.

    template <class S>
    [[nodiscard]] inline S condexp_lt(const S& lhs, const S& rhs, const S& t, const S& f)
    {
        if constexpr (is_cppad_ad_v<S>)
            return CondExpLt(lhs, rhs, t, f);
        else
            return (lhs < rhs) ? t : f;
    }

    template <class S>
    [[nodiscard]] inline S condexp_le(const S& lhs, const S& rhs, const S& t, const S& f)
    {
        if constexpr (is_cppad_ad_v<S>)
            return CondExpLe(lhs, rhs, t, f);
        else
            return (lhs <= rhs) ? t : f;
    }

    template <class S>
    [[nodiscard]] inline S condexp_gt(const S& lhs, const S& rhs, const S& t, const S& f)
    {
        if constexpr (is_cppad_ad_v<S>)
            return CondExpGt(lhs, rhs, t, f);
        else
            return (lhs > rhs) ? t : f;
    }

    template <class S>
    [[nodiscard]] inline S condexp_ge(const S& lhs, const S& rhs, const S& t, const S& f)
    {
        if constexpr (is_cppad_ad_v<S>)
            return CondExpGe(lhs, rhs, t, f);
        else
            return (lhs >= rhs) ? t : f;
    }

    // -------------------- Small-angle safe SO(3) coefficients --------------------
    // Given theta2 = ||w||^2, compute:
    //   A = sin(theta)/theta
    //   B = (1 - cos(theta))/theta^2
    //   C = (theta - sin(theta))/theta^3
    //
    // Uses series expansions for theta^2 < eps^2 (AD-safe via CondExp).
    //
    // These are used in:
    //   Exp(w) = I + A [w] + B [w]^2
    //   J(w)   = I + B [w] + C [w]^2   (left Jacobian)
    //
    // Note: eps2 is chosen in double-space; for AD it becomes a constant threshold.
    //
    template <class S>
    inline void so3_ABC(const S& theta2, S& A, S& B, S& C)
    {
        // Switch earlier to avoid catastrophic cancellation in (1 - cos(theta))/theta2
        // theta2 < 1e-8  <=> theta < 1e-4  -> series is excellent there.
        const S eps2 = S(1e-8);

        const S& t2 = theta2;
        const S t4 = t2 * t2;
        const S t6 = t4 * t2;
        const S t8 = t4 * t4;

        const S A_ser = S(1) - t2 / S(6) + t4 / S(120) - t6 / S(5040) + t8 / S(362880);
        const S B_ser = S(1) / S(2) - t2 / S(24) + t4 / S(720) - t6 / S(40320) + t8 / S(3628800);
        const S C_ser = S(1) / S(6) - t2 / S(120) + t4 / S(5040) - t6 / S(362880) + t8 / S(39916800);

        // Pass a safe surrogate into sqrt so that CppAD never evaluates
        // d/dx[sqrt(x)] = 1/(2*sqrt(x)) at x=0 during reverse mode.
        // The false branch (theta2 >= eps2) uses the real value; the true branch
        // uses 1, whose derivative is zero, so no chain-rule division by zero.
        const S theta2_for_sqrt = condexp_lt(theta2, eps2, S(1), theta2);
        const S theta = sqrt_s(theta2_for_sqrt);

        // Further protect the explicit denominator divisions in the trig branch.
        const S theta_safe = condexp_lt(theta2, eps2, S(1), theta);
        const S theta2_safe = condexp_lt(theta2, eps2, S(1), theta2);

        const S A_trig = sin_s(theta) / theta_safe;

        // B: use stable half-angle identity to avoid cancellation:
        // 1 - cos(theta) = 2 sin^2(theta/2)
        const S half = theta / S(2);
        const S sh = sin_s(half);
        const S B_trig = (S(2) * sh * sh) / theta2_safe;

        // C: use C = (1 - A)/theta^2 (works well once theta is not tiny)
        const S C_trig = (S(1) - A_trig) / theta2_safe;

        A = condexp_lt(theta2, eps2, A_ser, A_trig);
        B = condexp_lt(theta2, eps2, B_ser, B_trig);
        C = condexp_lt(theta2, eps2, C_ser, C_trig);
    }

    // -------------------- SE(3) left-Jacobian coupling coefficients --------------------
    // The translational block of the SE(3) left Jacobian J_l = sum ad^k/(k+1)! is
    //   Q(w, v) = V/2 + C (WV + VW + WVW)
    //           + q2 (WWV + VWW - 3 WVW) + q3 (WVWW + WWVW),     W = [w]x, V = [v]x,
    // with C = (theta - sin theta)/theta^3 (so3_ABC) and
    //   q2 = (theta^2 + 2 cos theta - 2)/(2 theta^4) = (1 - 2B)/(2 theta^2)
    //   q3 = (2 theta - 3 sin theta + theta cos theta)/(2 theta^5) = (3C - B)/(2 theta^2).
    // Both closed forms cancel catastrophically for small theta (q3 loses all digits near 1e-4), so
    // the Taylor series
    //   q2 = sum_{k>=2} (-1)^k theta^(2k-4)/(2k)!,   q3 = sum_{k>=2} (-1)^k (k-1) theta^(2k-4)/(2k+1)!
    // is used below theta = 0.1 (theta2 < 1e-2; six terms, truncation below 1e-16). CondExp keeps
    // the switch AD-safe in the same way as so3_ABC, and the dead branch divides a safe surrogate.
    template <class S>
    inline void so3_Qcoeffs(const S& theta2, const S& B, const S& C, S& q2, S& q3)
    {
        const S eps2 = S(1e-2);
        const S t2 = theta2;

        const S q2_ser = S(0.041666666666666664) + t2 * (S(-0.001388888888888889) + t2 * (S(2.48015873015873e-05) + t2 * (S(-2.755731922398589e-07) + t2 * (S(2.08767569878681e-09) + t2 * (S(-1.1470745597729725e-11))))));
        const S q3_ser = S(0.008333333333333333) + t2 * (S(-0.0003968253968253968) + t2 * (S(8.267195767195768e-06) + t2 * (S(-1.0020843354176688e-07) + t2 * (S(8.029521918410807e-10) + t2 * (S(-4.58829823909189e-12))))));

        const S theta2_safe = condexp_lt(theta2, eps2, S(1), theta2);
        const S q2_trig = (S(1) - S(2) * B) / (S(2) * theta2_safe);
        const S q3_trig = (S(3) * C - B) / (S(2) * theta2_safe);

        q2 = condexp_lt(theta2, eps2, q2_ser, q2_trig);
        q3 = condexp_lt(theta2, eps2, q3_ser, q3_trig);
    }
} // namespace Aetherion::Math

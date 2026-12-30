// Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT License-Filename: LICENSE
//
// Compatibility check for ADR-0001: every legacy include path of a header that moved into Aetherion::Math still
// compiles, and yields the same entities as the Math path.

#include <Aetherion/Config.h>
#include <catch2/catch_test_macros.hpp>

#include <type_traits>

// Legacy paths (forwarding headers).
#include <Aetherion/ODE/RKMK/Core/Scalar.h>
#include <Aetherion/ODE/RKMK/Lie/Math.h>
#include <Aetherion/ODE/RKMK/Lie/SE3.h>
#include <Aetherion/ODE/RKMK/Lie/SE3EigenInterop.h>
#include <Aetherion/ODE/RKMK/Lie/SO3.h>

// Canonical paths (must be include-guarded against the above).
#include <Aetherion/Math/Lie/SE3.h>
#include <Aetherion/Math/Lie/SO3.h>
#include <Aetherion/Math/SE23.h>
#include <Aetherion/Math/Scalar.h>

TEST_CASE("Forwarding headers expose the Math entities", "[math][forwarding]")
{
    using SE3d = Aetherion::Math::Lie::SE3<double>;
    STATIC_REQUIRE(std::is_same_v<SE3d::Tangent, Eigen::Matrix<double, 6, 1>>);
    const Eigen::Vector3d w(0.1, 0.2, 0.3);
    const auto R = Aetherion::Math::Lie::SO3::Exp_R(w);
    CHECK((R * R.transpose() - Eigen::Matrix3d::Identity()).norm() < 1e-12);
}

#if AETHERION_HAS_AD
TEST_CASE("Legacy Core spellings of the scalar helpers name the Math entities", "[math][forwarding]")
{
    namespace Core = Aetherion::ODE::RKMK::Core;
    namespace M = Aetherion::Math;

    // The same trait, not a look-alike: a specialisation seen through one spelling is seen through the other.
    STATIC_REQUIRE(std::is_same_v<Core::is_cppad_ad<CppAD::AD<double>>, M::is_cppad_ad<CppAD::AD<double>>>);
    STATIC_REQUIRE(Core::is_cppad_ad_v<CppAD::AD<double>>);
    STATIC_REQUIRE_FALSE(Core::is_cppad_ad_v<double>);

    // The same function templates: their addresses coincide.
    CHECK(&Core::sqrt_s<double> == &M::sqrt_s<double>);
    CHECK(&Core::sin_s<double> == &M::sin_s<double>);
    CHECK(&Core::cos_s<double> == &M::cos_s<double>);
    CHECK(&Core::abs_s<double> == &M::abs_s<double>);
    CHECK(&Core::condexp_lt<double> == &M::condexp_lt<double>);
    CHECK(&Core::condexp_le<double> == &M::condexp_le<double>);
    CHECK(&Core::condexp_gt<double> == &M::condexp_gt<double>);
    CHECK(&Core::condexp_ge<double> == &M::condexp_ge<double>);
    CHECK(&Core::so3_ABC<double> == &M::so3_ABC<double>);
    CHECK(&Core::so3_Qcoeffs<double> == &M::so3_Qcoeffs<double>);
}
#endif

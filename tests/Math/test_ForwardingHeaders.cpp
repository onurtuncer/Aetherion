// Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT License-Filename: LICENSE
//
// Compatibility check for ADR-0001: every legacy include path of a header that moved into Aetherion::Math still
// compiles, and yields the same entities as the Math path.

#include <catch2/catch_test_macros.hpp>

#include <type_traits>

// Legacy paths (forwarding headers).
#include <Aetherion/ODE/RKMK/Core/Scalar.h>
#include <Aetherion/ODE/RKMK/Lie/Math.h>
#include <Aetherion/ODE/RKMK/Lie/SE3.h>
#include <Aetherion/ODE/RKMK/Lie/SE3EigenInterop.h>
#include <Aetherion/ODE/RKMK/Lie/SO3.h>
#include <Aetherion/Estimation/SE23.h>

// Canonical paths (must be include-guarded against the above).
#include <Aetherion/Math/Lie/SE3.h>
#include <Aetherion/Math/Lie/SO3.h>
#include <Aetherion/Math/SE23.h>
#include <Aetherion/Math/Scalar.h>

TEST_CASE("Forwarding headers expose the Math entities", "[math][forwarding]")
{
    using SE3d = Aetherion::ODE::RKMK::Lie::SE3<double>;
    STATIC_REQUIRE(std::is_same_v<SE3d::Tangent, Eigen::Matrix<double, 6, 1>>);
    // SE23 moved from Aetherion::Estimation to Aetherion::ODE::RKMK::Lie; the old name is an alias of the same type.
    STATIC_REQUIRE(std::is_same_v<Aetherion::Estimation::SE23<double>, Aetherion::ODE::RKMK::Lie::SE23<double>>);
    const Eigen::Vector3d w(0.1, 0.2, 0.3);
    const auto R = Aetherion::ODE::RKMK::Lie::SO3::Exp_R(w);
    CHECK((R * R.transpose() - Eigen::Matrix3d::Identity()).norm() < 1e-12);
}

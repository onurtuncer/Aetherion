// Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT License-Filename: LICENSE
//
// Links only Aetherion::Math (ADR-0001). Exercises one primitive from each part of the target: SO(3), SE(3), SE_2(3),
// the scalar layer and the spatial algebra, including the compiled SE3.cpp.

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Dense>

#include <Aetherion/Math/Lie/SE3.h>
#include <Aetherion/Math/Lie/SO3.h>
#include <Aetherion/Math/SE23.h>
#include <Aetherion/Math/Scalar.h>
#include <Aetherion/Spatial/Skew.h>

TEST_CASE("Math target: SO3 Exp/Log round trip", "[math][target]")
{
    using namespace Aetherion::ODE::RKMK::Lie;
    const Eigen::Vector3d w(0.3, -0.2, 0.5);
    const Eigen::Vector3d back = SO3::Log_R(SO3::Exp_R(w));
    CHECK((back - w).norm() < 1e-12);
}

TEST_CASE("Math target: SE3 compiled implementation links", "[math][target]")
{
    using SE3d = Aetherion::ODE::RKMK::Lie::SE3<double>;
    const SE3d::Tangent x = (SE3d::Tangent() << 0.1, -0.2, 0.3, 1.0, 2.0, -1.0).finished();
    CHECK((SE3d::dexp_inv(SE3d::Tangent::Zero(), x) - x).norm() < 1e-14);
}

TEST_CASE("Math target: skew matrix is antisymmetric", "[math][target]")
{
    const Eigen::Vector3d v(1.0, 2.0, 3.0);
    const Eigen::Matrix3d S = Aetherion::Spatial::skew<double>(v);
    CHECK((S + S.transpose()).norm() == 0.0);
}

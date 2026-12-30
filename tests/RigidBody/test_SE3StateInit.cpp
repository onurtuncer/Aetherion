// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// test_SE3StateInit.cpp
//
// SE3 carries its rotation as the matrix R only (ADR-0003 finding 5).
//
// History: SE3 used to store a quaternion q next to R and rebuild and normalise q on
// every product and inverse. Initialisers that set R but not q then produced a state in
// which the two disagreed, and the RKMK integrator, which read q, silently integrated
// from the wrong attitude. With q gone the disagreement cannot be written. These tests
// pin the replacement contract:
//   - R is stored exactly as given and exactly as multiplied, with no projection;
//   - rotation() is derived from R on demand and always agrees with it;
//   - the group law is branch-free, so a recorded AD tape stays valid at other points.

#include <Aetherion/Config.h>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#if AETHERION_HAS_AD
#include <cppad/cppad.hpp>
#endif
#include <numbers>

#include <Aetherion/Math/Lie/SE3.h>

namespace {

    using SE3d = Aetherion::Math::Lie::SE3<double>;
    using Quat = Eigen::Quaterniond;

    Eigen::Matrix3d rot(double deg, const Eigen::Vector3d& axis)
    {
        return Eigen::AngleAxisd(deg * std::numbers::pi / 180.0, axis.normalized()).toRotationMatrix();
    }

} // namespace

TEST_CASE("SE3: default rotation() is the identity quaternion", "[se3][quaternion]")
{
    const SE3d g;
    CHECK(g.R.isApprox(Eigen::Matrix3d::Identity(), 0.0));
    CHECK(g.rotation().angularDistance(Quat::Identity()) == Catch::Approx(0.0).margin(1e-15));
}

TEST_CASE("SE3: rotation() is derived from R and agrees with it", "[se3][quaternion]")
{
    const Eigen::Matrix3d R = rot(70.0, { 1.0, 2.0, -0.5 });
    const SE3d g(R, { 1.0, 2.0, 3.0 });

    CHECK(g.rotation().norm() == Catch::Approx(1.0).margin(1e-15));
    CHECK(g.rotation().toRotationMatrix().isApprox(R, 1e-14));
}

TEST_CASE("SE3(R, p) stores R exactly, with no projection through a quaternion", "[se3][quaternion]")
{
    Eigen::Matrix3d R = rot(33.0, { 0.0, 1.0, 1.0 });
    R(0, 0) += 1e-7; // deliberately slightly non-orthogonal
    const SE3d g(R, Eigen::Vector3d::Zero());
    CHECK(g.R == R);
}

TEST_CASE("SE3 quaternion constructor builds R from the normalised quaternion", "[se3][quaternion]")
{
    const Quat q(0.3, -0.4, 0.5, 0.7); // not unit
    const SE3d g(q, Eigen::Vector3d::Zero());
    CHECK(g.R.isApprox(q.normalized().toRotationMatrix(), 1e-15));
}

TEST_CASE("SE3 product and inverse touch only R and p", "[se3][group-law]")
{
    const SE3d a(rot(25.0, { 1, 0, 0 }), { 1.0, 0.0, 2.0 });
    const SE3d b(rot(-40.0, { 0, 1, 1 }), { -3.0, 4.0, 0.5 });

    const SE3d ab = a * b;
    CHECK(ab.R == a.R * b.R);
    CHECK(ab.p == a.p + a.R * b.p);

    const SE3d inv = a.inverse();
    CHECK(inv.R == a.R.transpose());
    CHECK(inv.p == -(a.R.transpose() * a.p));
}

TEST_CASE("SE3 group law: a long product stays a rotation to roundoff without renormalisation", "[se3][group-law]")
{
    const SE3d step(rot(0.37, { 1.0, 0.3, -0.2 }), { 0.01, 0.0, 0.0 });
    SE3d g;
    for (int i = 0; i < 100000; ++i)
        g = g * step;

    const double orth = (g.R.transpose() * g.R - Eigen::Matrix3d::Identity()).norm();
    // Roundoff random-walks; this bounds it far below any level that would call for an ad hoc projection.
    CHECK(orth < 1e-10);
    CHECK(g.R.determinant() == Catch::Approx(1.0).margin(1e-10));
}

#if AETHERION_HAS_AD
TEST_CASE("SE3 product is branch-free under CppAD: a tape recorded at one point is valid at another", "[se3][ad]")
{
    using AD = CppAD::AD<double>;
    using SE3ad = Aetherion::Math::Lie::SE3<AD>;

    const Eigen::Matrix3d Ra = rot(20.0, { 1, 0, 0 });
    const Eigen::Matrix3d Rb = rot(30.0, { 0, 1, 0 });

    // Independent variables: the nine entries of Rb (column-major) and the translation of b.
    std::vector<AD> x(12);
    for (int i = 0; i < 9; ++i)
        x[static_cast<std::size_t>(i)] = Rb.data()[i];
    for (int i = 0; i < 3; ++i)
        x[(9U + static_cast<std::size_t>(i))] = 0.1 * (i + 1);
    CppAD::Independent(x);

    SE3ad a;
    for (int i = 0; i < 9; ++i)
        a.R.data()[i] = Ra.data()[i];
    a.p = Eigen::Matrix<AD, 3, 1>(1.0, 2.0, 3.0);
    SE3ad b;
    for (int i = 0; i < 9; ++i)
        b.R.data()[i] = x[static_cast<std::size_t>(i)];
    b.p = Eigen::Matrix<AD, 3, 1>(x[9], x[10], x[11]);

    const SE3ad c = a * b;
    std::vector<AD> y(12);
    for (int i = 0; i < 9; ++i)
        y[static_cast<std::size_t>(i)] = c.R.data()[i];
    for (int i = 0; i < 3; ++i)
        y[(9U + static_cast<std::size_t>(i))] = c.p[i];
    CppAD::ADFun<double> f(x, y);

    // Evaluate at a very different rotation (different trace sign) and compare with the plain-double product.
    const Eigen::Matrix3d Rb2 = rot(170.0, { 1, 1, 0 });
    std::vector<double> x2(12);
    for (int i = 0; i < 9; ++i)
        x2[static_cast<std::size_t>(i)] = Rb2.data()[i];
    x2[9] = -1.0;
    x2[10] = 0.5;
    x2[11] = 2.0;
    const std::vector<double> y2 = f.Forward(0, x2);

    const SE3d ref = SE3d(Ra, { 1.0, 2.0, 3.0 }) * SE3d(Rb2, { -1.0, 0.5, 2.0 });
    for (int i = 0; i < 9; ++i)
        CHECK(y2[static_cast<std::size_t>(i)] == Catch::Approx(ref.R.data()[i]).margin(1e-14));
    for (int i = 0; i < 3; ++i)
        CHECK(y2[(9U + static_cast<std::size_t>(i))] == Catch::Approx(ref.p[i]).margin(1e-14));
}
#endif

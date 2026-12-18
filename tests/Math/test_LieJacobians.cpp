// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// ADR-0003 acceptance evidence: independent two-sided checks of the differential of Exp.
//
// The oracle never touches the code under test. Exp is a scaling-and-squaring Taylor series of the hat matrix; the
// differential is a central finite difference of that matrix function, trivialised on the left (D Exp_a[b] Exp(-a)) or on
// the right (Exp(-a) D Exp_a[b]) exactly as the ADR defines J_l and J_r. The library's SO3::LeftJacobian,
// SE3::dexp_inv, SE3::dexp_inv_left and SE23::Exp are then compared with that oracle, for SO(3), SE(3) and SE_2(3),
// at nonidentity base points, on both sides of the small-angle switch and near the rotation cut.
//
// Links only Aetherion::Math (ADR-0001).

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <functional>
#include <numbers>

#include <Eigen/Dense>

#include <Aetherion/Math/Lie/SE3.h>
#include <Aetherion/Math/Lie/SO3.h>
#include <Aetherion/Math/SE23.h>
#include <Aetherion/Spatial/Skew.h>

namespace {

    namespace Lie = Aetherion::ODE::RKMK::Lie;
    using Eigen::MatrixXd;
    using Eigen::Vector3d;
    using Eigen::VectorXd;

    // ------------------------------------------------------------------------------------------------------------
    // Independent oracle
    // ------------------------------------------------------------------------------------------------------------

    /// Matrix exponential by scaling and squaring of a 30-term Taylor series. Shares no code with the library.
    MatrixXd expm(const MatrixXd& A)
    {
        const double n = A.cwiseAbs().rowwise().sum().maxCoeff();
        int s = 0;
        while (n / std::pow(2.0, s) > 0.25) ++s;
        const MatrixXd As = A / std::pow(2.0, s);
        MatrixXd term = MatrixXd::Identity(A.rows(), A.cols());
        MatrixXd sum = term;
        for (int k = 1; k <= 30; ++k) {
            term = term * As / static_cast<double>(k);
            sum += term;
        }
        for (int i = 0; i < s; ++i) sum = sum * sum;
        return sum;
    }

    Eigen::Matrix3d skew3(const Vector3d& w) { return { Aetherion::Spatial::skew<double>(w) }; }

    Vector3d vee3(const Eigen::Matrix3d& W) { return { W(2, 1), W(0, 2), W(1, 0) }; }

    // A Lie algebra "kind" bundles the matrix realisation, the coordinate order and the ad matrix.
    struct Kind
    {
        int dim;                                      // number of algebra coordinates
        int mat;                                      // size of the matrix realisation
        std::function<MatrixXd(const VectorXd&)> hat; // coordinates -> matrix
        std::function<VectorXd(const MatrixXd&)> vee; // matrix -> coordinates
        std::function<MatrixXd(const VectorXd&)> ad;  // coordinates -> ad matrix (dim x dim)
    };

    // so(3): coordinates w
    const Kind so3Kind{
        3, 3,
        [](const VectorXd& a) { return MatrixXd(skew3(a)); },
        [](const MatrixXd& M) { return VectorXd(vee3(M)); },
        [](const VectorXd& a) { return MatrixXd(skew3(a)); }
    };

    // se(3): coordinates (angular, linear), matrix [[W v],[0 0]]
    const Kind se3Kind{
        6, 4,
        [](const VectorXd& a) {
            MatrixXd M = MatrixXd::Zero(4, 4);
            M.block<3, 3>(0, 0) = skew3(a.head<3>());
            M.block<3, 1>(0, 3) = a.tail<3>();
            return M;
        },
        [](const MatrixXd& M) {
            VectorXd a(6);
            a.head<3>() = vee3(M.block<3, 3>(0, 0));
            a.tail<3>() = M.block<3, 1>(0, 3);
            return a;
        },
        [](const VectorXd& a) {
            MatrixXd A = MatrixXd::Zero(6, 6);
            A.block<3, 3>(0, 0) = skew3(a.head<3>());
            A.block<3, 3>(3, 0) = skew3(a.tail<3>());
            A.block<3, 3>(3, 3) = skew3(a.head<3>());
            return A;
        }
    };

    // se_2(3): coordinates (rotation, velocity, position), matrix [[W nu rho],[0 0 0],[0 0 0]]
    const Kind se23Kind{
        9, 5,
        [](const VectorXd& a) {
            MatrixXd M = MatrixXd::Zero(5, 5);
            M.block<3, 3>(0, 0) = skew3(a.head<3>());
            M.block<3, 1>(0, 3) = a.segment<3>(3);
            M.block<3, 1>(0, 4) = a.segment<3>(6);
            return M;
        },
        [](const MatrixXd& M) {
            VectorXd a(9);
            a.head<3>() = vee3(M.block<3, 3>(0, 0));
            a.segment<3>(3) = M.block<3, 1>(0, 3);
            a.segment<3>(6) = M.block<3, 1>(0, 4);
            return a;
        },
        [](const VectorXd& a) {
            MatrixXd A = MatrixXd::Zero(9, 9);
            const Eigen::Matrix3d W = skew3(a.head<3>());
            A.block<3, 3>(0, 0) = W;
            A.block<3, 3>(3, 0) = skew3(a.segment<3>(3));
            A.block<3, 3>(3, 3) = W;
            A.block<3, 3>(6, 0) = skew3(a.segment<3>(6));
            A.block<3, 3>(6, 6) = W;
            return A;
        }
    };

    MatrixXd OracleExp(const Kind& k, const VectorXd& a) { return expm(k.hat(a)); }

    /// Central finite-difference differential of the oracle Exp, trivialised on one side. Column j is
    /// vee( D Exp_a[e_j] Exp(-a) ) (left) or vee( Exp(-a) D Exp_a[e_j] ) (right). g0 multiplies on the stated side to
    /// show the result does not depend on the base point.
    MatrixXd NumericJacobian(const Kind& k, const VectorXd& a, bool left, const MatrixXd& g0)
    {
        const double h = 1e-6;
        MatrixXd J(k.dim, k.dim);
        for (int j = 0; j < k.dim; ++j) {
            VectorXd e = VectorXd::Zero(k.dim);
            e(j) = h;
            MatrixXd Fp, Fm, F0;
            if (left) { // g = Exp(a) g0, spatial velocity g' g^-1
                Fp = OracleExp(k, a + e) * g0;
                Fm = OracleExp(k, a - e) * g0;
                F0 = OracleExp(k, a) * g0;
                J.col(j) = k.vee(MatrixXd((Fp - Fm) / (2 * h) * F0.inverse()));
            } else { // g = g0 Exp(a), body velocity g^-1 g'
                Fp = g0 * OracleExp(k, a + e);
                Fm = g0 * OracleExp(k, a - e);
                F0 = g0 * OracleExp(k, a);
                J.col(j) = k.vee(MatrixXd(F0.inverse() * (Fp - Fm) / (2 * h)));
            }
        }
        return J;
    }

    /// J_l(a) = sum_k ad_a^k / (k+1)!  (ADR-0003, the integral of exp(s ad_a) over [0,1]).
    MatrixXd SeriesJl(const Kind& k, const VectorXd& a)
    {
        const MatrixXd ad = k.ad(a);
        MatrixXd term = MatrixXd::Identity(k.dim, k.dim);
        MatrixXd sum = term;
        for (int i = 1; i <= 40; ++i) {
            term = term * ad / static_cast<double>(i + 1);
            sum += term;
        }
        return sum;
    }

    MatrixXd Identity(int n) { return MatrixXd::Identity(n, n); }

    /// A fixed nonidentity base point of the matrix group: rotation about a skew axis plus translations.
    MatrixXd BasePoint(const Kind& k)
    {
        VectorXd b = VectorXd::Zero(k.dim);
        b.head<3>() = Vector3d(0.4, -0.7, 0.25);
        if (k.dim >= 6) b.segment<3>(3) = Vector3d(1.5, -2.0, 0.5);
        if (k.dim >= 9) b.segment<3>(6) = Vector3d(-3.0, 0.75, 2.5);
        return OracleExp(k, b);
    }

    VectorXd Direction(const Kind& k, double scale)
    {
        VectorXd d = VectorXd::Zero(k.dim);
        const std::array<double, 9> dirs = { 0.3, -0.5, 0.8, 0.6, -0.2, 0.9, -0.4, 0.7, 0.1 };
        for (int i = 0; i < k.dim; ++i) d(i) = dirs[i];
        d.head<3>() = d.head<3>().normalized() * scale;
        return d;
    }

    // Angles on both sides of the so3_ABC switch (theta = 1e-4), ordinary rotations and the neighbourhood of pi.
    const std::array<double, 12> kAngles = { 0.0, 1e-9, 5e-5, 9.9e-5, 1.01e-4, 2e-4, 1e-2, 0.3, 1.0, 2.0, 3.0, 3.1 };

} // namespace

// ------------------------------------------------------------------------------------------------------------
// The oracle itself: group, bracket and Adjoint identities that fix the coordinate layouts
// ------------------------------------------------------------------------------------------------------------

TEST_CASE("Oracle: ad is the vee of the matrix commutator in every layout", "[math][adr0003][oracle]")
{
    for (const Kind* k : { &so3Kind, &se3Kind, &se23Kind }) {
        const VectorXd a = Direction(*k, 0.7);
        VectorXd b = VectorXd::Zero(k->dim);
        for (int i = 0; i < k->dim; ++i) b(i) = 0.1 * (i + 1) * ((i % 2) ? -1.0 : 1.0);
        const MatrixXd Ha = k->hat(a), Hb = k->hat(b);
        const VectorXd bracket = k->vee(MatrixXd(Ha * Hb - Hb * Ha));
        CHECK((k->ad(a) * b - bracket).norm() < 1e-13);
        // hat/vee are inverse
        CHECK((k->vee(Ha) - a).norm() < 1e-15);
    }
}

TEST_CASE("Oracle: J_l from the finite difference equals the ad series, and J_r(a) = J_l(-a)", "[math][adr0003][oracle]")
{
    for (const Kind* k : { &so3Kind, &se3Kind, &se23Kind }) {
        const VectorXd a = Direction(*k, 0.9);
        const MatrixXd Jl = NumericJacobian(*k, a, true, Identity(k->mat));
        const MatrixXd Jr = NumericJacobian(*k, a, false, Identity(k->mat));
        CHECK((Jl - SeriesJl(*k, a)).norm() < 1e-8);
        CHECK((Jr - SeriesJl(*k, -a)).norm() < 1e-8);
        // The two sides really differ for a noncommuting argument, so a swapped side cannot pass by accident.
        CHECK((Jl - Jr).norm() > 1e-2);
        // The base point multiplies on the trivialising side and drops out.
        const MatrixXd G = BasePoint(*k);
        CHECK((NumericJacobian(*k, a, true, G) - Jl).norm() < 1e-7);
        CHECK((NumericJacobian(*k, a, false, G) - Jr).norm() < 1e-7);
    }
}

TEST_CASE("Adjoint: vee(X hat(a) X^-1) equals Ad_X a for SE(3) and SE_2(3)", "[math][adr0003][adjoint]")
{
    // SE(3): Ad = [[R 0],[[p]x R, R]] on (angular, linear)
    {
        const MatrixXd G = BasePoint(se3Kind);
        const Eigen::Matrix3d R = G.block<3, 3>(0, 0);
        const Vector3d p = G.block<3, 1>(0, 3);
        MatrixXd Ad = MatrixXd::Zero(6, 6);
        Ad.block<3, 3>(0, 0) = R;
        Ad.block<3, 3>(3, 0) = skew3(p) * R;
        Ad.block<3, 3>(3, 3) = R;
        const VectorXd a = Direction(se3Kind, 0.8);
        const VectorXd viaMatrix = se3Kind.vee(MatrixXd(G * se3Kind.hat(a) * G.inverse()));
        CHECK((Ad * a - viaMatrix).norm() < 1e-12);
        // Ad is a homomorphism of the bracket: Ad_g ad_a = ad_{Ad_g a} Ad_g
        CHECK((Ad * se3Kind.ad(a) - se3Kind.ad(Ad * a) * Ad).norm() < 1e-11);
    }
    // SE_2(3): library Adjoint against the matrix conjugation, at a nonidentity element
    {
        const MatrixXd G = BasePoint(se23Kind);
        const Lie::SE23<double> X(G.block<3, 3>(0, 0), G.block<3, 1>(0, 3), G.block<3, 1>(0, 4));
        const VectorXd a = Direction(se23Kind, 0.8);
        const VectorXd viaMatrix = se23Kind.vee(MatrixXd(G * se23Kind.hat(a) * G.inverse()));
        const Eigen::Matrix<double, 9, 9> Ad = Lie::SE23<double>::Adjoint(X);
        CHECK((Ad * a - viaMatrix).norm() < 1e-12);
    }
}

// ------------------------------------------------------------------------------------------------------------
// SO(3)
// ------------------------------------------------------------------------------------------------------------

TEST_CASE("SO3: Exp_R equals the oracle exponential", "[math][adr0003][so3]")
{
    for (double th : kAngles) {
        const Vector3d w = Vector3d(0.3, -0.5, 0.8).normalized() * th;
        CHECK((Lie::SO3::Exp_R<double>(w) - expm(skew3(w))).norm() < 1e-13);
    }
}

TEST_CASE("SO3: LeftJacobian is J_l, LeftJacobian(-w) is J_r, on both sides of every threshold", "[math][adr0003][so3]")
{
    const MatrixXd G = BasePoint(so3Kind);
    for (double th : kAngles) {
        const Vector3d w = Vector3d(0.3, -0.5, 0.8).normalized() * th;
        const MatrixXd Jl = NumericJacobian(so3Kind, w, true, G);
        const MatrixXd Jr = NumericJacobian(so3Kind, w, false, G);
        INFO("theta = " << th);
        CHECK((Lie::SO3::LeftJacobian<double>(w) - Jl).norm() < 1e-8);
        CHECK((Lie::SO3::LeftJacobian<double>(Vector3d(-w)) - Jr).norm() < 1e-8);
        // Closed form against the ADR's integral definition (the ad series)
        CHECK((Lie::SO3::LeftJacobian<double>(w) - SeriesJl(so3Kind, w)).norm() < 1e-12);
        // J_r = J_l^T on SO(3)
        CHECK((Lie::SO3::LeftJacobian<double>(Vector3d(-w)) - Lie::SO3::LeftJacobian<double>(w).transpose()).norm() < 1e-14);
        // Inverse, with the matching sign
        CHECK((Lie::SO3::LeftJacobianInverse<double>(w) * Lie::SO3::LeftJacobian<double>(w) - Eigen::Matrix3d::Identity()).norm() < 1e-12);
    }
}

TEST_CASE("SO3: the small-angle switch is continuous in J_l and its inverse", "[math][adr0003][so3][branch]")
{
    const Vector3d axis = Vector3d(0.3, -0.5, 0.8).normalized();
    const double below = 1e-4 * (1.0 - 1e-9), above = 1e-4 * (1.0 + 1e-9);
    CHECK((Lie::SO3::LeftJacobian<double>(Vector3d(axis * below)) - Lie::SO3::LeftJacobian<double>(Vector3d(axis * above))).norm() < 1e-12);
    CHECK((Lie::SO3::LeftJacobianInverse<double>(Vector3d(axis * below)) - Lie::SO3::LeftJacobianInverse<double>(Vector3d(axis * above))).norm() < 1e-12);
    CHECK((Lie::SO3::Exp_R<double>(Vector3d(axis * below)) - Lie::SO3::Exp_R<double>(Vector3d(axis * above))).norm() < 1e-12);
}

TEST_CASE("SO3: Log_R inverts Exp_R as a group element near the cut at pi, and at pi itself", "[math][adr0003][so3][log]")
{
    const std::array<Vector3d, 4> axes = { Vector3d(0.3, -0.5, 0.8), Vector3d(1, 0, 0), Vector3d(0, -1, 0), Vector3d(0.1, 0.1, -0.99) };
    const std::array<double, 6> angles = { 0.5, 3.0, std::numbers::pi - 1e-3, std::numbers::pi - 1e-5, std::numbers::pi - 1e-7, std::numbers::pi };
    for (const Vector3d& a0 : axes) {
        const Vector3d axis = a0.normalized();
        for (double th : angles) {
            const Eigen::Matrix3d R = Lie::SO3::Exp_R<double>(Vector3d(axis * th));
            const Vector3d w = Lie::SO3::Log_R<double>(R);
            INFO("theta = " << th << ", axis = " << axis.transpose());
            // group equivalence, not axis-sign equality: at pi both signs are the same rotation
            CHECK((Lie::SO3::Exp_R<double>(w) - R).norm() < 1e-9);
            CHECK(w.norm() <= std::numbers::pi + 1e-9);
        }
    }
}

// ------------------------------------------------------------------------------------------------------------
// SE(3): dexp_inv and dexp_inv_left against the two-sided oracle
// ------------------------------------------------------------------------------------------------------------

TEST_CASE("SE3: Exp equals the oracle exponential of the hat matrix", "[math][adr0003][se3]")
{
    for (double th : { 0.0, 1e-9, 5e-5, 1.01e-4, 0.3, 1.0, 2.5 }) {
        const VectorXd a = Direction(se3Kind, th);
        const Lie::SE3<double> g = Lie::SE3<double>::Exp(Lie::SE3<double>::Tangent(a));
        const MatrixXd M = OracleExp(se3Kind, a);
        INFO("theta = " << th);
        CHECK((g.R - M.block<3, 3>(0, 0)).norm() < 1e-12);
        CHECK((g.p - M.block<3, 1>(0, 3)).norm() < 1e-12);
    }
}

TEST_CASE("SE3: dexp_inv(x) is J_l(x)^-1 and dexp_inv_left(x) is J_r(x)^-1, translational block included",
    "[math][adr0003][se3][dexp]")
{
    using SE3d = Lie::SE3<double>;
    const MatrixXd G = BasePoint(se3Kind);
    // The routine is a truncated Bernoulli series (terms up to ad^4), so it is only valid for small arguments; the
    // tolerance below is the contract the code can meet and the next test records where it stops.
    for (double th : { 0.0, 1e-9, 1e-3, 0.05, 0.1, 0.2 }) {
        VectorXd xs = Direction(se3Kind, th);
        xs.tail<3>() *= 0.1; // keep the translational part comparable to the rotation so the truncation is the same size
        const MatrixXd Jl = NumericJacobian(se3Kind, xs, true, G);
        const MatrixXd Jr = NumericJacobian(se3Kind, xs, false, G);
        const SE3d::Tangent xt(xs);
        INFO("theta = " << th);
        CHECK((SE3d::dexp_inv(xt) * Jl - Identity(6)).norm() < 1e-6);
        CHECK((SE3d::dexp_inv_left(xt) * Jr - Identity(6)).norm() < 1e-6);
        // dexp_inv_left is dexp_inv at the negated argument
        CHECK((SE3d::dexp_inv_left(xt) - SE3d::dexp_inv(SE3d::Tangent(-xt))).norm() < 1e-15);
    }
}

TEST_CASE("SE3: the wrong side is detected (negative control for the sign of the argument)", "[math][adr0003][se3][dexp]")
{
    using SE3d = Lie::SE3<double>;
    const VectorXd xs = Direction(se3Kind, 0.3);
    const MatrixXd Jl = NumericJacobian(se3Kind, xs, true, Identity(4));
    const MatrixXd Jr = NumericJacobian(se3Kind, xs, false, Identity(4));
    const SE3d::Tangent xt(xs);
    // dexp_inv_left pairs with J_r, not J_l; the cross products are visibly not the identity.
    CHECK((SE3d::dexp_inv(xt) * Jr - Identity(6)).norm() > 1e-2);
    CHECK((SE3d::dexp_inv_left(xt) * Jl - Identity(6)).norm() > 1e-2);
}

TEST_CASE("SE3: truncation error of dexp_inv grows with |x| (documented domain)", "[math][adr0003][se3][dexp][domain]")
{
    using SE3d = Lie::SE3<double>;
    // Residual |dexp_inv(x) J_l(x) - I| against the ad series J_l (40 terms, converged) at growing rotation angle.
    double previous = 0.0;
    for (double th : { 0.1, 0.4, 0.8, 1.6, 3.0 }) {
        const VectorXd x = Direction(se3Kind, th);
        const double err = (SE3d::dexp_inv(SE3d::Tangent(x)) * SeriesJl(se3Kind, x) - Identity(6)).norm();
        INFO("theta = " << th << " residual = " << err);
        CHECK(err >= previous); // monotone in the tested range
        previous = err;
        if (th <= 0.1) CHECK(err < 1e-5);
    }
    // At the large end the truncation is not small: the routine must not be used there without a larger-order series.
    CHECK(previous > 1e-2);
}

// ------------------------------------------------------------------------------------------------------------
// SE_2(3)
// ------------------------------------------------------------------------------------------------------------

TEST_CASE("SE23: Exp equals the oracle exponential and Log inverts it", "[math][adr0003][se23]")
{
    for (double th : { 0.0, 1e-9, 5e-5, 1.01e-4, 0.3, 1.0, 2.5 }) {
        const VectorXd a = Direction(se23Kind, th);
        const Lie::SE23<double> X = Lie::SE23<double>::Exp(Lie::SE23<double>::Tangent(a));
        const MatrixXd M = OracleExp(se23Kind, a);
        INFO("theta = " << th);
        CHECK((X.R - M.block<3, 3>(0, 0)).norm() < 1e-12);
        CHECK((X.v - M.block<3, 1>(0, 3)).norm() < 1e-12);
        CHECK((X.p - M.block<3, 1>(0, 4)).norm() < 1e-12);
        CHECK((Lie::SE23<double>::Log(X) - a).norm() < 1e-9);
    }
}

TEST_CASE("SE23: J_l of the group, including the translational blocks, equals the oracle on both sides",
    "[math][adr0003][se23][dexp]")
{
    // The library does not expose a 9x9 J_l. Its Exp is (Exp(phi), J_l(phi) nu, J_l(phi) rho); the 9x9 differential of
    // that map, trivialised on the left, must equal the series of the SE_2(3) ad matrix. This is the SE_2(3)
    // translational-block check that ADR-0003 asks for. The differential of the library's Exp is taken by central
    // difference of the library itself and compared with the oracle's series.
    using SE23d = Lie::SE23<double>;
    for (double th : { 1e-9, 5e-5, 9.9e-5, 1.01e-4, 0.3, 1.0, 2.0, 3.0 }) {
        const VectorXd a = Direction(se23Kind, th);
        const double h = 1e-6;
        MatrixXd Jl(9, 9), Jr(9, 9);
        const auto toMat = [](const SE23d& X) {
            MatrixXd M = MatrixXd::Identity(5, 5);
            M.block<3, 3>(0, 0) = X.R;
            M.block<3, 1>(0, 3) = X.v;
            M.block<3, 1>(0, 4) = X.p;
            return M;
        };
        const auto F = [&](const VectorXd& v) { return toMat(SE23d::Exp(SE23d::Tangent(v))); };
        for (int j = 0; j < 9; ++j) {
            VectorXd e = VectorXd::Zero(9);
            e(j) = h;
            const MatrixXd dF = (F(a + e) - F(a - e)) / (2 * h);
            Jl.col(j) = se23Kind.vee(MatrixXd(dF * F(a).inverse()));
            Jr.col(j) = se23Kind.vee(MatrixXd(F(a).inverse() * dF));
        }
        INFO("theta = " << th);
        CHECK((Jl - SeriesJl(se23Kind, a)).norm() < 1e-7);
        CHECK((Jr - SeriesJl(se23Kind, -a)).norm() < 1e-7);
        // The lower-left blocks are nonzero for nonzero v, p: a rotation-only Jacobian would fail here.
        CHECK(Jl.block<6, 3>(3, 0).norm() > 1e-3);
    }
}

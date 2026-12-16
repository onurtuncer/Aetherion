// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

// ADR-0002: a covariance is only meaningful with its error chart. The estimator
// has two (right- and left-invariant); they are related by the adjoint of the
// estimate, xi_R = Ad_X xi_L, and a covariance moves between them as J P J^T with
// J = diag(Ad_X, I). Checked here against finite perturbations of the real
// retract/error maps, not against the formula it is meant to verify.

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include <Eigen/Dense>

#include <Aetherion/Estimation/EstimationState.h>

using namespace Aetherion::Estimation;

namespace {
    using State = EstimationState<double>;
    using MatX = Eigen::MatrixXd;
    using VecX = Eigen::VectorXd;
    using Mat3 = Eigen::Matrix3d;
    using Vec3 = Eigen::Vector3d;

    const Configuration& cfg() { return kNavBaroGnss16; }

    State makeState(double yaw, double pitch, double roll)
    {
        State x;
        const Mat3 R = (Eigen::AngleAxisd(yaw, Vec3::UnitZ()) * Eigen::AngleAxisd(pitch, Vec3::UnitY()) *
                        Eigen::AngleAxisd(roll, Vec3::UnitX()))
                           .toRotationMatrix();
        x.X = Aetherion::ODE::RKMK::Lie::SE23<double>(R, Vec3(120.0, -35.0, 8.0), Vec3(2400.0, -1800.0, 950.0));
        x.gyroBias = Vec3(1e-3, -2e-3, 5e-4);
        x.accelBias = Vec3(0.02, 0.01, -0.03);
        x.baroBias = 4.0;
        return x;
    }

    // Block diag(Ad_X, I) on the 16-dimensional error vector.
    MatX adjointOnError(const State& x)
    {
        MatX J = MatX::Identity(cfg().dimension(), cfg().dimension());
        J.block<9, 9>(cfg().offset(BlockId::NavCore), cfg().offset(BlockId::NavCore)) = Aetherion::ODE::RKMK::Lie::SE23<double>::Adjoint(x.X);
        return J;
    }

    // g(xi_L) = right-invariant error of the state that is xi_L away in the left chart.
    VecX leftToRight(const State& x, const VecX& xiL)
    {
        const State other = x.template retract<ErrorConvention::LeftInvariant>(cfg(), xiL);
        return x.template error<ErrorConvention::RightInvariant>(cfg(), other);
    }

    VecX rightToLeft(const State& x, const VecX& xiR)
    {
        const State other = x.template retract<ErrorConvention::RightInvariant>(cfg(), xiR);
        return x.template error<ErrorConvention::LeftInvariant>(cfg(), other);
    }

    template <class F>
    MatX finiteDifferenceJacobian(const F& g, int n, double h)
    {
        MatX J(n, n);
        for (int j = 0; j < n; ++j)
        {
            VecX e = VecX::Zero(n);
            e[j] = h;
            J.col(j) = (g(e) - g(-e)) / (2.0 * h);
        }
        return J;
    }

    MatX physicalP(int n)
    {
        // Attitude [rad], velocity [m/s], position [m], then the bias blocks; cross terms included.
        VecX sigma(n);
        sigma << 2e-2, 2e-2, 3e-2, 0.2, 0.2, 0.3, 1.0, 1.0, 1.5, 1e-3, 1e-3, 1e-3, 0.02, 0.02, 0.02, 1.0;
        MatX C = MatX::Identity(n, n);
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < i; ++j) C(i, j) = C(j, i) = 0.25 * std::sin(1.0 + 3.0 * i + 0.7 * j) / (1.0 + 0.2 * (i - j));
        // Keep positive definite: shift the spectrum if needed.
        const double lmin = Eigen::SelfAdjointEigenSolver<MatX>(C).eigenvalues().minCoeff();
        if (lmin < 0.1) C += (0.1 - lmin) * MatX::Identity(n, n);
        return sigma.asDiagonal() * C * sigma.asDiagonal();
    }

    // Second moment of g(+-s L e_i) -> J P J^T as s -> 0 (symmetric sigma points, no linearisation of g).
    template <class F>
    MatX sampledCovariance(const F& g, const MatX& P, double s)
    {
        const MatX L = Eigen::LLT<MatX>(P).matrixL();
        MatX out = MatX::Zero(P.rows(), P.cols());
        for (int i = 0; i < P.cols(); ++i)
        {
            const VecX yp = g(VecX(s * L.col(i))), ym = g(VecX(-s * L.col(i)));
            out += (yp * yp.transpose() + ym * ym.transpose());
        }
        return out / (2.0 * s * s);
    }
} // namespace

TEST_CASE("Charts - the error maps are exact inverses of retract", "[adr0002][charts]")
{
    const State x = makeState(0.4, -0.2, 0.1);
    VecX xi = VecX::Zero(cfg().dimension());
    xi << 0.01, -0.02, 0.015, 0.3, -0.2, 0.1, 5.0, -3.0, 2.0, 1e-4, 2e-4, -1e-4, 0.001, 0.002, -0.001, 0.5;
    for (auto round : { 0, 1 })
    {
        const State y = round == 0 ? x.retract<ErrorConvention::RightInvariant>(cfg(), xi)
                                   : x.retract<ErrorConvention::LeftInvariant>(cfg(), xi);
        const VecX back = round == 0 ? x.error<ErrorConvention::RightInvariant>(cfg(), y)
                                     : x.error<ErrorConvention::LeftInvariant>(cfg(), y);
        REQUIRE((back - xi).norm() < 1e-10);
    }
}

TEST_CASE("Charts - the Jacobian between charts is diag(Ad_X, I)", "[adr0002][charts]")
{
    for (const State& x : { makeState(0.4, -0.2, 0.1), makeState(-2.5, 0.9, -1.2), makeState(0.0, 0.0, 0.0) })
    {
        const int n = cfg().dimension();
        const MatX Ad = adjointOnError(x);

        const MatX J_lr = finiteDifferenceJacobian([&](const VecX& e) { return leftToRight(x, e); }, n, 1e-6);
        const MatX J_rl = finiteDifferenceJacobian([&](const VecX& e) { return rightToLeft(x, e); }, n, 1e-6);

        // Central differences carry ~ eps * |g| / h of roundoff; entries of Ad reach ~ |p| = 3e3 m.
        const double scale = 1.0 + Ad.cwiseAbs().maxCoeff();
        INFO("max |J_lr - Ad| = " << (J_lr - Ad).cwiseAbs().maxCoeff() << " (scale " << scale << ")");
        REQUIRE((J_lr - Ad).cwiseAbs().maxCoeff() < 1e-8 * scale);
        // And the other way is the inverse (not the transpose).
        REQUIRE((J_rl - Ad.inverse()).cwiseAbs().maxCoeff() < 1e-8 * scale);
        REQUIRE((J_rl * J_lr - MatX::Identity(n, n)).cwiseAbs().maxCoeff() < 1e-9 * scale * scale);

        // Biases are additive in both charts: identity block.
        const int b = cfg().offset(BlockId::GyroBias);
        REQUIRE((J_lr.bottomRightCorner(n - b, n - b) - MatX::Identity(n - b, n - b)).norm() < 1e-8);
    }
}

TEST_CASE("Charts - the relation is exact, not only first order", "[adr0002][charts]")
{
    // Exp(xi_R) X = X Exp(xi_L) gives xi_R = Ad_X xi_L with no remainder, so even a
    // large perturbation maps exactly (until the logarithm's branch).
    const State x = makeState(0.4, -0.2, 0.1);
    VecX xiL = VecX::Zero(cfg().dimension());
    xiL << 0.3, -0.2, 0.25, 4.0, -3.0, 2.0, 80.0, -60.0, 40.0, 0, 0, 0, 0, 0, 0, 0;
    const VecX xiR = leftToRight(x, xiL);
    REQUIRE((xiR - adjointOnError(x) * xiL).norm() < 1e-8 * (1.0 + xiR.norm()));
}

TEST_CASE("Charts - covariance moves between charts as J P J^T", "[adr0002][charts][covariance]")
{
    const State x = makeState(0.4, -0.2, 0.1);
    const int n = cfg().dimension();
    const MatX P_L = physicalP(n);
    const MatX Ad = adjointOnError(x);

    // Reference: push sigma points through the actual nonlinear chart map.
    const MatX P_R_sampled = sampledCovariance([&](const VecX& e) { return leftToRight(x, e); }, P_L, 1e-3);
    const MatX P_R = Ad * P_L * Ad.transpose();
    INFO("|sampled - Ad P Ad^T| / |P| = " << (P_R_sampled - P_R).norm() / P_R.norm());
    REQUIRE((P_R_sampled - P_R).norm() < 1e-4 * P_R.norm());

    // Round trip back to the left chart.
    const MatX P_L_back = Ad.inverse() * P_R * Ad.inverse().transpose();
    REQUIRE((P_L_back - P_L).norm() < 1e-9 * P_L.norm());

    // The result is a covariance: symmetric, positive definite.
    REQUIRE((P_R - P_R.transpose()).norm() < 1e-9 * P_R.norm());
    REQUIRE(Eigen::SelfAdjointEigenSolver<MatX>(0.5 * (P_R + P_R.transpose())).eigenvalues().minCoeff() > 0.0);

    // Negative controls: the wrong transform (transpose, or its inverse) is not the chart change.
    REQUIRE((Ad.transpose() * P_L * Ad - P_R).norm() > 1e-2 * P_R.norm());
    REQUIRE((Ad.inverse() * P_L * Ad.inverse().transpose() - P_R).norm() > 1e-2 * P_R.norm());
}

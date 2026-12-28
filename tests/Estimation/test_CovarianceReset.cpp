// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// The covariance reset (CovarianceReset::Full, ADR-0009).
//
//   1. The Jacobian against a finite difference of the filter's own retract and
//      error maps, for small and large corrections, with a wrong-side control.
//   2. The property the reset exists for: with it, the right- and left-invariant
//      filters are one filter. Checked on the state and on the full covariance
//      mapped through Ad, from a start 45 degrees off in heading; without the
//      reset the same comparison must fail.
//   3. The contract: off by default, no change to existing hashes, a rejected
//      update still changes nothing, both covariance forms agree.
//   4. float32 far from the origin: the left-invariant filter with reset keeps
//      the covariance of the double one.
// ------------------------------------------------------------------------------

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <string>

#include <Aetherion/Estimation/EKF.h>

#include "SyntheticTruth.h"

using namespace Aetherion::Estimation;
namespace SO3 = Aetherion::Math::Lie::SO3;

namespace {
    using Vec3 = Eigen::Vector3d;
    using VecX = Eigen::VectorXd;
    using MatX = Eigen::MatrixXd;
    using State = EstimationState<double>;
    using Truth = Aetherion::Estimation::Testing::SyntheticTruth;
    using PortableGaussian = Aetherion::Estimation::Testing::PortableGaussian;

    constexpr double kDeg = std::numbers::pi / 180.0;
    constexpr auto RI = ErrorConvention::RightInvariant;
    constexpr auto LI = ErrorConvention::LeftInvariant;
    constexpr auto SqrtForm = CovarianceForm::SquareRoot;
    constexpr auto JosephForm = CovarianceForm::Joseph;
    constexpr auto Full = CovarianceReset::Full;
    constexpr auto None = CovarianceReset::None;
    const Configuration& cfg = kNavBaroGnss16;

    template <class S>
    EstimationState<S> cast(const State& x)
    {
        EstimationState<S> y;
        y.X.R = x.X.R.cast<S>();
        y.X.v = x.X.v.cast<S>();
        y.X.p = x.X.p.cast<S>();
        y.gyroBias = x.gyroBias.cast<S>();
        y.accelBias = x.accelBias.cast<S>();
        y.baroBias = static_cast<S>(x.baroBias);
        return y;
    }

    struct Result
    {
        State x;
        MatX P;
        MatX physicalP; ///< world-frame attitude error, dv, dp, biases
        bool finite = true;
    };

    /// P in physical coordinates: the inverse of covarianceFromPhysical() (test_ChartTransform.cpp pins the chart maps).
    MatX toPhysical(ErrorConvention c, const State& x, const MatX& P)
    {
        MatX J = MatX::Identity(P.rows(), P.cols());
        if (c == RI)
        {
            J.block<3, 3>(3, 0) = -Aetherion::Spatial::skew<double>(x.X.v);
            J.block<3, 3>(6, 0) = -Aetherion::Spatial::skew<double>(x.X.p);
        } else
            for (int b = 0; b < 9; b += 3)
                J.block<3, 3>(b, b) = x.X.R;
        return J * P * J.transpose();
    }

    /// The banking circle of SyntheticTruth, flown at `offset` from the LCI origin. Samples are drawn in double, so
    /// every instantiation sees the same data; the covariance is in S, the scenario identical.
    template <class S, ErrorConvention C, CovarianceForm F, CovarianceReset Reset>
    Result fly(double yawError_deg, double T, const Vec3& offset = Vec3::Zero())
    {
        using MatS = Eigen::Matrix<S, Eigen::Dynamic, Eigen::Dynamic>;
        using Mat3S = Eigen::Matrix<S, 3, 3>;
        const LCIFrame<double> frameD = LCIFrame<double>::FromGeodetic(36.0192 * kDeg, -75.6744 * kDeg, 3.0, 0.3);
        LCIFrame<S> frame;
        frame.r_W0 = frameD.r_W0.cast<S>();
        frame.R_WL = frameD.R_WL.cast<S>();
        frame.era0_rad = static_cast<S>(frameD.era0_rad);
        const MeasurementModels<double> meas(frameD);
        const Truth truth;
        const auto at = [&](double t) {
            State x = truth.at(t);
            x.X.p += offset;
            return x;
        };

        InvariantEKF<S, C, F, Reset> ekf(cfg, frame, ProcessNoise<S>{ S(5e-5), S(7e-4), S(2e-6), S(2e-5), S(0.05) });
        State x0 = at(0.0);
        x0.X.R = SO3::Exp_R(Vec3(1.0 * kDeg, -0.5 * kDeg, yawError_deg * kDeg)) * x0.X.R;
        x0.X.v += Vec3(1.0, -1.0, 0.5);
        x0.X.p += Vec3(10.0, -8.0, 5.0);
        VecX sd(cfg.dimension());
        sd << 1.0 * kDeg, 1.0 * kDeg, std::max(2.0, std::abs(yawError_deg)) * kDeg, 1.0, 1.0, 1.0, 10.0, 10.0, 10.0,
            2e-3, 2e-3, 2e-3, 0.05, 0.05, 0.05, 10.0;
        const EstimationState<S> xs = cast<S>(x0);
        ekf.initialise(xs, ekf.covarianceFromPhysical(xs, MatS(MatX(sd.cwiseProduct(sd).asDiagonal()).cast<S>())));

        PortableGaussian N01(11);
        const double dt = 0.01;
        const Mat3S SigmaPos = Eigen::Matrix3d(Vec3(2.25, 2.25, 9.0).asDiagonal()).cast<S>();
        const Mat3S SigmaVel = Eigen::Matrix3d(Eigen::Matrix3d::Identity() * 0.01).cast<S>();
        Result out;
        for (int k = 0; k < static_cast<int>(std::lround(T / dt)); ++k)
        {
            const State mid = at((k + 0.5) * dt);
            const Vec3 g = truth.bodyRate((k + 0.5) * dt) + N01.vector(5e-4, 5e-4, 5e-4);
            const Vec3 a = mid.X.R.transpose() * (truth.accelerationLCI((k + 0.5) * dt) - frameD.gravity(mid.X.p)) +
                           N01.vector(7e-3, 7e-3, 7e-3);
            ekf.predict({ g.cast<S>(), a.cast<S>() }, static_cast<S>(dt));
            const State xt = at((k + 1) * dt);
            if ((k + 1) % 10 == 0)
            {
                const Vec3 yp = xt.X.p + N01.vector(1.5, 1.5, 3.0);
                const Vec3 yv = xt.X.v + N01.vector(0.1, 0.1, 0.1);
                ekf.updateGnssPosition(yp.cast<S>(), SigmaPos);
                ekf.updateGnssVelocity(yv.cast<S>(), SigmaVel);
            }
            if ((k + 1) % 4 == 0)
                ekf.updateBarometer(static_cast<S>(meas.ellipsoidalHeight(xt.X.p) + N01()), S(1));
        }
        out.x.X.R = ekf.state().X.R.template cast<double>();
        out.x.X.v = ekf.state().X.v.template cast<double>();
        out.x.X.p = ekf.state().X.p.template cast<double>();
        out.P = ekf.covariance().template cast<double>();
        out.finite = out.P.allFinite() && out.x.X.p.allFinite();
        out.physicalP = toPhysical(C, out.x, out.P);
        return out;
    }

    /// Largest entry of |A - B| relative to sqrt(B_ii B_jj).
    double scaledDifference(const MatX& A, const MatX& B)
    {
        double worst = 0.0;
        for (int i = 0; i < A.rows(); ++i)
            for (int j = 0; j < A.cols(); ++j)
                worst = std::max(worst, std::abs(A(i, j) - B(i, j)) / std::sqrt(B(i, i) * B(j, j)));
        return worst;
    }

    /// Attitude, velocity and position difference in units of b's own sigmas.
    double sigmaDistance(const Result& a, const Result& b)
    {
        Eigen::Matrix<double, 9, 1> d;
        d << SO3::Log_R(Eigen::Matrix3d(a.x.X.R * b.x.X.R.transpose())), a.x.X.v - b.x.X.v, a.x.X.p - b.x.X.p;
        return d.cwiseAbs().cwiseQuotient(b.physicalP.diagonal().head<9>().cwiseSqrt()).maxCoeff();
    }

    /// Finite difference, at e = 0, of the error about the corrected estimate when the truth is xhat [+] (delta + e).
    template <ErrorConvention C>
    MatX numericReset(const State& xhat, const VecX& delta)
    {
        const State corrected = xhat.template retract<C>(cfg, delta);
        const int n = cfg.dimension();
        MatX J(n, n);
        for (int j = 0; j < n; ++j)
        {
            const double h = 1e-5;
            VecX e = VecX::Zero(n);
            e[j] = h;
            J.col(j) = (corrected.template error<C>(cfg, xhat.template retract<C>(cfg, VecX(delta + e))) -
                           corrected.template error<C>(cfg, xhat.template retract<C>(cfg, VecX(delta - e)))) /
                       (2.0 * h);
        }
        return J;
    }

    template <ErrorConvention C>
    void checkJacobian(double angle)
    {
        const State xhat = Truth{}.at(7.0);
        VecX delta(cfg.dimension());
        delta << 0.6 * angle, -0.48 * angle, 0.64 * angle, 2.0, -1.0, 0.5, 8.0, -6.0, 4.0, 1e-3, -2e-3, 1e-3, 0.02, 0.01, -0.03, 1.5;
        const MatX J = covarianceResetJacobian<C, double>(cfg, delta);
        const MatX numeric = numericReset<C>(xhat, delta);
        INFO(toString(C) << ", correction angle " << angle << " rad, max |J - numeric| " << (J - numeric).cwiseAbs().maxCoeff());
        // The error map subtracts positions of a few km: about 1e-13 * 3e3 / 1e-5 of rounding in the difference quotient.
        CHECK((J - numeric).cwiseAbs().maxCoeff() < 1e-6);
        // Negative control: the other convention's Jacobian (the wrong side) is not close.
        constexpr ErrorConvention other = (C == RI) ? LI : RI;
        CHECK((covarianceResetJacobian<other, double>(cfg, delta) - numeric).cwiseAbs().maxCoeff() > 0.1);
        // Biases are additive.
        CHECK((J.bottomRightCorner(7, 7) - MatX::Identity(7, 7)).norm() == 0.0);
        CHECK(J.topRightCorner(9, 7).norm() == 0.0);
        CHECK(J.bottomLeftCorner(7, 9).norm() == 0.0);
    }
} // namespace

TEST_CASE("Covariance reset: the Jacobian is the derivative of the filter's own error map", "[estimation][ekf][reset]")
{
    for (const double angle : { 1e-3, 0.05, 0.2, 0.8, 2.0 })
    {
        checkJacobian<RI>(angle);
        checkJacobian<LI>(angle);
    }
    const VecX zero = VecX::Zero(cfg.dimension());
    CHECK((covarianceResetJacobian<RI, double>(cfg, zero) - MatX::Identity(16, 16)).norm() == 0.0);
    CHECK((covarianceResetJacobian<LI, double>(cfg, zero) - MatX::Identity(16, 16)).norm() == 0.0);
}

TEST_CASE("Covariance reset: with it the two conventions are one filter", "[estimation][ekf][reset]")
{
    const Result ri = fly<double, RI, SqrtForm, Full>(45.0, 60.0);
    const Result li = fly<double, LI, SqrtForm, Full>(45.0, 60.0);
    INFO("with reset: state " << sigmaDistance(ri, li) << " sigma, covariance " << scaledDifference(ri.physicalP, li.physicalP));
    // What is left is the discretisation of the two transition matrices, third order in the step.
    CHECK(sigmaDistance(ri, li) < 1e-2);
    CHECK(scaledDifference(ri.physicalP, li.physicalP) < 1e-3);

    // Control: without the reset the same two filters differ by orders of magnitude more.
    const Result ri0 = fly<double, RI, SqrtForm, None>(45.0, 60.0);
    const Result li0 = fly<double, LI, SqrtForm, None>(45.0, 60.0);
    INFO("without: state " << sigmaDistance(ri0, li0) << " sigma, covariance " << scaledDifference(ri0.physicalP, li0.physicalP));
    CHECK(sigmaDistance(ri0, li0) > 0.1);
    CHECK(scaledDifference(ri0.physicalP, li0.physicalP) > 0.01);
}

TEST_CASE("Covariance reset: the square-root and Joseph forms agree", "[estimation][ekf][reset][covariance]")
{
    const Result s = fly<double, LI, SqrtForm, Full>(20.0, 15.0);
    const Result j = fly<double, LI, JosephForm, Full>(20.0, 15.0);
    INFO("covariance " << scaledDifference(j.P, s.P) << ", state " << sigmaDistance(j, s) << " sigma");
    CHECK(scaledDifference(j.P, s.P) < 1e-8);
    CHECK(sigmaDistance(j, s) < 1e-8);
    CHECK((s.P - s.P.transpose()).norm() < 1e-12 * s.P.norm());
    CHECK((j.P - j.P.transpose()).norm() < 1e-12 * j.P.norm());
    CHECK(s.P.ldlt().isPositive());
}

TEST_CASE("Covariance reset: on by default, and the hashes without it do not change", "[estimation][ekf][reset][configuration]")
{
    static_assert(kErrorConvention == LI);
    static_assert(kCovarianceReset == Full);
    static_assert(InvariantEKF<double, LI>::kReset == Full);
    static_assert(InvariantEKF<double, RI, SqrtForm, None>::kReset == None);
    for (const ErrorConvention c : { RI, LI })
        for (const CovarianceForm f : { SqrtForm, JosephForm })
        {
            CHECK(cfg.descriptor(c, f, None).find("reset=") == std::string::npos);
            CHECK(cfg.hash(c, f, Full) == cfg.hash(c, f));
            CHECK(cfg.descriptor(c, f, Full).find("reset=full\n") != std::string::npos);
            CHECK(cfg.hash(c, f, Full) != cfg.hash(c, f, None));
        }
    CHECK(toString(None) == "none");
    CHECK(toString(Full) == "full");
    CHECK(toString(static_cast<CovarianceReset>(42)) == "?");
}

TEST_CASE("Covariance reset: a rejected update still changes nothing", "[estimation][ekf][reset]")
{
    const LCIFrame<double> frame = LCIFrame<double>::FromGeodetic(0.6, -1.3, 3.0, 0.3);
    InvariantEKF<double, LI, SqrtForm, Full> ekf(cfg, frame, {});
    ekf.initialise(Truth{}.at(0.0), MatX::Identity(16, 16));
    const MatX before = ekf.covariance();
    Vec3 y = Truth{}.at(0.0).X.p;
    y[1] = std::numeric_limits<double>::quiet_NaN();
    CHECK(ekf.updateGnssPosition(y, Eigen::Matrix3d::Identity()).rejected);
    CHECK((ekf.covariance() - before).norm() == 0.0);
    CHECK((ekf.state().X.p - Truth{}.at(0.0).X.p).norm() == 0.0);
}

TEST_CASE("Covariance reset: float32 left-invariant keeps the double covariance 100 km from the origin",
    "[estimation][ekf][reset][float32]")
{
    const Vec3 far(1.0e5, 0.0, 0.0);
    const Result d = fly<double, LI, SqrtForm, Full>(5.0, 60.0, far);
    const Result f = fly<float, LI, SqrtForm, Full>(5.0, 60.0, far);
    REQUIRE(f.finite);
    const double ratio = std::sqrt(f.physicalP(2, 2) / d.physicalP(2, 2));
    INFO("yaw sigma, float32 / double " << ratio);
    CHECK(std::abs(ratio - 1.0) < 0.02);

    // The right-invariant one is reported, not asserted: how much it loses depends on the platform's rounding.
    const Result r = fly<float, RI, SqrtForm, Full>(5.0, 60.0, far);
    WARN("float32 yaw sigma relative to double at 100 km: left-invariant " << ratio << ", right-invariant "
                                                                           << (r.finite ? std::sqrt(std::max(r.physicalP(2, 2), 0.0) / d.physicalP(2, 2)) : -1.0));
}

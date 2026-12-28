// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// The square-root covariance form (CovarianceForm::SquareRoot) against the
// Joseph form, in double and in both error conventions: same measurements,
// same initial covariance, so the two must agree to rounding (see agree() for
// what rounding means for the ill-conditioned right-invariant covariance). The float32
// advantage of the square-root form is a property of the NumPy study in
// doc/sensor_fusion.rst, not asserted here.
// ------------------------------------------------------------------------------

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

#include <Aetherion/Estimation/EKF.h>

#include "SyntheticTruth.h"

using namespace Aetherion::Estimation;
namespace SO3 = Aetherion::Math::Lie::SO3;

namespace {
    constexpr double kDeg = std::numbers::pi / 180.0;
    const Configuration& cfg = kNavBaroGnss16;
    using Truth = Aetherion::Estimation::Testing::SyntheticTruth;
    using PortableGaussian = Aetherion::Estimation::Testing::PortableGaussian;

    struct Result
    {
        EstimationState<double> x;
        Eigen::MatrixXd P;
        double nisSum = 0.0;
        bool finite = true;
        bool positiveDefinite = true;
        double nees = 0.0;                                  ///< mean over the second half, against the true state and biases
        double posErr = 0.0, velErr = 0.0, attErrDeg = 0.0; ///< final error against the truth
    };

    template <class S>
    EstimationState<S> cast(const EstimationState<double>& x)
    {
        EstimationState<S> y;
        y.X.R = x.X.R.template cast<S>();
        y.X.v = x.X.v.template cast<S>();
        y.X.p = x.X.p.template cast<S>();
        y.gyroBias = x.gyroBias.template cast<S>();
        y.accelBias = x.accelBias.template cast<S>();
        y.baroBias = static_cast<S>(x.baroBias);
        return y;
    }

    // Same scenario in scalar S: the truth, the noise draws and the initial error are generated in
    // double and rounded to S, so the runs differ only by the filter's arithmetic.
    template <class S, ErrorConvention C, CovarianceForm F>
    Result run()
    {
        using MatS = Eigen::Matrix<S, Eigen::Dynamic, Eigen::Dynamic>;
        const LCIFrame<double> frameD = LCIFrame<double>::FromGeodetic(36.0192 * kDeg, -75.6744 * kDeg, 3.0, 0.3);
        LCIFrame<S> frame;
        frame.r_W0 = frameD.r_W0.template cast<S>();
        frame.R_WL = frameD.R_WL.template cast<S>();
        frame.era0_rad = static_cast<S>(frameD.era0_rad);
        const MeasurementModels<S> meas(frame);
        const ProcessNoise<S> q{ S(5e-5), S(7e-4), S(2e-6), S(2e-5), S(0.05) };
        const Truth truth;
        // Without the covariance reset and with GNSS updates linearised once: the bounds below were set for that filter. test_CovarianceReset.cpp compares the
        // forms with it.
        InvariantEKF<S, C, F, CovarianceReset::None, GnssUpdate::SinglePass> ekf(cfg, frame, q);

        EstimationState<double> x0 = truth.at(0.0);
        x0.X.R = SO3::Exp_R(Eigen::Vector3d(1.0 * kDeg, -0.5 * kDeg, 5.0 * kDeg)) * x0.X.R;
        x0.X.v += Eigen::Vector3d(1.0, -1.0, 0.5);
        x0.X.p += Eigen::Vector3d(20.0, -15.0, 10.0);
        Eigen::VectorXd sd(cfg.dimension());
        sd << 2.0 * kDeg, 2.0 * kDeg, 10.0 * kDeg, 2.0, 2.0, 2.0, 30.0, 30.0, 30.0, 0.005, 0.005, 0.005, 0.1, 0.1, 0.1, 20.0;
        const EstimationState<S> xs0 = cast<S>(x0);
        ekf.initialise(xs0, ekf.covarianceFromPhysical(xs0, MatS(sd.cwiseProduct(sd).asDiagonal().toDenseMatrix().template cast<S>())));

        PortableGaussian N01(7);
        const Eigen::Matrix<S, 3, 3> SigmaPos = Eigen::Vector3d(2.25, 2.25, 9.0).asDiagonal().toDenseMatrix().template cast<S>();
        const Eigen::Matrix<S, 3, 3> SigmaVel = (Eigen::Matrix3d::Identity() * 0.01).template cast<S>();
        Result out;
        const double dt = 0.01;
        const int n = 1500; // 15 s
        int neesCount = 0;
        for (int k = 0; k < n; ++k)
        {
            const ImuSample<double> ideal = truth.imu((k + 0.5) * dt, frameD);
            const Eigen::Vector3d g = ideal.gyro_rad_s + N01.vector(5e-4, 5e-4, 5e-4);
            const Eigen::Vector3d a = ideal.accel_m_s2 + N01.vector(7e-3, 7e-3, 7e-3);
            ekf.predict({ g.template cast<S>(), a.template cast<S>() }, static_cast<S>(dt));
            EstimationState<double> xt = truth.at((k + 1) * dt);
            if ((k + 1) % 20 == 0)
            {
                const Eigen::Vector3d yp = xt.X.p + N01.vector(1.5, 1.5, 3.0);
                const Eigen::Vector3d yv = xt.X.v + N01.vector(0.1, 0.1, 0.1);
                out.nisSum += static_cast<double>(ekf.updateGnssPosition(yp.template cast<S>(), SigmaPos).nis);
                out.nisSum += static_cast<double>(ekf.updateGnssVelocity(yv.template cast<S>(), SigmaVel).nis);
            }
            if ((k + 1) % 10 == 0)
            {
                const double yb = MeasurementModels<double>(frameD).ellipsoidalHeight(xt.X.p) + 12.0 + N01();
                out.nisSum += static_cast<double>(ekf.updateBarometer(static_cast<S>(yb), S(1)).nis);
            }
            if (k + 1 > n / 2 && (k + 1) % 20 == 0)
            {
                xt.gyroBias = Eigen::Vector3d::Zero(); // the scenario's truth has no bias: the filter starts at zero too
                xt.accelBias = Eigen::Vector3d::Zero();
                xt.baroBias = 12.0;
                out.nees += static_cast<double>(ekf.nees(cast<S>(xt)));
                ++neesCount;
            }
            if (!ekf.state().X.p.allFinite() || !ekf.covariance().allFinite())
                out.finite = false;
        }
        out.nees /= std::max(neesCount, 1);
        out.x.X.R = ekf.state().X.R.template cast<double>();
        out.x.X.v = ekf.state().X.v.template cast<double>();
        out.x.X.p = ekf.state().X.p.template cast<double>();
        out.P = ekf.covariance().template cast<double>();
        out.positiveDefinite = out.finite && out.P.ldlt().isPositive();
        const EstimationState<double> xe = truth.at(n * dt);
        out.posErr = (out.x.X.p - xe.X.p).norm();
        out.velErr = (out.x.X.v - xe.X.v).norm();
        out.attErrDeg = SO3::Log_R(Eigen::Matrix3d(xe.X.R * out.x.X.R.transpose())).norm() / kDeg;
        return out;
    }

    template <ErrorConvention C>
    void agree()
    {
        const Result j = run<double, C, CovarianceForm::Joseph>();
        const Result r = run<double, C, CovarianceForm::SquareRoot>();
        INFO(toString(C));
        // Right-invariant P has a condition number near 1e13 here (world-frame
        // coordinates coupled through [p]x, [v]x). Twice the square-root form was the
        // wrong one, both times through psdFactor() and both times settled by a
        // __float128 Joseph recursion (doc/sensor_fusion.rst): first it factorised Qd
        // without equilibration (forms 1e-3 apart), then Eigen::LDLT took a rounding
        // pivot on the rank-deficient Qd (7e-5 apart here, platform-dependent). With
        // the rank-revealing pivoted Cholesky the square-root form is 3e-13 from the
        // quad recursion and Joseph 6e-11, so both conventions share one set of limits,
        // about 100 times the observed differences.
        const double tolX = 1e-8, tolR = 1e-9, tolNis = 1e-9, tolP = 1e-8;
        CHECK((j.x.X.p - r.x.X.p).norm() < tolX);
        CHECK((j.x.X.v - r.x.X.v).norm() < tolX);
        CHECK((j.x.X.R - r.x.X.R).norm() < tolR);
        CHECK(std::abs(j.nisSum - r.nisSum) < tolNis * j.nisSum);
        const double scale = j.P.cwiseAbs().maxCoeff();
        // P is compared entry by entry relative to sqrt(P_ii P_jj)
        double worst = 0.0;
        for (int a = 0; a < j.P.rows(); ++a)
            for (int b = 0; b < j.P.cols(); ++b)
                worst = std::max(worst, std::abs(j.P(a, b) - r.P(a, b)) / std::sqrt(j.P(a, a) * j.P(b, b)));
        CHECK(worst < tolP);
        CHECK(scale > 0.0);
        CHECK(r.P.isApprox(r.P.transpose(), 1e-12));
        CHECK(r.P.ldlt().isPositive());
    }
} // namespace

TEST_CASE("Square-root covariance agrees with the Joseph form (right-invariant)", "[estimation][ekf][covariance]")
{
    agree<ErrorConvention::RightInvariant>();
}

TEST_CASE("Square-root covariance agrees with the Joseph form (left-invariant)", "[estimation][ekf][covariance]")
{
    agree<ErrorConvention::LeftInvariant>();
}

// float32 (doc/sensor_fusion.rst, follow-up study): the right-invariant filter in single precision needs the
// square-root form. Checked here: it stays finite and positive definite, and its state follows the double run.
// The Joseph form's failure in float32 is reported, not asserted (it depends on the platform's rounding).
TEST_CASE("float32 right-invariant filter with square-root covariance follows the double one", "[estimation][ekf][covariance][float32]")
{
    const Result d = run<double, ErrorConvention::RightInvariant, CovarianceForm::SquareRoot>();
    const Result f = run<float, ErrorConvention::RightInvariant, CovarianceForm::SquareRoot>();
    REQUIRE(f.finite);
    CHECK(f.positiveDefinite);
    // Final error against the truth, not against the double run: the weakly observable yaw (no magnetometer)
    // makes two runs of one filter differ by a degree or so after 15 s, whatever the arithmetic.
    CHECK(f.posErr < 2.0);
    CHECK(f.velErr < 0.3);
    CHECK(f.attErrDeg < 6.0);
    INFO("NEES float " << f.nees << " double " << d.nees);
    CHECK(f.nees < 3.0 * d.nees + 5.0);

    const Result j = run<float, ErrorConvention::RightInvariant, CovarianceForm::Joseph>();
    WARN("float32 Joseph, right-invariant: finite " << j.finite << ", positive definite " << j.positiveDefinite << ", NEES "
                                                    << j.nees << " (square-root " << f.nees << ")");
}

TEST_CASE("float32 left-invariant filter agrees in both covariance forms", "[estimation][ekf][covariance][float32]")
{
    const Result j = run<float, ErrorConvention::LeftInvariant, CovarianceForm::Joseph>();
    const Result r = run<float, ErrorConvention::LeftInvariant, CovarianceForm::SquareRoot>();
    REQUIRE(j.finite);
    REQUIRE(r.finite);
    for (const Result* x : { &j, &r })
    {
        CHECK(x->positiveDefinite);
        CHECK(x->posErr < 3.0);
        CHECK(x->velErr < 0.3);
        CHECK(x->attErrDeg < 3.0);
    }
}

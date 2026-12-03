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

#include <cmath>
#include <numbers>

#include <Aetherion/Estimation/EKF.h>

#include "SyntheticTruth.h"

using namespace Aetherion::Estimation;
namespace SO3 = Aetherion::ODE::RKMK::Lie::SO3;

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
    };

    template <ErrorConvention C, CovarianceForm F>
    Result run()
    {
        const LciFrame<double> frame = LciFrame<double>::FromGeodetic(36.0192 * kDeg, -75.6744 * kDeg, 3.0, 0.3);
        const MeasurementModels<double> meas(frame);
        const ProcessNoise<double> q{ 5e-5, 7e-4, 2e-6, 2e-5, 0.05 };
        const Truth truth;
        InvariantEKF<double, C, F> ekf(cfg, frame, q);

        EstimationState<double> x0 = truth.at(0.0);
        x0.X.R = SO3::Exp_R(Eigen::Vector3d(1.0 * kDeg, -0.5 * kDeg, 5.0 * kDeg)) * x0.X.R;
        x0.X.v += Eigen::Vector3d(1.0, -1.0, 0.5);
        x0.X.p += Eigen::Vector3d(20.0, -15.0, 10.0);
        Eigen::VectorXd s(cfg.dimension());
        s << 2.0 * kDeg, 2.0 * kDeg, 10.0 * kDeg, 2.0, 2.0, 2.0, 30.0, 30.0, 30.0, 0.005, 0.005, 0.005, 0.1, 0.1, 0.1, 20.0;
        ekf.initialise(x0, ekf.covarianceFromPhysical(x0, s.cwiseProduct(s).asDiagonal()));

        PortableGaussian N01(7);
        const Eigen::Matrix3d SigmaPos = Eigen::Vector3d(2.25, 2.25, 9.0).asDiagonal();
        const Eigen::Matrix3d SigmaVel = Eigen::Matrix3d::Identity() * 0.01;
        Result out;
        const double dt = 0.01;
        for (int k = 0; k < 1500; ++k) // 15 s
        {
            const ImuSample<double> ideal = truth.imu((k + 0.5) * dt, frame);
            ekf.predict({ ideal.gyro_rad_s + N01.vector(5e-4, 5e-4, 5e-4), ideal.accel_m_s2 + N01.vector(7e-3, 7e-3, 7e-3) }, dt);
            const EstimationState<double> xt = truth.at((k + 1) * dt);
            if ((k + 1) % 20 == 0)
            {
                out.nisSum += ekf.updateGnssPosition(xt.X.p + N01.vector(1.5, 1.5, 3.0), SigmaPos).nis;
                out.nisSum += ekf.updateGnssVelocity(xt.X.v + N01.vector(0.1, 0.1, 0.1), SigmaVel).nis;
            }
            if ((k + 1) % 10 == 0)
                out.nisSum += ekf.updateBarometer(meas.ellipsoidalHeight(xt.X.p) + 12.0 + N01(), 1.0).nis;
        }
        out.x = ekf.state();
        out.P = ekf.covariance();
        return out;
    }

    template <ErrorConvention C>
    void agree()
    {
        const Result j = run<C, CovarianceForm::Joseph>();
        const Result r = run<C, CovarianceForm::SquareRoot>();
        INFO(toString(C));
        // Right-invariant P has a condition number near 1e13 here (world-frame
        // coordinates coupled through [p]x, [v]x), so in double the Joseph form
        // itself carries rounding at the 1e-3 level in the weakest directions
        // (smallest eigenvalue 3 % apart); the square-root form is the accurate
        // one. Left-invariant P is well conditioned and the two agree tightly.
        const bool ri = C == ErrorConvention::RightInvariant;
        const double tolX = ri ? 1e-4 : 1e-8, tolR = ri ? 1e-4 : 1e-9, tolNis = ri ? 1e-4 : 1e-6, tolP = ri ? 1e-2 : 1e-8;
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

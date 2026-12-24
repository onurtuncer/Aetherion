// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// The magnetometer bias block and measurement (kNavBaroGnssMag19): layout and
// hash, the Jacobian against central differences in both conventions, and what
// the update is for -- heading without acceleration, and the bias once the
// vehicle turns.
// ------------------------------------------------------------------------------

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>
#include <type_traits>

#include <Eigen/Dense>

#include <Aetherion/Estimation/EKF.h>
#include <Aetherion/Math/Lie/SO3.h>

#include "SyntheticTruth.h"

using namespace Aetherion::Estimation;
namespace SO3 = Aetherion::Math::Lie::SO3;
using Vec3 = Eigen::Vector3d;
using VecX = Eigen::VectorXd;
using MatX = Eigen::MatrixXd;

namespace {
    constexpr double kDeg = std::numbers::pi / 180.0;
    const Configuration& kCfg = kNavBaroGnssMag19;
    const Vec3 kField(26.0, 2.5, 38.0); // [uT], NED at the origin: the size and dip of a mid-latitude field

    LciFrame<double> testFrame() { return LciFrame<double>::FromGeodetic(41.1 * kDeg, 29.0 * kDeg, 120.0, 0.0); }

    template <ErrorConvention C>
    using Tag = std::integral_constant<ErrorConvention, C>;

    /// The heading error [rad] of the estimate and the bias error [uT] after `duration` of flight at constant
    /// velocity, turning in place at `rate` (body), with exact IMU, GNSS and a biased magnetometer.
    template <ErrorConvention C>
    std::pair<double, double> fly(const Vec3& rate, double duration, bool useMag, double* sigmaYaw = nullptr)
    {
        const LciFrame<double> frame = testFrame();
        InvariantEKF<double, C> ekf(kCfg, frame, { 2e-4, 5e-3, 2e-6, 2e-5, 0.05, 1e-3 });
        EstimationState<double> truth;
        truth.X.v = Vec3(100.0, 0.0, 0.0);
        truth.magBias = Vec3(1.0, -0.8, 0.6);

        EstimationState<double> x0 = truth;
        x0.magBias.setZero();
        x0.X.R = SO3::Exp_R(Vec3(0.0, 0.0, 10.0 * kDeg)) * truth.X.R;
        VecX sigma = VecX::Zero(kCfg.dimension());
        sigma.segment<3>(0) = Vec3(1.0, 1.0, 10.0) * kDeg;
        sigma.segment<3>(3).setConstant(0.5);
        sigma.segment<3>(6).setConstant(5.0);
        sigma.segment<3>(kCfg.offset(BlockId::GyroBias)).setConstant(1e-4);
        sigma.segment<3>(kCfg.offset(BlockId::AccelBias)).setConstant(1e-3);
        sigma[kCfg.offset(BlockId::BaroBias)] = 5.0;
        sigma.segment<3>(kCfg.offset(BlockId::MagBias)).setConstant(1.0);
        ekf.initialise(x0, ekf.covarianceFromPhysical(x0, sigma.cwiseAbs2().asDiagonal()));

        const double dt = 0.01;
        const int steps = static_cast<int>(std::lround(duration / dt));
        for (int k = 0; k < steps; ++k) {
            // Specific force that holds the velocity: minus gravity, in body axes at mid-step.
            const Eigen::Matrix3d Rmid = truth.X.R * SO3::Exp_R(Vec3(rate * 0.5 * dt));
            const ImuSample<double> u{ rate, -(Rmid.transpose() * frame.gravity(truth.X.p)) };
            truth = ekf.processModel().propagate(truth, u, dt);
            ekf.predict(u, dt);
            if (k % 10 == 9) {
                REQUIRE(ekf.updateGnssPosition(truth.X.p, Eigen::Matrix3d::Identity()).applied);
                REQUIRE(ekf.updateGnssVelocity(truth.X.v, 0.01 * Eigen::Matrix3d::Identity()).applied);
            }
            if (useMag && k % 2 == 1) {
                const Vec3 y = MeasurementModels<double>::predictMagnetometer(truth, kField);
                const auto r = ekf.updateMagnetometer(y, kField, 0.4);
                REQUIRE(r.applied);
                REQUIRE(r.dim == 3);
            }
        }
        const VecX e = ekf.state().template error<C>(kCfg, truth);
        if (sigmaYaw != nullptr) *sigmaYaw = std::sqrt(ekf.covariance()(2, 2));
        // World-frame attitude error: the right-invariant phi; R maps the left-invariant one to it.
        const Vec3 phi = C == ErrorConvention::RightInvariant ? Vec3(e.head<3>()) : Vec3(ekf.state().X.R * e.head<3>());
        return { std::abs(phi[2]), e.segment<3>(kCfg.offset(BlockId::MagBias)).norm() };
    }
} // namespace

TEST_CASE("Magnetometer: the block is appended and the first configuration is unchanged", "[estimation][mag]")
{
    REQUIRE(kCfg.valid());
    REQUIRE(kCfg.dimension() == 19);
    REQUIRE(kCfg.offset(BlockId::MagBias) == 16);
    REQUIRE(noiseDimension(kCfg) == 16);
    REQUIRE(noiseOffset(kCfg, BlockId::MagBias) == 13);
    for (const BlockId b : { BlockId::NavCore, BlockId::GyroBias, BlockId::AccelBias, BlockId::BaroBias })
        REQUIRE(kCfg.offset(b) == kNavBaroGnss16.offset(b));
    REQUIRE(kNavBaroGnss16.hash() == 0x9eb76d407a6991d9ULL);
    REQUIRE(kCfg.hash() == 0x2a3fc7a1274420d5ULL);
    REQUIRE(kCfg.descriptor().find("block=mag_bias,3,uT[3],body,random_walk\n") != std::string::npos);
    REQUIRE(kCfg.descriptor().find("meas=magnetometer,3,nav_core+mag_bias\n") != std::string::npos);
    // The measurement needs its block.
    REQUIRE_FALSE(Configuration({ BlockId::NavCore }, { MeasurementId::Magnetometer }).valid());
}

TEST_CASE("Magnetometer: H matches central differences in both conventions", "[estimation][mag]")
{
    const MeasurementModels<double> m(testFrame());
    EstimationState<double> x;
    x.X.R = SO3::Exp_R(Vec3(0.3, -0.2, 1.1));
    x.X.v = Vec3(120.0, 40.0, -5.0);
    x.X.p = Vec3(8000.0, -3000.0, -1500.0);
    x.magBias = Vec3(1.0, -2.0, 0.5);

    const auto check = [&](auto tag) {
        constexpr ErrorConvention C = decltype(tag)::value;
        const auto innovation = [&](const EstimationState<double>& truth) {
            VecX z;
            MatX H, R;
            m.magnetometer<C>(kCfg, x, MeasurementModels<double>::predictMagnetometer(truth, kField), kField, 0.4, z, H, R);
            return z;
        };
        VecX z;
        MatX H, R;
        m.magnetometer<C>(kCfg, x, MeasurementModels<double>::predictMagnetometer(x, kField), kField, 0.4, z, H, R);
        REQUIRE(z.norm() == 0.0);
        REQUIRE((R - 0.16 * MatX::Identity(3, 3)).norm() < 1e-15);
        const double eps = 1e-6;
        MatX Hfd(3, kCfg.dimension());
        for (int j = 0; j < kCfg.dimension(); ++j) {
            VecX d = VecX::Zero(kCfg.dimension());
            d[j] = eps;
            Hfd.col(j) = (innovation(x.retract<C>(kCfg, d)) - innovation(x.retract<C>(kCfg, -d))) / (2.0 * eps);
        }
        INFO(toString(C) << ": |H - H_fd| = " << (H - Hfd).norm());
        REQUIRE((H - Hfd).norm() < 1e-6);
        REQUIRE(H.leftCols<3>().norm() > 1.0);
    };
    check(Tag<ErrorConvention::RightInvariant>{});
    check(Tag<ErrorConvention::LeftInvariant>{});
}

TEST_CASE("Magnetometer: a configuration without it skips the update", "[estimation][mag]")
{
    InvariantEKF<double, ErrorConvention::RightInvariant> ekf(kNavBaroGnss16, testFrame(), {});
    ekf.initialise({}, MatX::Identity(16, 16));
    const auto r = ekf.updateMagnetometer(kField, kField, 0.4);
    REQUIRE_FALSE(r.applied);
    REQUIRE_FALSE(r.rejected);
    REQUIRE(ekf.covariance() == MatX::Identity(16, 16));
}

TEST_CASE("Magnetometer: heading in unaccelerated flight, and the bias in a turn", "[estimation][mag]")
{
    const auto run = [](auto tag) {
        constexpr ErrorConvention C = decltype(tag)::value;
        INFO(toString(C));

        // Straight and level: GNSS cannot see heading (specific force is vertical).
        const auto [yawNoMag, biasNoMag] = fly<C>(Vec3::Zero(), 20.0, false);
        CHECK(yawNoMag > 8.0 * kDeg);

        // With the magnetometer the heading error falls to what the bias allows, and the covariance says so: the
        // heading and the horizontal bias across the field cannot be told apart without a rotation.
        double sigma = 0.0;
        const auto [yawMag, biasMag] = fly<C>(Vec3::Zero(), 20.0, true, &sigma);
        CHECK(yawMag < 3.0 * kDeg);
        if constexpr (C == ErrorConvention::RightInvariant) {
            CHECK(sigma > 1.0 * kDeg);
            CHECK(yawMag < 3.0 * sigma);
        }

        // One full turn separates them.
        const auto [yawTurn, biasTurn] = fly<C>(Vec3(0.0, 0.0, 18.0 * kDeg), 20.0, true);
        CHECK(yawTurn < 0.3 * kDeg);
        CHECK(biasTurn < 0.5 * biasMag);
    };
    run(Tag<ErrorConvention::RightInvariant>{});
    run(Tag<ErrorConvention::LeftInvariant>{});
}

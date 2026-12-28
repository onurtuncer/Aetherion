// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// test_RelinearisedUpdate.cpp
//
// The relinearised GNSS update (GnssUpdate::Relinearised, ADR-0010).
//
//   1. It is the default, and SinglePass keeps the hash issued before.
//   2. After a fix that moves the position by hundreds of metres it comes
//      closer to the posterior mode than one linearisation does.
//   3. It gives the same filter in both conventions, with the reset.
//   4. A small correction gives what one linearisation gives.
//   5. The NIS is the one of the predicted innovation; a bad fix is refused.
// ------------------------------------------------------------------------------

#include <cmath>
#include <limits>
#include <numbers>

#include <Eigen/Dense>

#include <catch2/catch_test_macros.hpp>

#include <Aetherion/Estimation/EKF.h>

namespace {
    using namespace Aetherion::Estimation;
    namespace SO3 = Aetherion::Math::Lie::SO3;
    using Vec3 = Eigen::Vector3d;
    using VecX = Eigen::VectorXd;
    using MatX = Eigen::MatrixXd;
    using State = EstimationState<double>;

    constexpr auto RI = ErrorConvention::RightInvariant;
    constexpr auto LI = ErrorConvention::LeftInvariant;
    constexpr auto Once = GnssUpdate::SinglePass;
    constexpr auto Twice = GnssUpdate::Relinearised;
    constexpr double kDeg = std::numbers::pi / 180.0;
    const Configuration& cfg = kNavBaroGnss16;

    template <ErrorConvention C, GnssUpdate G>
    using Ekf = InvariantEKF<double, C, CovarianceForm::SquareRoot, CovarianceReset::Full, G>;

    LCIFrame<double> frame() { return LCIFrame<double>::FromGeodetic(36.0 * kDeg, -75.0 * kDeg, 3.0, 0.3); }

    State prior()
    {
        State x;
        x.X.R = SO3::Exp_R(Vec3(0.3, -0.2, 1.1));
        x.X.v = Vec3(1500.0, 300.0, -900.0);
        x.X.p = Vec3(90000.0, 20000.0, -80000.0);
        return x;
    }

    /// A covariance like the one after a long outage, `scale` times the size: attitude and position errors correlated
    /// through the velocity error they were integrated from.
    template <ErrorConvention C>
    MatX priorCovariance(const Ekf<C, Once>& ekf, const State& x, double scale)
    {
        MatX A = MatX::Identity(16, 16);
        const Vec3 pull(0.0, 0.0, 120.0); // velocity error per radian of attitude error
        const Eigen::Matrix3d G = Aetherion::Spatial::skew<double>(pull);
        A.block<3, 3>(3, 0) = -G;
        A.block<3, 3>(6, 0) = -60.0 * G;
        VecX sd(16);
        sd << Vec3::Constant(4.0 * kDeg), Vec3::Constant(0.5), Vec3::Constant(20.0), Vec3::Constant(1e-4), Vec3::Constant(1e-2), 5.0;
        const MatX F = scale * A * sd.asDiagonal();
        return ekf.covarianceFromPhysical(x, F * F.transpose());
    }

    /// Minus the log posterior of the correction d of x given a position fix, up to a constant.
    template <ErrorConvention C>
    double cost(const State& x, const MatX& P, const VecX& d, const Vec3& y, const Eigen::Matrix3d& R)
    {
        const Vec3 e = y - x.template retract<C>(cfg, d).X.p;
        return 0.5 * d.dot(P.ldlt().solve(d)) + 0.5 * e.dot(R.ldlt().solve(e));
    }

    const Eigen::Matrix3d kSigma = Eigen::Matrix3d(Vec3(2.25, 2.25, 9.0).asDiagonal());
} // namespace

TEST_CASE("Relinearised GNSS update: the default, and earlier hashes do not change", "[estimation][ekf][relinearised]")
{
    STATIC_REQUIRE(kGnssUpdate == Twice);
    STATIC_REQUIRE(InvariantEKF<double, LI>::kGnss == Twice);
    CHECK(cfg.descriptor().find("gnss_update=relinearised\n") != std::string::npos);
    CHECK(cfg.descriptor(LI, CovarianceForm::SquareRoot, CovarianceReset::Full, Once).find("gnss_update") == std::string::npos);
    CHECK(cfg.hash(LI, CovarianceForm::SquareRoot, CovarianceReset::Full, Once) == 0x60a772da6d2f6872ULL);
    CHECK(toString(static_cast<GnssUpdate>(42)) == "?");
}

TEST_CASE("Relinearised GNSS update: closer to the posterior mode after a large correction", "[estimation][ekf][relinearised]")
{
    const State x = prior();
    Ekf<LI, Once> once(cfg, frame(), ProcessNoise<double>{});
    Ekf<LI, Twice> twice(cfg, frame(), ProcessNoise<double>{});
    const MatX P = priorCovariance<LI>(once, x, 1.0);
    once.initialise(x, P);
    twice.initialise(x, P);
    const Vec3 y = x.X.p + Vec3(420.0, -380.0, 25.0);
    REQUIRE(once.updateGnssPosition(y, kSigma).applied);
    REQUIRE(twice.updateGnssPosition(y, kSigma).applied);

    // The fix has 1.5 m of horizontal sigma: one pass lands far outside it, two inside.
    const double missOnce = (once.state().X.p - y).norm(), missTwice = (twice.state().X.p - y).norm();
    INFO("distance from the fix: one pass " << missOnce << " m, two passes " << missTwice << " m");
    CHECK(missOnce > 10.0 * 1.5);
    CHECK(missTwice < 1.5);
    const double costOnce = cost<LI>(x, P, x.template error<LI>(cfg, once.state()), y, kSigma);
    const double costTwice = cost<LI>(x, P, x.template error<LI>(cfg, twice.state()), y, kSigma);
    INFO("cost: one pass " << costOnce << ", two passes " << costTwice);
    CHECK(costTwice < costOnce);
}

TEST_CASE("Relinearised GNSS update: both conventions give the same filter", "[estimation][ekf][relinearised]")
{
    const State x = prior();
    Ekf<RI, Twice> ri(cfg, frame(), ProcessNoise<double>{});
    Ekf<LI, Twice> li(cfg, frame(), ProcessNoise<double>{});
    ri.initialise(x, priorCovariance<RI>(Ekf<RI, Once>(cfg, frame(), ProcessNoise<double>{}), x, 1.0));
    li.initialise(x, priorCovariance<LI>(Ekf<LI, Once>(cfg, frame(), ProcessNoise<double>{}), x, 1.0));
    const Vec3 y = x.X.p + Vec3(420.0, -380.0, 25.0);
    const auto a = ri.updateGnssPosition(y, kSigma), b = li.updateGnssPosition(y, kSigma);
    REQUIRE(a.applied);
    REQUIRE(b.applied);
    CHECK(std::abs(a.nis - b.nis) < 1e-6 * b.nis);
    CHECK((ri.state().X.p - li.state().X.p).norm() < 1e-4);
    CHECK((ri.state().X.v - li.state().X.v).norm() < 1e-5);
    CHECK((ri.state().X.R - li.state().X.R).norm() < 1e-7);
}

TEST_CASE("Relinearised GNSS update: a small correction is that of one pass", "[estimation][ekf][relinearised]")
{
    const State x = prior();
    Ekf<LI, Once> once(cfg, frame(), ProcessNoise<double>{});
    Ekf<LI, Twice> twice(cfg, frame(), ProcessNoise<double>{});
    const MatX P = priorCovariance<LI>(once, x, 0.003);
    once.initialise(x, P);
    twice.initialise(x, P);
    const Vec3 y = x.X.p + Vec3(0.5, -0.4, 0.3), v = x.X.v + Vec3(0.02, -0.01, 0.03);
    REQUIRE(once.updateGnssPosition(y, kSigma).applied);
    REQUIRE(twice.updateGnssPosition(y, kSigma).applied);
    REQUIRE(once.updateGnssVelocity(v, 0.01 * Eigen::Matrix3d::Identity()).applied);
    REQUIRE(twice.updateGnssVelocity(v, 0.01 * Eigen::Matrix3d::Identity()).applied);
    CHECK((once.state().X.p - twice.state().X.p).norm() < 1e-4);
    CHECK((once.state().X.v - twice.state().X.v).norm() < 1e-6);
    CHECK((once.covariance() - twice.covariance()).norm() < 1e-4 * once.covariance().norm());
}

TEST_CASE("Relinearised GNSS update: the NIS is the predicted one, and a bad fix is refused", "[estimation][ekf][relinearised]")
{
    const State x = prior();
    Ekf<LI, Once> once(cfg, frame(), ProcessNoise<double>{});
    Ekf<LI, Twice> twice(cfg, frame(), ProcessNoise<double>{});
    const MatX P = priorCovariance<LI>(once, x, 1.0);
    once.initialise(x, P);
    twice.initialise(x, P);
    const Vec3 y = x.X.p + Vec3(420.0, -380.0, 25.0);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (const auto& bad : { twice.updateGnssPosition(Vec3(nan, 0.0, 0.0), kSigma), twice.updateGnssPosition(y, -kSigma),
             twice.updateGnssVelocity(y, nan * kSigma) })
    {
        CHECK(bad.rejected);
        CHECK_FALSE(bad.applied);
    }
    CHECK((twice.state().X.p - x.X.p).norm() == 0.0);

    const double nis = once.updateGnssPosition(y, kSigma).nis;
    CHECK(std::abs(twice.updateGnssPosition(y, kSigma).nis - nis) < 1e-7 * nis);
}

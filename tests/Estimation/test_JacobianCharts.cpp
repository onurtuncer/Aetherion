// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

// ADR-0002: the chart declarations of Estimation/Charts.h against the real
// measurement models. For every measurement and a general estimate the models'
// own (z, H, R) in one error convention must equal the declared conversion of the
// other convention's (z, H, R); the normalised innovation squared, which is
// chart independent, must agree; and the wrong maps must not.

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>

#include <Aetherion/Estimation/Charts.h>
#include <Aetherion/Estimation/MeasurementModels.h>

using namespace Aetherion::Estimation;
namespace SO3 = Aetherion::Math::Lie::SO3;

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using VecX = Eigen::VectorXd;
using MatX = Eigen::MatrixXd;

namespace {
    constexpr double kDeg = std::numbers::pi / 180.0;
    constexpr auto kRI = ErrorConvention::RightInvariant;
    constexpr auto kLI = ErrorConvention::LeftInvariant;
    const Configuration& cfg() { return kNavBaroGnss16; }

    EstimationState<double> testState(double yaw)
    {
        EstimationState<double> x;
        x.X.R = SO3::Exp_R(Vec3(0.3, -0.2, yaw));
        x.X.v = Vec3(120.0, 40.0, -5.0);
        x.X.p = Vec3(8000.0, -3000.0, -1500.0);
        x.gyroBias = Vec3(0.002, -0.001, 0.0015);
        x.accelBias = Vec3(0.05, -0.02, 0.03);
        x.baroBias = 12.0;
        return x;
    }

    struct Linearised
    {
        VecX z;
        MatX H, R;
    };

    template <ErrorConvention C>
    Linearised linearise(const MeasurementModels<double>& m, MeasurementId id, const EstimationState<double>& x)
    {
        Linearised out;
        const Mat3 Sigma = (Mat3() << 4.0, 0.5, 0.1, 0.5, 9.0, -0.3, 0.1, -0.3, 6.0).finished(); // LCI, SPD
        switch (id)
        {
            case MeasurementId::GnssPosition:
                m.template gnssPosition<C>(cfg(), x, x.X.p + Vec3(3.0, -2.0, 1.5), Sigma, out.z, out.H, out.R);
                break;
            case MeasurementId::GnssVelocity:
                m.template gnssVelocity<C>(cfg(), x, x.X.v + Vec3(0.4, 0.3, -0.2), Sigma, out.z, out.H, out.R);
                break;
            case MeasurementId::Barometer:
                m.template barometer<C>(cfg(), x, m.predictBarometer(x) + 2.5, 1.5, out.z, out.H, out.R);
                break;
            case MeasurementId::Magnetometer:
                m.template magnetometer<C>(
                    cfg(), x, Vec3(21.0, -4.0, 40.0), Vec3(-30.0, 25.0, 28.0), 0.4, out.z, out.H, out.R);
                break;
        }
        return out;
    }

    MatX physicalP(int n)
    {
        VecX sigma(n);
        sigma << 2e-2, 2e-2, 3e-2, 0.2, 0.2, 0.3, 1.0, 1.0, 1.5, 1e-3, 1e-3, 1e-3, 0.02, 0.02, 0.02, 1.0;
        MatX C = MatX::Identity(n, n);
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < i; ++j) C(i, j) = C(j, i) = 0.2 * std::sin(1.0 + 3.0 * i + 0.7 * j) / (1.0 + 0.2 * (i - j));
        const double lmin = Eigen::SelfAdjointEigenSolver<MatX>(C).eigenvalues().minCoeff();
        if (lmin < 0.1) C += (0.1 - lmin) * MatX::Identity(n, n);
        return sigma.asDiagonal() * C * sigma.asDiagonal();
    }

    constexpr std::array<MeasurementId, 4> kAll{ MeasurementId::GnssPosition, MeasurementId::GnssVelocity,
        MeasurementId::Barometer, MeasurementId::Magnetometer };
} // namespace

TEST_CASE("Charts - declarations agree with the libraries and with the documented frames", "[adr0002][charts][declarations]")
{
    // Compile-time checks live in Charts.h; here the human-readable facts.
    REQUIRE(errorFrame(BlockId::NavCore, kRI) == ComponentFrame::Lci);
    REQUIRE(errorFrame(BlockId::NavCore, kLI) == ComponentFrame::Body);
    REQUIRE(errorFrame(BlockId::GyroBias, kRI) == ComponentFrame::Body);
    REQUIRE(errorFrame(BlockId::AccelBias, kLI) == ComponentFrame::Body);
    REQUIRE(errorFrame(BlockId::BaroBias, kRI) == ComponentFrame::None);
    REQUIRE(innovationFrame(MeasurementId::GnssPosition, kRI) == ComponentFrame::Lci);
    REQUIRE(innovationFrame(MeasurementId::GnssPosition, kLI) == ComponentFrame::Body);
    REQUIRE(innovationFrame(MeasurementId::Barometer, kLI) == ComponentFrame::None);

    // The hashed BlockSpec::frame of nav_core is the frame of the state, which is that of the right-invariant error only.
    REQUIRE(toString(errorFrame(BlockId::NavCore, ErrorConvention::RightInvariant)) == blockSpec(BlockId::NavCore).frame);
    REQUIRE(toString(errorFrame(BlockId::NavCore, kLI)) != blockSpec(BlockId::NavCore).frame);
    for (BlockId b : { BlockId::GyroBias, BlockId::AccelBias, BlockId::BaroBias, BlockId::MagBias })
        REQUIRE(toString(errorFrame(b, kErrorConvention)) == blockSpec(b).frame);

    // Declaring charts must not have changed the configuration hash (generated code and
    // Hemerion's golden vectors carry it).
    REQUIRE(kNavBaroGnss16.hash() == 0x6492fbd0440d464dULL);
}

TEST_CASE("Charts - the declared conversion reproduces the models' own (z, H, R)", "[adr0002][charts][jacobian]")
{
    const LCIFrame<double> frame = LCIFrame<double>::FromGeodetic(36.0192 * kDeg, -75.6744 * kDeg, 3.0, 0.3);
    const MeasurementModels<double> m(frame);

    for (double yaw : { 1.1, -2.4, 0.0 })
    {
        const auto x = testState(yaw);
        for (MeasurementId id : kAll)
        {
            const Linearised r = linearise<kRI>(m, id, x);
            const Linearised l = linearise<kLI>(m, id, x);
            INFO("measurement " << measurementSpec(id).name << " yaw " << yaw);

            // innovation: z_L = T z_R
            const MatX T = innovationMap<double>(id, x.X, kRI, kLI);
            REQUIRE((T * r.z - l.z).norm() < 1e-9 * (1.0 + l.z.norm()));
            REQUIRE((innovationMap<double>(id, x.X, kLI, kRI) * l.z - r.z).norm() < 1e-9 * (1.0 + r.z.norm()));

            // Jacobian, both directions
            const MatX H_L = convertJacobian<double>(cfg(), id, x.X, r.H, kRI, kLI);
            const MatX H_R = convertJacobian<double>(cfg(), id, x.X, l.H, kLI, kRI);
            const double scale = 1.0 + std::max(r.H.cwiseAbs().maxCoeff(), l.H.cwiseAbs().maxCoeff());
            REQUIRE((H_L - l.H).cwiseAbs().maxCoeff() < 1e-8 * scale);
            REQUIRE((H_R - r.H).cwiseAbs().maxCoeff() < 1e-8 * scale);

            // Measurement covariance
            const MatX R_L = convertMeasurementCovariance<double>(id, x.X, r.R, kRI, kLI);
            REQUIRE((R_L - l.R).norm() < 1e-9 * (1.0 + l.R.norm()));
        }
    }
}

TEST_CASE("Charts - the normalised innovation squared is chart independent", "[adr0002][charts][covariance]")
{
    const LCIFrame<double> frame = LCIFrame<double>::FromGeodetic(36.0192 * kDeg, -75.6744 * kDeg, 3.0, 0.3);
    const MeasurementModels<double> m(frame);
    const auto x = testState(0.8);
    const MatX P_R = physicalP(cfg().dimension());
    const MatX P_L = convertCovariance<double>(cfg(), x.X, P_R, kRI, kLI);

    for (MeasurementId id : kAll)
    {
        const Linearised r = linearise<kRI>(m, id, x);
        const Linearised l = linearise<kLI>(m, id, x);
        const MatX S_R = r.H * P_R * r.H.transpose() + r.R;
        const MatX S_L = l.H * P_L * l.H.transpose() + l.R;
        const double nis_R = r.z.dot(S_R.ldlt().solve(r.z));
        const double nis_L = l.z.dot(S_L.ldlt().solve(l.z));
        INFO("measurement " << measurementSpec(id).name << ": NIS " << nis_R << " vs " << nis_L);
        REQUIRE(nis_L == Catch::Approx(nis_R).epsilon(1e-9));
        // The innovation covariance itself is a rotation of the other's.
        const MatX T = innovationMap<double>(id, x.X, kRI, kLI);
        REQUIRE((T * S_R * T.transpose() - S_L).norm() < 1e-8 * (1.0 + S_L.norm()));
    }
}

TEST_CASE("Charts - wrong maps are detected", "[adr0002][charts][negative]")
{
    const LCIFrame<double> frame = LCIFrame<double>::FromGeodetic(36.0192 * kDeg, -75.6744 * kDeg, 3.0, 0.3);
    const MeasurementModels<double> m(frame);
    const auto x = testState(0.8);
    const int n = cfg().dimension();

    for (MeasurementId id : { MeasurementId::GnssPosition, MeasurementId::GnssVelocity })
    {
        const Linearised r = linearise<kRI>(m, id, x);
        const Linearised l = linearise<kLI>(m, id, x);
        const MatX T = innovationMap<double>(id, x.X, kRI, kLI);

        // Forgetting the error-chart change (H_R used as if it were left-invariant).
        REQUIRE((T * r.H - l.H).cwiseAbs().maxCoeff() > 1e-3);
        // Forgetting the innovation rotation.
        REQUIRE((r.H * errorMap<double>(cfg(), x.X, kLI, kRI) - l.H).cwiseAbs().maxCoeff() > 1e-3);
        // Using the transpose of Ad in place of the inverse.
        MatX M_wrong = MatX::Identity(n, n);
        M_wrong.block<9, 9>(0, 0) = Aetherion::Math::Lie::SE23<double>::Adjoint(x.X).transpose();
        REQUIRE((T * r.H * M_wrong - l.H).cwiseAbs().maxCoeff() > 1e-3);
        // Using R in place of R^T on the innovation.
        REQUIRE((x.X.R * r.z - l.z).norm() > 1e-3);
    }
}

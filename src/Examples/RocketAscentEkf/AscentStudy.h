// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// AscentStudy.h
//
// One Monte Carlo run of the reference invariant EKF on the Scenario 17 ascent
// (AscentTruth.h): drawn initial error, IMU noise and drifting biases, GNSS
// position and velocity. The draws depend on the seed only, so filters given
// the same seed see the same data and can be compared run by run.
//
// Sensor grade and initial errors are those of the "ascent" scenario of
// scripts/iekf_convention_mc.py (MEMS-class IMU, pad-surveyed attitude). There
// is no barometer: the vehicle leaves its useful range within half a minute.
// ------------------------------------------------------------------------------

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <random>
#include <type_traits>
#include <vector>

#include <Eigen/Dense>

#include <Aetherion/Estimation/EKF.h>

#include "AscentTruth.h"

namespace Aetherion::Examples::RocketAscentEkf {

    struct Settings
    {
        // Continuous noise densities and random walks; also given to the filter.
        double gyroNoise = 5e-5, accelNoise = 7e-4, gyroWalk = 2e-5, accelWalk = 2e-4, baroWalk = 0.05;
        // Initial one-sigma values.
        double gyroBias0 = 2e-3, accelBias0 = 0.03, baroBias0 = 10.0;
        double heading_deg = 1.0, tilt_deg = 0.2, velocity0 = 0.1, position0 = 2.0;
        bool headingFixed = false; ///< start at exactly +-heading_deg instead of drawing it
        // GNSS, one sigma.
        double gnssHorizontal = 1.5, gnssVertical = 3.0, gnssVelocity = 0.1;
        int gnssEvery = 10; ///< IMU samples per fix
        int recordEvery = 20;
        double outageStart = 0.0, outageEnd = 0.0; ///< no GNSS for outageStart < t <= outageEnd [s]; none if equal
    };

    struct Row
    {
        double t, nees, neesNav, heading_deg, tilt_deg, velocity, position, sigmaHeading_deg, sigmaTilt_deg;
    };

    struct Run
    {
        std::vector<Row> rows;
        Estimation::EstimationState<double> final;
        bool finite = true;
    };

    /// Portable standard normal draws (Box-Muller on the engine's bits; std::normal_distribution differs by library).
    class Gaussian
    {
    public:
        explicit Gaussian(std::uint64_t seed)
            : rng_(seed)
        {}
        double operator()()
        {
            const double u1 = 1.0 - uniform(); // (0, 1]
            const double u2 = uniform();
            return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * std::numbers::pi * u2);
        }
        Eigen::Vector3d vector(double sx, double sy, double sz)
        {
            const double x = (*this)();
            const double y = (*this)();
            const double z = (*this)();
            return { sx * x, sy * y, sz * z };
        }
        bool coin() { return uniform() < 0.5; }

    private:
        double uniform() { return static_cast<double>(rng_() >> 11) * 0x1.0p-53; }
        std::mt19937_64 rng_;
    };

    /// e^T (F F^T)^-1 e from the covariance factor, rows equilibrated. The covariance itself is not formed: in the
    /// right-invariant coordinates its condition number at 500 km is beyond double precision.
    [[nodiscard]] inline double neesFromFactor(const Eigen::MatrixXd& F, const Eigen::VectorXd& e)
    {
        const Eigen::VectorXd d = F.rowwise().norm().cwiseInverse();
        const Eigen::MatrixXd scaled = d.asDiagonal() * F;
        return scaled.colPivHouseholderQr().solve(Eigen::VectorXd(d.cwiseProduct(e))).squaredNorm();
    }

    /// The reference filter with the state in double and the covariance arithmetic in CovS: InvariantEKF's own process
    /// and measurement models and its square-root algorithm, with everything that touches the factor done in CovS. It
    /// separates what float32 does to the covariance from what it does to a position of hundreds of kilometres. With
    /// CovS = double it reproduces InvariantEKF<double> (test_RocketAscentEkf.cpp).
    template <class CovS, Estimation::ErrorConvention C, Estimation::CovarianceReset Reset, Estimation::GnssUpdate Gnss>
    class MixedPrecisionEkf
    {
    public:
        using MatD = Eigen::MatrixXd;
        using MatC = Eigen::Matrix<CovS, Eigen::Dynamic, Eigen::Dynamic>;
        using VecC = Eigen::Matrix<CovS, Eigen::Dynamic, 1>;

        MixedPrecisionEkf(const Estimation::Configuration& cfg,
            const Estimation::LCIFrame<double>& frame,
            const Estimation::ProcessNoise<double>& noise)
            : cfg_(cfg)
            , model_(frame)
            , measurements_(frame)
            , Qc_(model_.continuousNoiseCovariance(cfg, noise))
        {}

        void initialise(const Estimation::EstimationState<double>& x, const MatD& P)
        {
            x_ = x;
            F_ = Estimation::covariance_detail::psdFactor<MatD>(P).template cast<CovS>();
        }

        [[nodiscard]] const Estimation::EstimationState<double>& state() const { return x_; }
        [[nodiscard]] const MatC& covarianceFactor() const { return F_; }

        void predict(const Estimation::ImuSample<double>& u, double dt)
        {
            MatD Phi, Qd;
            x_ = model_.template step<C>(cfg_, x_, u, dt, Qc_, Phi, Qd);
            const Eigen::Index n = F_.rows();
            MatC A(2 * n, n);
            A.topRows(n) = (Phi.template cast<CovS>() * F_).transpose();
            A.bottomRows(n) = Estimation::covariance_detail::psdFactor<MatC>(Qd.template cast<CovS>()).transpose();
            const Eigen::HouseholderQR<MatC> qr(A);
            F_ = MatC(qr.matrixQR().topRows(n).template triangularView<Eigen::Upper>()).transpose();
        }

        void updateGnssPosition(const Eigen::Vector3d& y, const Eigen::Matrix3d& Sigma)
        {
            updateGnss([&](const Estimation::EstimationState<double>& x, Eigen::VectorXd& z, MatD& H, MatD& R) {
                measurements_.template gnssPosition<C>(cfg_, x, y, Sigma, z, H, R);
            });
        }

        void updateGnssVelocity(const Eigen::Vector3d& y, const Eigen::Matrix3d& Sigma)
        {
            updateGnss([&](const Estimation::EstimationState<double>& x, Eigen::VectorXd& z, MatD& H, MatD& R) {
                measurements_.template gnssVelocity<C>(cfg_, x, y, Sigma, z, H, R);
            });
        }

    private:
        template <class Linearise>
        void updateGnss(const Linearise& linearise)
        {
            Eigen::VectorXd z;
            MatD H, R;
            linearise(x_, z, H, R);
            if constexpr (Gnss == Estimation::GnssUpdate::Relinearised)
            {
                const MatC HF = H.template cast<CovS>() * F_;
                const MatC innovation = HF * HF.transpose() + R.template cast<CovS>();
                const VecC w = innovation.ldlt().solve(VecC(z.template cast<CovS>()));
                const Eigen::VectorXd delta = VecC(F_ * (HF.transpose() * w)).template cast<double>();
                Estimation::relinearise<C, double>(cfg_, x_, delta, linearise, z, H, R);
            }
            update(z, H, R);
        }

        void update(const Eigen::VectorXd& z, const MatD& H, const MatD& R)
        {
            const Eigen::Index n = F_.rows(), m = z.size();
            MatC B = MatC::Zero(m + n, m + n);
            B.topLeftCorner(m, m) = Estimation::covariance_detail::psdFactor<MatC>(R.template cast<CovS>());
            B.topRightCorner(m, n) = H.template cast<CovS>() * F_;
            B.bottomRightCorner(n, n) = F_;
            const Eigen::HouseholderQR<MatC> qr(B.transpose().eval());
            const MatC L = MatC(qr.matrixQR().template triangularView<Eigen::Upper>()).transpose();
            // The signs of the columns cancel in K z, and in F F^T.
            const VecC w = L.topLeftCorner(m, m).template triangularView<Eigen::Lower>().solve(VecC(z.template cast<CovS>()));
            const Eigen::VectorXd delta = VecC(L.bottomLeftCorner(n, m) * w).template cast<double>();
            x_ = x_.template retract<C>(cfg_, delta);
            F_ = L.bottomRightCorner(n, n);
            if constexpr (Reset == Estimation::CovarianceReset::Full)
                F_ = (Estimation::covarianceResetJacobian<C, double>(cfg_, delta).template cast<CovS>() * F_).eval();
        }

        Estimation::Configuration cfg_;
        Estimation::StrapdownProcessModel<double> model_;
        Estimation::MeasurementModels<double> measurements_;
        MatD Qc_;
        Estimation::EstimationState<double> x_;
        MatC F_;
    };

    /// S is the scalar of the state, CovS that of the covariance arithmetic. S = CovS runs the library's InvariantEKF.
    template <class S, class CovS, Estimation::ErrorConvention C, Estimation::CovarianceReset Reset, Estimation::GnssUpdate Gnss = Estimation::kGnssUpdate, bool Mixed = !std::is_same_v<S, CovS>>
    [[nodiscard]] Run flyFilter(const AscentTruth& truth, const Settings& s, std::uint64_t seed)
    {
        using namespace Estimation;
        namespace SO3 = Math::Lie::SO3;
        using Vec3 = Eigen::Vector3d;
        using Mat3S = Eigen::Matrix<S, 3, 3>;
        using MatS = Eigen::Matrix<S, Eigen::Dynamic, Eigen::Dynamic>;
        constexpr double kDeg = std::numbers::pi / 180.0;
        static constexpr const Configuration& cfg = kNavBaroGnss16;
        const auto cast = [](const EstimationState<double>& x) {
            EstimationState<S> y;
            y.X.R = x.X.R.cast<S>();
            y.X.v = x.X.v.cast<S>();
            y.X.p = x.X.p.cast<S>();
            y.gyroBias = x.gyroBias.cast<S>();
            y.accelBias = x.accelBias.cast<S>();
            y.baroBias = static_cast<S>(x.baroBias);
            return y;
        };

        Gaussian draw(seed);
        const double dt = truth.dt, root = std::sqrt(dt);
        Vec3 bg = draw.vector(s.gyroBias0, s.gyroBias0, s.gyroBias0);
        Vec3 ba = draw.vector(s.accelBias0, s.accelBias0, s.accelBias0);
        double bp = s.baroBias0 * draw();
        Vec3 theta = draw.vector(s.tilt_deg * kDeg, s.tilt_deg * kDeg, s.heading_deg * kDeg);
        if (s.headingFixed)
            theta[2] = (draw.coin() ? 1.0 : -1.0) * s.heading_deg * kDeg;

        EstimationState<double> start = truth.x[0];
        start.X.R = SO3::Exp_R(Vec3(-theta)) * start.X.R;
        start.X.v -= draw.vector(s.velocity0, s.velocity0, s.velocity0);
        start.X.p -= draw.vector(s.position0, s.position0, s.position0);
        Eigen::VectorXd sigma(16);
        sigma << s.tilt_deg * kDeg, s.tilt_deg * kDeg, s.heading_deg * kDeg, Vec3::Constant(s.velocity0), Vec3::Constant(s.position0),
            Vec3::Constant(s.gyroBias0), Vec3::Constant(s.accelBias0), s.baroBias0;

        LCIFrame<S> frame;
        frame.r_W0 = truth.frame.r_W0.cast<S>();
        frame.R_WL = truth.frame.R_WL.cast<S>();
        frame.era0_rad = static_cast<S>(truth.frame.era0_rad);
        static_assert(!Mixed || std::is_same_v<S, double>, "the mixed filter carries its state in double");
        using Reference = InvariantEKF<S, C, CovarianceForm::SquareRoot, Reset, Gnss>;
        using Filter = std::conditional_t<Mixed, MixedPrecisionEkf<CovS, C, Reset, Gnss>, Reference>;
        const ProcessNoise<S> noise{ static_cast<S>(s.gyroNoise), static_cast<S>(s.accelNoise), static_cast<S>(s.gyroWalk), static_cast<S>(s.accelWalk), static_cast<S>(s.baroWalk) };
        Filter ekf(cfg, frame, noise);
        const EstimationState<S> x0 = cast(start);
        const MatS P0 = Eigen::MatrixXd(sigma.cwiseAbs2().asDiagonal()).cast<S>();
        ekf.initialise(x0, Reference(cfg, frame, noise).covarianceFromPhysical(x0, P0));

        const Mat3S Rp =
            Eigen::Matrix3d(Vec3(s.gnssHorizontal, s.gnssHorizontal, s.gnssVertical).cwiseAbs2().asDiagonal()).cast<S>();
        const Mat3S Rv = Mat3S::Identity() * static_cast<S>(s.gnssVelocity * s.gnssVelocity);

        Run run;
        const auto record = [&](std::size_t k) {
            EstimationState<double> x;
            x.X.R = ekf.state().X.R.template cast<double>();
            // A float rotation is orthonormal to 1e-7 only, and Log refuses that: project it.
            const Eigen::JacobiSVD<Eigen::Matrix3d> svd(x.X.R, Eigen::ComputeFullU | Eigen::ComputeFullV);
            x.X.R = svd.matrixU() * svd.matrixV().transpose();
            x.X.v = ekf.state().X.v.template cast<double>();
            x.X.p = ekf.state().X.p.template cast<double>();
            x.gyroBias = ekf.state().gyroBias.template cast<double>();
            x.accelBias = ekf.state().accelBias.template cast<double>();
            x.baroBias = static_cast<double>(ekf.state().baroBias);
            const Eigen::MatrixXd F = ekf.covarianceFactor().template cast<double>();
            if (!F.allFinite() || !x.X.R.allFinite() || !x.X.p.allFinite())
            {
                run.finite = false;
                return;
            }
            EstimationState<double> xt = truth.x[k];
            xt.gyroBias = bg;
            xt.accelBias = ba;
            xt.baroBias = bp;
            const Eigen::VectorXd e = x.template error<C>(cfg, xt);
            const Vec3 world = SO3::Log_R(Eigen::Matrix3d(xt.X.R * x.X.R.transpose())) / kDeg;
            // Rows of the factor of the world-frame attitude error: phi itself (RI) or R phi (LI).
            Eigen::MatrixXd A = F.topRows(3);
            if constexpr (C == ErrorConvention::LeftInvariant)
                A = x.X.R * A;
            A /= kDeg;
            run.rows.push_back({ static_cast<double>(k) * dt, neesFromFactor(F, e),
                neesFromFactor(Eigen::MatrixXd(Eigen::MatrixXd(F.topRows(9).transpose()).householderQr().matrixQR().topRows(9).template triangularView<Eigen::Upper>()).transpose(), e.head(9)),
                world[2], world.head<2>().norm(), (xt.X.v - x.X.v).norm(), (xt.X.p - x.X.p).norm(), A.row(2).norm(),
                A.topRows(2).norm() });
            run.final = x;
        };

        record(0);
        for (std::size_t k = 0; k < truth.steps() && run.finite; ++k)
        {
            const double ng = s.gyroNoise / root, na = s.accelNoise / root;
            const Vec3 gyro = truth.imu[k].gyro_rad_s + bg + draw.vector(ng, ng, ng);
            const Vec3 accel = truth.imu[k].accel_m_s2 + ba + draw.vector(na, na, na);
            ekf.predict({ gyro.cast<S>(), accel.cast<S>() }, static_cast<S>(dt));
            bg += root * draw.vector(s.gyroWalk, s.gyroWalk, s.gyroWalk);
            ba += root * draw.vector(s.accelWalk, s.accelWalk, s.accelWalk);
            bp += root * s.baroWalk * draw();
            const int at = static_cast<int>(k) + 1;
            if (at % s.gnssEvery == 0)
            {
                const Vec3 yp = truth.x[k + 1].X.p + draw.vector(s.gnssHorizontal, s.gnssHorizontal, s.gnssVertical);
                const Vec3 yv = truth.x[k + 1].X.v + draw.vector(s.gnssVelocity, s.gnssVelocity, s.gnssVelocity);
                // Drawn even when not used, so that a run with an outage sees the same data before and after it.
                const double t = static_cast<double>(at) * dt;
                if (!(t > s.outageStart && t <= s.outageEnd))
                {
                    ekf.updateGnssPosition(yp.cast<S>(), Rp);
                    ekf.updateGnssVelocity(yv.cast<S>(), Rv);
                }
            }
            if (at % s.recordEvery == 0)
                record(k + 1);
        }
        return run;
    }

} // namespace Aetherion::Examples::RocketAscentEkf

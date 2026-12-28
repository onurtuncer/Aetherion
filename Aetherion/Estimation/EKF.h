// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// EKF.h
//
// The reference invariant EKF on SE2(3) x R^7 (sensor fusion step 6;
// doc/sensor_fusion.rst "Filter form"). Double precision is the intent --
// this is the specification the generated flight code is checked against
// (step 9) -- but it is scalar-templated like everything under it so the
// float32 rerun of step 7b is the same code.
//
// The convention C (left- or right-invariant, Blocks.h) is a template
// parameter: InvariantEKF<double, ErrorConvention::RightInvariant> and
// <..., LeftInvariant> are two filters on the same models, and the decision
// between them is taken on evidence, not here.
//
//   predict(u, dt)      x <- propagate(x, u, dt);  P <- Phi P Phi^T + Qd
//                       (ProcessModel::step<C>, trapezoidal F).
//   update*(...)        z, H, R from MeasurementModels<S>::*<C>;
//                       S = H P H^T + R,  K = P H^T S^-1,
//                       x <- x.retract<C>(K z),
//                       P <- (I - K H) P (I - K H)^T + K R K^T  (Joseph form), or,
//                       in the default square-root form (CovarianceForm), the
//                       factor F of P = F F^T by QR (time update) and the Kailath
//                       pre-array (measurement update); covariance() is F F^T.
//                       A measurement the configuration does not carry is
//                       skipped (state dimension never changes); the result
//                       says so.
//
// P is kept in the convention's error coordinates (for RI, world-frame
// quantities coupled through [p]x and [v]x; see the float32 finding in
// doc/sensor_fusion.rst). covarianceFromPhysical() maps an initial
// covariance given in physical coordinates (world attitude error, dv, dp,
// biases) into them, so both conventions can be started equivalently.
//
// GNSS updates: the fifth template parameter (GnssUpdate, default kGnssUpdate
// = Relinearised, ADR-0010) linearises a position or velocity update a second
// time at the estimate the first pass gives.
//
// Covariance reset: the fourth template parameter (CovarianceReset, default
// kCovarianceReset = Full). Full re-expresses P about the corrected estimate,
// P <- J P J^T, after every applied update; None leaves P as it is; the two
// conventions are then one filter in exact arithmetic (ADR-0009;
// doc/sensor_fusion.rst, "Covariance reset"). No delayed-measurement handling
// here: the replay harness owns time and feeds measurements in order.
//
// Consistency: nis of each update is returned; nees(truth) evaluates
// e^T P^-1 e with e = x.error<C>(truth), i.e. the true error in the filter's
// own coordinates, which is what the covariance claims to describe.
// ------------------------------------------------------------------------------

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

#include <Eigen/Cholesky>
#include <Eigen/Dense>

#include <Aetherion/Estimation/Blocks.h>
#include <Aetherion/Estimation/Configuration.h>
#include <Aetherion/Estimation/EstimationState.h>
#include <Aetherion/Estimation/LCIFrame.h>
#include <Aetherion/Estimation/MeasurementModels.h>
#include <Aetherion/Estimation/ProcessModel.h>
#include <Aetherion/Math/SE23.h>
#include <Aetherion/Spatial/Skew.h>

namespace Aetherion::Estimation {

    /// What an update did.
    template <class S>
    struct UpdateResult
    {
        bool applied = false;  ///< false: the configuration does not carry this measurement, or it was rejected; nothing changed
        bool rejected = false; ///< true: innovation or R not finite, R not symmetric positive semi-definite, or S not positive definite; nothing changed
        int dim = 0;           ///< measurement dimension
        S nis = S(0);          ///< normalised innovation squared, z^T S^-1 z (chi^2 with `dim` dof if consistent)
    };

    namespace covariance_detail {

        /// F with F F^T = M for a symmetric positive semi-definite M, possibly
        /// rank-deficient (Qd = G Qc G^T dt has rank 13 of 16). F is a row
        /// permutation of a lower-triangular factor, not triangular itself,
        /// which the QR steps do not need. A non-finite M gives a non-finite F,
        /// so the callers' finiteness checks still see it.
        template <class MatX>
        [[nodiscard]] MatX psdFactor(const MatX& M)
        {
            using S = typename MatX::Scalar;
            const Eigen::Index n = M.rows();
            if (!M.allFinite())
                return MatX::Constant(n, n, std::numeric_limits<S>::quiet_NaN());
            // Jacobi-equilibrate first: M = D (D^-1 M D^-1) D with D = diag(sqrt(M_ii)).
            // Qd and P0 mix entries many orders of magnitude apart; without it the
            // elimination roundoff scales with the largest entries and swamps the
            // small variances.
            Eigen::Matrix<S, Eigen::Dynamic, 1> sc(n);
            for (Eigen::Index i = 0; i < n; ++i)
                sc(i) = (M(i, i) > S(0)) ? std::sqrt(M(i, i)) : S(1);
            MatX A = sc.cwiseInverse().asDiagonal() * M * sc.cwiseInverse().asDiagonal();
            // Pivoted Cholesky with complete diagonal pivoting and a rank cutoff
            // (LAPACK pstrf): always eliminate on the largest remaining diagonal and
            // stop once it is rounding. Eigen::LDLT is not rank-revealing on such a
            // matrix: on the right-invariant Qd it took a 3e-16 pivot while unit
            // pivots remained, the next pivot came out -4.1, clamping it rebuilt the
            // position block of Qd up to 4x wrong, and P drifted 7e-5 (15 s) to
            // 2.6e-3 (60 s) from a __float128 recursion (doc/sensor_fusion.rst).
            MatX L = MatX::Zero(n, n);
            std::vector<Eigen::Index> perm(static_cast<std::size_t>(n));
            for (Eigen::Index i = 0; i < n; ++i)
                perm[static_cast<std::size_t>(i)] = i;
            const S tol = S(n) * std::numeric_limits<S>::epsilon() * std::max(A.diagonal().maxCoeff(), S(0));
            for (Eigen::Index k = 0; k < n; ++k)
            {
                Eigen::Index j = 0;
                const S dmax = A.diagonal().tail(n - k).maxCoeff(&j);
                j += k;
                if (!(dmax > tol))
                    break; // the rest is rounding: rank k
                if (j != k)
                {
                    A.row(k).swap(A.row(j));
                    A.col(k).swap(A.col(j));
                    L.row(k).swap(L.row(j));
                    std::swap(perm[static_cast<std::size_t>(k)], perm[static_cast<std::size_t>(j)]);
                }
                const S lkk = std::sqrt(A(k, k));
                L(k, k) = lkk;
                const Eigen::Index m = n - k - 1;
                L.col(k).tail(m) = A.col(k).tail(m) / lkk;
                A.bottomRightCorner(m, m) -= L.col(k).tail(m) * L.col(k).tail(m).transpose();
            }
            MatX F(n, n);
            for (Eigen::Index i = 0; i < n; ++i)
                F.row(perm[static_cast<std::size_t>(i)]) = L.row(i);
            return sc.asDiagonal() * F;
        }

    } // namespace covariance_detail

    /// Jacobian of the covariance reset for the correction delta: to first order in the residual error e, the
    /// error about the corrected estimate is J e. Exact in delta.
    ///   RI: Log(Exp(delta + e) Exp(-delta)) = J_l(delta) e;   LI: Log(Exp(-delta) Exp(delta + e)) = J_r(delta) e = J_l(-delta) e.
    /// The bias blocks are additive: identity.
    template <ErrorConvention C, class S>
    [[nodiscard]] Eigen::Matrix<S, Eigen::Dynamic, Eigen::Dynamic>
    covarianceResetJacobian(const Configuration& cfg, const Eigen::Matrix<S, Eigen::Dynamic, 1>& delta)
    {
        using Group = Math::Lie::SE23<S>;
        const int n = cfg.dimension();
        const int nav = cfg.offset(BlockId::NavCore);
        typename Group::Tangent d = delta.template segment<9>(nav);
        if constexpr (C == ErrorConvention::LeftInvariant)
            d = -d;
        Eigen::Matrix<S, Eigen::Dynamic, Eigen::Dynamic> J = Eigen::Matrix<S, Eigen::Dynamic, Eigen::Dynamic>::Identity(n, n);
        J.template block<9, 9>(nav, nav) = Group::LeftJacobian(d);
        return J;
    }

    /// The second linearisation of a relinearised update (GnssUpdate::Relinearised): z, H and R for an update about x,
    /// from the measurement linearised at xi = x [+] delta, delta being the first pass's correction. With d the unknown
    /// correction of x, the error about xi is J (d - delta), J the reset Jacobian at delta, so the innovation at xi,
    /// zi = Hi J (d - delta) + noise, reads zi + H delta = H d + noise with H = Hi J. One more Gauss-Newton step of the
    /// posterior mode; the prior stays the one at x.
    template <ErrorConvention C, class S, class Linearise>
    void relinearise(const Configuration& cfg,
        const EstimationState<S>& x,
        const Eigen::Matrix<S, Eigen::Dynamic, 1>& delta,
        const Linearise& linearise,
        Eigen::Matrix<S, Eigen::Dynamic, 1>& z,
        Eigen::Matrix<S, Eigen::Dynamic, Eigen::Dynamic>& H,
        Eigen::Matrix<S, Eigen::Dynamic, Eigen::Dynamic>& R)
    {
        linearise(x.template retract<C>(cfg, delta), z, H, R);
        H = (H * covarianceResetJacobian<C, S>(cfg, delta)).eval();
        z = (z + H * delta).eval();
    }

    template <class S,
        ErrorConvention C,
        CovarianceForm Form = kCovarianceForm,
        CovarianceReset Reset = kCovarianceReset,
        GnssUpdate Gnss = kGnssUpdate>
    class InvariantEKF
    {
    public:
        using Mat3 = Eigen::Matrix<S, 3, 3>;
        using Vec3 = Eigen::Matrix<S, 3, 1>;
        using VecX = Eigen::Matrix<S, Eigen::Dynamic, 1>;
        using MatX = Eigen::Matrix<S, Eigen::Dynamic, Eigen::Dynamic>;
        using State = EstimationState<S>;

        static constexpr ErrorConvention kConvention = C;
        static constexpr CovarianceForm kForm = Form;
        static constexpr CovarianceReset kReset = Reset;
        static constexpr GnssUpdate kGnss = Gnss;

        InvariantEKF(Configuration cfg, LCIFrame<S> frame, ProcessNoise<S> noise)
            : cfg_(cfg)
            , model_(frame)
            , measurements_(frame)
            , Qc_(model_.continuousNoiseCovariance(cfg, noise))
            , P_(MatX::Zero(cfg.dimension(), cfg.dimension()))
            , F_(MatX::Zero(cfg.dimension(), cfg.dimension()))
        {
        }

        /// Start from x0 with covariance P0 given in the convention's coordinates
        /// (use covarianceFromPhysical() to build it from physical sigmas).
        void initialise(const State& x0, const MatX& P0)
        {
            x_ = x0;
            P_ = P0;
            if constexpr (Form == CovarianceForm::SquareRoot)
            {
                F_ = covariance_detail::psdFactor<MatX>(P0);
                P_ = F_ * F_.transpose();
            }
        }

        [[nodiscard]] const State& state() const { return x_; }
        [[nodiscard]] const MatX& covariance() const { return P_; }
        /// F with P = F F^T, square-root form only. Use it instead of covariance() where P is too ill-conditioned to
        /// factorise again: in right-invariant coordinates that is the case a few hundred kilometres from the origin.
        [[nodiscard]] const MatX& covarianceFactor() const
            requires(Form == CovarianceForm::SquareRoot)
        {
            return F_;
        }
        [[nodiscard]] const Configuration& configuration() const { return cfg_; }
        [[nodiscard]] const StrapdownProcessModel<S>& processModel() const { return model_; }
        [[nodiscard]] const MeasurementModels<S>& measurementModels() const { return measurements_; }

        /// Map a covariance in physical coordinates -- world-frame attitude error,
        /// dv, dp (all LCI), then the bias blocks -- into this convention's error
        /// coordinates at state x, P = J P_phys J^T (first order):
        ///   RI: dv = nu + [phi]x v, dp = rho + [phi]x p, so J[nu,phi] = [v]x, J[rho,phi] = [p]x;
        ///   LI: phi, nu, rho are body-frame quantities, J = blockdiag(R^T, R^T, R^T).
        [[nodiscard]] MatX covarianceFromPhysical(const State& x, const MatX& P_phys) const
        {
            const int n = cfg_.dimension();
            MatX J = MatX::Identity(n, n);
            const int nav = cfg_.offset(BlockId::NavCore);
            const int iPhi = nav + NavCoreLayout::kAttitude;
            const int iNu = nav + NavCoreLayout::kVelocity;
            const int iRho = nav + NavCoreLayout::kPosition;
            if constexpr (C == ErrorConvention::RightInvariant)
            {
                J.template block<3, 3>(iNu, iPhi) = Spatial::skew(x.X.v);
                J.template block<3, 3>(iRho, iPhi) = Spatial::skew(x.X.p);
            } else
            {
                const Mat3 Rt = x.X.R.transpose();
                J.template block<3, 3>(iPhi, iPhi) = Rt;
                J.template block<3, 3>(iNu, iNu) = Rt;
                J.template block<3, 3>(iRho, iRho) = Rt;
            }
            return J * P_phys * J.transpose();
        }

        void predict(const ImuSample<S>& u, const S& dt)
        {
            MatX Phi, Qd;
            x_ = model_.template step<C>(cfg_, x_, u, dt, Qc_, Phi, Qd);
            if constexpr (Form == CovarianceForm::SquareRoot)
            {
                // QR of the pre-array [Phi F, Lq]^T: R^T is the new factor.
                const int n = cfg_.dimension();
                MatX A(2 * n, n);
                A.topRows(n) = (Phi * F_).transpose();
                A.bottomRows(n) = covariance_detail::psdFactor<MatX>(Qd).transpose();
                const Eigen::HouseholderQR<MatX> qr(A);
                const MatX R = qr.matrixQR().topRows(n).template triangularView<Eigen::Upper>();
                F_ = R.transpose();
                P_ = F_ * F_.transpose();
            } else
            {
                P_ = Phi * P_ * Phi.transpose() + Qd;
                symmetrise();
            }
        }

        /// GNSS position in LCI with its covariance in LCI (MeasurementModels::gnssPositionLCI / nedToLCI).
        UpdateResult<S> updateGnssPosition(const Vec3& y_L, const Mat3& Sigma_L)
        {
            if (!cfg_.has(MeasurementId::GnssPosition))
                return {};
            return updateGnss([&](const State& x, VecX& z, MatX& H, MatX& R) {
                measurements_.template gnssPosition<C>(cfg_, x, y_L, Sigma_L, z, H, R);
            });
        }

        UpdateResult<S> updateGnssVelocity(const Vec3& y_L, const Mat3& Sigma_L)
        {
            if (!cfg_.has(MeasurementId::GnssVelocity))
                return {};
            return updateGnss([&](const State& x, VecX& z, MatX& H, MatX& R) {
                measurements_.template gnssVelocity<C>(cfg_, x, y_L, Sigma_L, z, H, R);
            });
        }

        /// Pressure altitude [m] (MeasurementModels::pressureAltitude_m of the sample) and its sigma.
        UpdateResult<S> updateBarometer(const S& y_m, const S& sigma_m)
        {
            if (!cfg_.has(MeasurementId::Barometer))
                return {};
            VecX z;
            MatX H, R;
            measurements_.template barometer<C>(cfg_, x_, y_m, sigma_m, z, H, R);
            return update(z, H, R);
        }

        /// Calibrated field in body axes [uT], the reference field in LCI at the estimate [uT] and the noise sigma per axis.
        UpdateResult<S> updateMagnetometer(const Vec3& y_B, const Vec3& m_L, const S& sigma_uT)
        {
            if (!cfg_.has(MeasurementId::Magnetometer))
                return {};
            VecX z;
            MatX H, R;
            measurements_.template magnetometer<C>(cfg_, x_, y_B, m_L, sigma_uT, z, H, R);
            return update(z, H, R);
        }

        /// Normalised estimation error squared against the true state.
        [[nodiscard]] S nees(const State& truth) const
        {
            const VecX e = x_.template error<C>(cfg_, truth);
            return e.dot(P_.ldlt().solve(e));
        }

    private:
        Configuration cfg_;
        StrapdownProcessModel<S> model_;
        MeasurementModels<S> measurements_;
        MatX Qc_;
        State x_;
        MatX P_; ///< the covariance; in square-root form always F_ F_^T
        MatX F_; ///< square-root form only: P = F_ F_^T

        /// A GNSS update, linearised once or twice. The NIS reported is the first pass's in both cases: it is the
        /// innovation the filter predicted, which is what a consistency test or a gate is about.
        template <class Linearise>
        UpdateResult<S> updateGnss(const Linearise& linearise)
        {
            VecX z;
            MatX H, R;
            linearise(x_, z, H, R);
            if constexpr (Gnss == GnssUpdate::Relinearised)
            {
                const MatX PHt = P_ * H.transpose();
                const auto ldlt = MatX(H * PHt + R).ldlt();
                const VecX w = ldlt.solve(z);
                const VecX delta = PHt * w;
                const S nis = z.dot(w);
                // Anything wrong here is wrong in update() too, which refuses it and says so.
                if (ldlt.info() == Eigen::Success && ldlt.isPositive() && delta.allFinite())
                {
                    relinearise<C, S>(cfg_, x_, delta, linearise, z, H, R);
                    UpdateResult<S> r = update(z, H, R);
                    if (r.applied)
                        r.nis = nis;
                    return r;
                }
            }
            return update(z, H, R);
        }

        UpdateResult<S> update(const VecX& z, const MatX& H, const MatX& R)
        {
            UpdateResult<S> r;
            r.dim = static_cast<int>(z.size());

            // A measurement that is not a number, or whose innovation covariance does
            // not factorise, must not reach the state: one NaN in K makes every later
            // estimate NaN with no fault reported. Refuse it and say so instead.
            if (!z.allFinite() || !R.allFinite())
            {
                r.rejected = true;
                return r;
            }
            // R must be a covariance: symmetric and positive semi-definite. A
            // negative one can still leave S positive and pass the check below,
            // and then drives P negative: R = -0.5 I on P = I gave a posterior
            // position variance of -1 (second pre-DOI audit). Refuse it too.
            {
                // Symmetry, entry by entry, at the scale of a covariance entry: |R_ij - R_ji| may not exceed
                // 1e-9 sqrt(R_ii R_jj) (ADR-0005: per-component scaling, not one mixed-unit bound), plus a
                // rounding floor of 16 eps max|R| for an R built in floating point across a wide range of
                // variances. The former bound, 1e-9 max(1, max|R|), was absolute whenever every entry was below
                // 1: for R = 1e-10 I an asymmetry five times the variance passed (ADR-0005 inventory, finding 3).
                // A negative diagonal gives a zero scale here and is refused by the LDLT test below anyway.
                const Eigen::Index m = R.rows();
                const S roundoff = S(16) * std::numeric_limits<S>::epsilon() * R.cwiseAbs().maxCoeff();
                for (Eigen::Index i = 0; i < m; ++i)
                    for (Eigen::Index j = i + 1; j < m; ++j)
                    {
                        const S scale = std::sqrt(std::max(R(i, i), S(0)) * std::max(R(j, j), S(0)));
                        if (std::abs(R(i, j) - R(j, i)) > S(1e-9) * scale + roundoff)
                        {
                            r.rejected = true;
                            return r;
                        }
                    }
                const auto ldltR = R.ldlt();
                if (ldltR.info() != Eigen::Success || !ldltR.isPositive())
                {
                    r.rejected = true;
                    return r;
                }
            }

            if constexpr (Form == CovarianceForm::SquareRoot)
                return updateSquareRoot(z, H, R, r);
            else
                return updateJoseph(z, H, R, r);
        }

        UpdateResult<S> updateSquareRoot(const VecX& z, const MatX& H, const MatX& R, UpdateResult<S> r)
        {
            // Kailath pre-array B = [[Rc, H F], [0, F]] with R = Rc Rc^T. Triangularise
            // by QR of B^T: B Theta = L, lower triangular, L = [[Re, 0], [Kbar, F+]]
            // with S = Re Re^T, K = Kbar Re^-1, P+ = F+ F+^T (P+ = (I-KH)P, the
            // factored form of the Joseph update).
            const int n = cfg_.dimension();
            const int m = static_cast<int>(z.size());
            MatX B = MatX::Zero(m + n, m + n);
            B.topLeftCorner(m, m) = covariance_detail::psdFactor<MatX>(R);
            B.topRightCorner(m, n) = H * F_;
            B.bottomRightCorner(n, n) = F_;
            const Eigen::HouseholderQR<MatX> qr(B.transpose().eval());
            MatX L = MatX(qr.matrixQR().template triangularView<Eigen::Upper>()).transpose();
            for (int j = 0; j < m + n; ++j) // positive diagonal: fixes Re's sign
                if (L(j, j) < S(0))
                    L.col(j) *= S(-1);
            const MatX Re = L.topLeftCorner(m, m);
            if (!L.allFinite() || Re.diagonal().minCoeff() <= S(0))
            {
                r.rejected = true;
                return r;
            }
            const auto ReL = Re.template triangularView<Eigen::Lower>();
            const VecX w = ReL.solve(z);                                                            // Re^-1 z
            const MatX K = ReL.transpose().solve(L.bottomLeftCorner(n, m).transpose()).transpose(); // Kbar Re^-1

            r.applied = true;
            r.nis = w.squaredNorm();
            const VecX delta = K * z;
            x_ = x_.template retract<C>(cfg_, delta);
            F_ = L.bottomRightCorner(n, n);
            if constexpr (Reset == CovarianceReset::Full)
                F_ = (covarianceResetJacobian<C, S>(cfg_, delta) * F_).eval(); // P <- J P J^T on the factor
            P_ = F_ * F_.transpose();
            return r;
        }

        UpdateResult<S> updateJoseph(const VecX& z, const MatX& H, const MatX& R, UpdateResult<S> r)
        {
            const int n = cfg_.dimension();
            const MatX PHt = P_ * H.transpose();
            const MatX Sm = H * PHt + R;
            const auto ldlt = Sm.ldlt();
            if (ldlt.info() != Eigen::Success || !ldlt.isPositive())
            {
                r.rejected = true;
                return r;
            }
            const MatX K = ldlt.solve(PHt.transpose()).transpose(); // P H^T S^-1

            r.applied = true;
            r.nis = z.dot(ldlt.solve(z));

            const VecX delta = K * z;
            x_ = x_.template retract<C>(cfg_, delta);

            const MatX IKH = MatX::Identity(n, n) - K * H;
            P_ = IKH * P_ * IKH.transpose() + K * R * K.transpose();
            if constexpr (Reset == CovarianceReset::Full)
            {
                const MatX J = covarianceResetJacobian<C, S>(cfg_, delta);
                P_ = (J * P_ * J.transpose()).eval();
            }
            symmetrise();
            return r;
        }

        void symmetrise() { P_ = S(0.5) * (P_ + P_.transpose()).eval(); }
    };

} // namespace Aetherion::Estimation

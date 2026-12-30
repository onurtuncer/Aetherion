// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// SE23.h
//
// The group of extended poses SE2(3): the navigation core of the estimator
// (sensor fusion step 5, doc/sensor_fusion.rst "State space").
//
//   X = [ R  v  p ]      R in SO(3) (body -> LCI), v, p in R^3 (LCI)
//       [ 0  1  0 ]
//       [ 0  0  1 ]
//
// Composition is matrix multiplication, X1 X2 = (R1 R2, R1 v2 + v1,
// R1 p2 + p1). A tangent vector is xi = (phi, nu, rho) in R^9, in that
// order (Blocks.h, NavCoreLayout), and
//
//   Exp(xi) = (Exp(phi), J_l(phi) nu, J_l(phi) rho)
//
// with the SO(3) exponential and left Jacobian of Math/Lie/SO3.h. Scalar
// templated: double for the reference filter, CppAD::AD<double> for
// Jacobians and the code generator; every branch goes through CondExp.
// The rotation is stored as a matrix only (no quaternion), so the type is
// plain enough to tape.
//
// The group lives in Aetherion::Math::Lie next to SO3 and SE3. It used to be declared in Aetherion::Estimation;
// the Estimation alias and its <Aetherion/Estimation/SE23.h> header were removed in v0.21.0.
// ------------------------------------------------------------------------------

#pragma once

#include <limits>
#include <optional>
#include <type_traits>

#include <Eigen/Dense>

#include <Aetherion/Config.h>
#if AETHERION_HAS_AD
#include <cppad/example/cppad_eigen.hpp> // Eigen NumTraits for CppAD::AD
#endif

#include <Aetherion/Math/Lie/SO3.h>
#include <Aetherion/Spatial/Skew.h>

namespace Aetherion::Math::Lie {

    template <class S>
    struct SE23
    {
        using Mat3 = Eigen::Matrix<S, 3, 3>;
        using Vec3 = Eigen::Matrix<S, 3, 1>;
        using Tangent = Eigen::Matrix<S, 9, 1>; ///< (phi, nu, rho)
        using Mat9 = Eigen::Matrix<S, 9, 9>;

        Mat3 R = Mat3::Identity(); ///< Attitude, body -> LCI
        Vec3 v = Vec3::Zero();     ///< Velocity in LCI [m/s]
        Vec3 p = Vec3::Zero();     ///< Position in LCI [m]

        SE23() = default;
        SE23(Mat3 R_in, Vec3 v_in, Vec3 p_in)
            : R(std::move(R_in))
            , v(std::move(v_in))
            , p(std::move(p_in))
        {}

        [[nodiscard]] static SE23 Identity() { return SE23{}; }

        /// X1 X2 = (R1 R2, R1 v2 + v1, R1 p2 + p1)
        friend SE23 operator*(const SE23& a, const SE23& b) { return SE23(a.R * b.R, a.R * b.v + a.v, a.R * b.p + a.p); }

        /// X^-1 = (R^T, -R^T v, -R^T p)
        [[nodiscard]] SE23 inverse() const
        {
            const Mat3 Rt = R.transpose();
            return SE23(Rt, -(Rt * v), -(Rt * p));
        }

        [[nodiscard]] static SE23 Exp(const Tangent& xi)
        {
            const Vec3 phi = xi.template segment<3>(0);
            const Mat3 J = SO3::LeftJacobian(phi);
            return SE23(SO3::Exp_R(phi), J * xi.template segment<3>(3), J * xi.template segment<3>(6));
        }

        /// Inverse of Exp: (Log(R), J_l(phi)^-1 v, J_l(phi)^-1 p). Intended for
        /// small group elements (errors); see SO3::Log_R for the theta = pi caveat.
        ///
        /// Domain (ADR-0003): X.R must be a rotation. For arithmetic scalars this is checked
        /// (SO3::IsRotation) and an invalid R gives a tangent of quiet NaN: loud, never a
        /// projected value, and no exception. For AD scalars the check would be a branch on a
        /// recorded value, so the unchecked SO3::Log_R is used and the tape and generated code
        /// are unchanged.
        [[nodiscard]] static Tangent Log(const SE23& X)
        {
            Vec3 phi;
            if constexpr (std::is_arithmetic_v<S>) {
                const std::optional<Vec3> checked = SO3::Log_R_checked<S>(X.R);
                if (!checked.has_value()) {
                    return Tangent::Constant(std::numeric_limits<S>::quiet_NaN());
                }
                phi = checked.value();
            } else {
                phi = SO3::Log_R(X.R);
            }
            const Mat3 Jinv = SO3::LeftJacobianInverse(phi);
            Tangent xi;
            xi.template segment<3>(0) = phi;
            xi.template segment<3>(3) = Jinv * X.v;
            xi.template segment<3>(6) = Jinv * X.p;
            return xi;
        }

        /// Adjoint, Ad_X xi^ = X xi^ X^-1:
        ///   [ R         0  0 ]
        ///   [ [v]x R    R  0 ]
        ///   [ [p]x R    0  R ]
        /// It maps left-invariant to right-invariant error coordinates,
        /// xi_R = Ad_Xhat xi_L (doc/sensor_fusion.rst "First-order equivalence").
        [[nodiscard]] static Mat9 Adjoint(const SE23& X)
        {
            Mat9 Ad = Mat9::Zero();
            Ad.template block<3, 3>(0, 0) = X.R;
            Ad.template block<3, 3>(3, 0) = Spatial::skew(X.v) * X.R;
            Ad.template block<3, 3>(3, 3) = X.R;
            Ad.template block<3, 3>(6, 0) = Spatial::skew(X.p) * X.R;
            Ad.template block<3, 3>(6, 6) = X.R;
            return Ad;
        }

        /// Left Jacobian of the group, J_l(xi) = sum_k ad_xi^k / (k+1)!, in closed form:
        ///   [ J        0  0 ]
        ///   [ Q(nu)    J  0 ]      J = SO3::LeftJacobian(phi),
        ///   [ Q(rho)   0  J ]      Q the SE(3) coupling block (Math::so3_Qcoeffs)
        /// so that Exp(xi + e) = Exp(J_l(xi) e) Exp(xi) to first order in e. The right
        /// Jacobian is J_r(xi) = LeftJacobian(-xi) (ADR-0003); there is no separate function.
        [[nodiscard]] static Mat9 LeftJacobian(const Tangent& xi)
        {
            const Vec3 phi = xi.template segment<3>(0);
            const S theta2 = phi.dot(phi);
            S A{}, B{}, C{}, q2{}, q3{};
            ::Aetherion::Math::so3_ABC(theta2, A, B, C);
            (void)A;
            ::Aetherion::Math::so3_Qcoeffs(theta2, B, C, q2, q3);

            const Mat3 W = Spatial::skew(phi);
            const auto coupling = [&](const Vec3& t) {
                const Mat3 V = Spatial::skew(t);
                const Mat3 WV = W * V;
                const Mat3 VW = V * W;
                const Mat3 WVW = WV * W;
                return Mat3(S(0.5) * V + C * (WV + VW + WVW) + q2 * (W * WV + VW * W - S(3) * WVW) + q3 * (WVW * W + W * WVW));
            };

            const Mat3 J = SO3::LeftJacobian(phi);
            Mat9 out = Mat9::Zero();
            out.template block<3, 3>(0, 0) = J;
            out.template block<3, 3>(3, 0) = coupling(xi.template segment<3>(3));
            out.template block<3, 3>(3, 3) = J;
            out.template block<3, 3>(6, 0) = coupling(xi.template segment<3>(6));
            out.template block<3, 3>(6, 6) = J;
            return out;
        }
    };

} // namespace Aetherion::Math::Lie

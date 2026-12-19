// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#pragma once

#include <Aetherion/Math/Scalar.h>
#include <Aetherion/Spatial/Skew.h>

#include <utility>

namespace Aetherion::Math::Lie {

    template <class Scalar>
    SE3<Scalar>::SE3(const Mat3& R_in, Vec3 p_in)
        : q(Eigen::Quaternion<Scalar>(R_in).normalized())
        , R(q.toRotationMatrix())
        , p(std::move(p_in))
    {
    }

    template <class Scalar>
    SE3<Scalar>::SE3(const Eigen::Quaternion<Scalar>& q_in, Vec3 p_in)
        : q(q_in.normalized())
        , R(q.toRotationMatrix())
        , p(std::move(p_in))
    {
    }

    template <class Scalar>
    SE3<Scalar> SE3<Scalar>::inverse() const
    {
        SE3 out;
        out.R = R.transpose();
        out.q = Eigen::Quaternion<Scalar>(out.R);
        out.q.normalize();
        out.p = -(out.R * p);
        return out;
    }

    template <class Scalar>
    typename SE3<Scalar>::Mat6 SE3<Scalar>::ad_matrix(const Tangent& xi)
    {
        const Vec3 w = xi.template head<3>();
        const Vec3 v = xi.template tail<3>();

        const Mat3 W = Spatial::skew(w);
        const Mat3 V = Spatial::skew(v);

        Mat6 A = Mat6::Zero();
        A.template block<3, 3>(0, 0) = W;
        A.template block<3, 3>(3, 0) = V;
        A.template block<3, 3>(3, 3) = W;
        return A;
    }

    template <class Scalar>
    SE3<Scalar> SE3<Scalar>::Exp(const Tangent& xi)
    {
        const Vec3 w = xi.template head<3>();
        const Vec3 v = xi.template tail<3>();
        const Mat3 Rexp = SO3::Exp_R(w);
        const Mat3 J = SO3::LeftJacobian(w);
        const Vec3 pexp = J * v;
        return SE3(Rexp, pexp);
    }

    template <class Scalar>
    typename SE3<Scalar>::Mat6 SE3<Scalar>::dexp_inv(const Tangent& x)
    {
        // J_l(x) = [[J, 0], [Q, J]] with J = SO3::LeftJacobian(w) and Q(w, v) from ODE::RKMK::Core::so3_Qcoeffs, so
        //   J_l(x)^-1 = [[J^-1, 0], [-J^-1 Q J^-1, J^-1]]
        // exactly, for every |w| (ADR-0003). The earlier series I - ad/2 + ad^2/12 - ad^4/720 stopped at ad^4
        // and lost accuracy for large arguments (residual 3e-3 at 1.6 rad).
        const Vec3 w = x.template head<3>();
        const Vec3 v = x.template tail<3>();

        const Mat3 W = Spatial::skew(w);
        const Mat3 V = Spatial::skew(v);

        const Scalar theta2 = w.squaredNorm();
        Scalar A{}, B{}, C{};
        ODE::RKMK::Core::so3_ABC(theta2, A, B, C);
        (void)A;
        Scalar q2{}, q3{};
        ODE::RKMK::Core::so3_Qcoeffs(theta2, B, C, q2, q3);

        const Mat3 WV = W * V;
        const Mat3 VW = V * W;
        const Mat3 WVW = WV * W;
        const Mat3 Q = Scalar(0.5) * V + C * (WV + VW + WVW) + q2 * (W * WV + VW * W - Scalar(3) * WVW) + q3 * (WVW * W + W * WVW);

        const Mat3 Jinv = SO3::LeftJacobianInverse(w);

        Mat6 out = Mat6::Zero();
        out.template block<3, 3>(0, 0) = Jinv;
        out.template block<3, 3>(3, 0) = -(Jinv * Q * Jinv);
        out.template block<3, 3>(3, 3) = Jinv;
        return out;
    }

} // namespace Aetherion::Math::Lie

// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// Charts.h
//
// ADR-0002: Jacobian chart declarations. A measurement Jacobian H and a
// covariance P are only meaningful together with the *charts* they are written
// in: which error the columns differentiate with respect to, and which
// innovation the rows describe. Both change with the error convention
// (Blocks.h, ErrorConvention):
//
//   columns   nav_core:  right-invariant -> (phi, nu, rho) resolved in LCI
//                        left-invariant  -> (phi, nu, rho) resolved in body
//             biases:    Euclidean and additive in both
//   rows      GNSS position / velocity: right-invariant -> innovation in LCI
//                                       left-invariant  -> innovation in body (R^T)
//             barometer: a scalar in metres, no frame
//
// This header declares those facts as constexpr tables, checked against the block
// and measurement libraries at compile time, and gives the maps between the two
// conventions:
//
//     xi_to      = errorMap(from, to)  xi_from       (exact: Ad_X, not a linearisation)
//     z_to       = innovationMap(...)  z_from        (R^T or R or I)
//     H_to       = T_{from->to} H_from  M_{to->from}
//     P_to       = M P_from M^T,   R_to = T R_from T^T
//
// The tables are NOT part of the configuration hash: they describe what each
// convention means, they do not select a filter. (BlockSpec::frame, which is
// hashed, records the right-invariant, default frame of nav_core.)
// ------------------------------------------------------------------------------
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

#include <Eigen/Dense>

#include <Aetherion/Estimation/Blocks.h>
#include <Aetherion/Estimation/Configuration.h>
#include <Aetherion/Math/SE23.h>

namespace Aetherion::Estimation {

    /// Axes in which the components of an error or an innovation are resolved.
    enum class ComponentFrame : std::uint8_t
    {
        None, ///< a scalar or a quantity with no axes
        Lci,  ///< launch-centred inertial navigation frame
        Body, ///< body axes
    };

    [[nodiscard]] constexpr std::string_view toString(ComponentFrame f)
    {
        switch (f)
        {
            case ComponentFrame::None:
                return "none";
            case ComponentFrame::Lci:
                return "LCI";
            case ComponentFrame::Body:
                return "body";
        }
        return "?";
    }

    enum class ChartKind : std::uint8_t
    {
        InvariantTangentSE23, ///< tangent vector (phi, nu, rho) of the invariant error on SE2(3)
        EuclideanAdditive,    ///< x - xhat
    };

    struct BlockChart
    {
        BlockId id;
        ChartKind kind;
        ComponentFrame right_invariant; ///< frame of the error components, right-invariant error
        ComponentFrame left_invariant;  ///< ... left-invariant error
    };

    struct MeasurementChart
    {
        MeasurementId id;
        ComponentFrame right_invariant; ///< frame of the innovation and of R, right-invariant filter
        ComponentFrame left_invariant;  ///< ... left-invariant filter
    };

    inline constexpr std::array<BlockChart, kBlockCount> kBlockCharts{ {
        { BlockId::NavCore, ChartKind::InvariantTangentSE23, ComponentFrame::Lci, ComponentFrame::Body },
        { BlockId::GyroBias, ChartKind::EuclideanAdditive, ComponentFrame::Body, ComponentFrame::Body },
        { BlockId::AccelBias, ChartKind::EuclideanAdditive, ComponentFrame::Body, ComponentFrame::Body },
        { BlockId::BaroBias, ChartKind::EuclideanAdditive, ComponentFrame::None, ComponentFrame::None },
        { BlockId::MagBias, ChartKind::EuclideanAdditive, ComponentFrame::Body, ComponentFrame::Body },
    } };

    inline constexpr std::array<MeasurementChart, kMeasurementCount> kMeasurementCharts{ {
        { MeasurementId::GnssPosition, ComponentFrame::Lci, ComponentFrame::Body },
        { MeasurementId::GnssVelocity, ComponentFrame::Lci, ComponentFrame::Body },
        { MeasurementId::Barometer, ComponentFrame::None, ComponentFrame::None },
        { MeasurementId::Magnetometer, ComponentFrame::Body, ComponentFrame::Body },
    } };

    [[nodiscard]] constexpr const BlockChart& blockChart(BlockId id)
    {
        return kBlockCharts[static_cast<std::size_t>(id)];
    }
    [[nodiscard]] constexpr const MeasurementChart& measurementChart(MeasurementId id)
    {
        return kMeasurementCharts[static_cast<std::size_t>(id)];
    }

    [[nodiscard]] constexpr ComponentFrame errorFrame(BlockId id, ErrorConvention c)
    {
        return c == ErrorConvention::RightInvariant ? blockChart(id).right_invariant : blockChart(id).left_invariant;
    }
    [[nodiscard]] constexpr ComponentFrame innovationFrame(MeasurementId id, ErrorConvention c)
    {
        return c == ErrorConvention::RightInvariant ? measurementChart(id).right_invariant
                                                    : measurementChart(id).left_invariant;
    }

    // The tables are indexed by id, like the libraries they describe, and agree with them.
    static_assert(
        [] {
            for (std::size_t i = 0; i < kBlockCount; ++i)
                if (static_cast<std::size_t>(kBlockCharts[i].id) != i)
                    return false;
            for (std::size_t i = 0; i < kMeasurementCount; ++i)
                if (static_cast<std::size_t>(kMeasurementCharts[i].id) != i)
                    return false;
            return true;
        }(),
        "kBlockCharts and kMeasurementCharts must be indexed by BlockId / MeasurementId");

    static_assert(
        [] {
            // Only the navigation core is a Lie-group chart; every other block is Euclidean.
            for (const BlockChart& b : kBlockCharts)
                if ((b.id == BlockId::NavCore) != (b.kind == ChartKind::InvariantTangentSE23))
                    return false;
            // A measurement's innovation has axes iff its dimension is 3 (vector in LCI/body).
            for (const MeasurementSpec& m : kMeasurementLibrary)
            {
                const MeasurementChart& c = measurementChart(m.id);
                if ((m.dim == 3) != (c.right_invariant != ComponentFrame::None))
                    return false;
                if ((m.dim == 3) != (c.left_invariant != ComponentFrame::None))
                    return false;
            }
            return true;
        }(),
        "chart declarations disagree with the block / measurement libraries");

    // -----------------------------------------------------------------------------
    // Maps between the two conventions
    // -----------------------------------------------------------------------------

    /// M with xi_to = M xi_from on the configuration's error vector: diag(Ad_X, I) for
    /// left -> right, its inverse for right -> left, identity for the same convention.
    /// Exact, not a first-order approximation (xi_R = Ad_X xi_L).
    template <class S>
    [[nodiscard]] Eigen::Matrix<S, Eigen::Dynamic, Eigen::Dynamic>
    errorMap(const Configuration& cfg, const Math::Lie::SE23<S>& X, ErrorConvention from, ErrorConvention to)
    {
        using MatX = Eigen::Matrix<S, Eigen::Dynamic, Eigen::Dynamic>;
        const int n = cfg.dimension();
        MatX M = MatX::Identity(n, n);
        if (from == to)
            return M;
        const int nav = cfg.offset(BlockId::NavCore);
        const auto Ad = Math::Lie::SE23<S>::Adjoint(X);
        if (from == ErrorConvention::LeftInvariant)
            M.template block<9, 9>(nav, nav) = Ad;
        else
            M.template block<9, 9>(nav, nav) = Ad.inverse();
        return M;
    }

    /// T with z_to = T z_from for measurement `id`, X the estimate (only R is used):
    /// R^T from LCI to body, R from body to LCI, the identity otherwise.
    template <class S>
    [[nodiscard]] Eigen::Matrix<S, Eigen::Dynamic, Eigen::Dynamic>
    innovationMap(MeasurementId id, const Math::Lie::SE23<S>& X, ErrorConvention from, ErrorConvention to)
    {
        using MatX = Eigen::Matrix<S, Eigen::Dynamic, Eigen::Dynamic>;
        const int m = measurementSpec(id).dim;
        MatX T = MatX::Identity(m, m);
        const ComponentFrame a = innovationFrame(id, from);
        const ComponentFrame b = innovationFrame(id, to);
        if (m == 3 && a == ComponentFrame::Lci && b == ComponentFrame::Body)
            T = X.R.transpose();
        else if (m == 3 && a == ComponentFrame::Body && b == ComponentFrame::Lci)
            T = X.R;
        return T;
    }

    /// H_to = T_{from->to} H_from M_{to->from}: a Jacobian written for convention `from`
    /// re-expressed in convention `to`.
    template <class S>
    [[nodiscard]] Eigen::Matrix<S, Eigen::Dynamic, Eigen::Dynamic>
    convertJacobian(const Configuration& cfg,
        MeasurementId id,
        const Math::Lie::SE23<S>& X,
        const Eigen::Matrix<S, Eigen::Dynamic, Eigen::Dynamic>& H_from,
        ErrorConvention from,
        ErrorConvention to)
    {
        return innovationMap<S>(id, X, from, to) * H_from * errorMap<S>(cfg, X, to, from);
    }

    /// P_to = M P_from M^T.
    template <class S>
    [[nodiscard]] Eigen::Matrix<S, Eigen::Dynamic, Eigen::Dynamic>
    convertCovariance(const Configuration& cfg,
        const Math::Lie::SE23<S>& X,
        const Eigen::Matrix<S, Eigen::Dynamic, Eigen::Dynamic>& P_from,
        ErrorConvention from,
        ErrorConvention to)
    {
        const auto M = errorMap<S>(cfg, X, from, to);
        return M * P_from * M.transpose();
    }

    /// R_to = T R_from T^T.
    template <class S>
    [[nodiscard]] Eigen::Matrix<S, Eigen::Dynamic, Eigen::Dynamic>
    convertMeasurementCovariance(MeasurementId id,
        const Math::Lie::SE23<S>& X,
        const Eigen::Matrix<S, Eigen::Dynamic, Eigen::Dynamic>& R_from,
        ErrorConvention from,
        ErrorConvention to)
    {
        const auto T = innovationMap<S>(id, X, from, to);
        return T * R_from * T.transpose();
    }

} // namespace Aetherion::Estimation

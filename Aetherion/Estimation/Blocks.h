// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// Blocks.h
//
// Block library of the estimator error state (sensor fusion step 2).
//
// The error state is composed from named blocks of fixed dimension, units,
// frame and process model. A vehicle configuration (Configuration.h) selects
// blocks at build time; their position in the error vector is fixed by the
// canonical rank below, never by the order a configuration lists them, so two
// configurations that share a block agree on its layout relative to the
// blocks before it.
//
// Filter form: invariant EKF on SE2(3) x R^n, navigation frame
// launch-centred inertial (LCI): origin at the launch point, axes equal to
// local NED at t0 and then frozen in inertial space. The error convention
// is left-invariant (ADR-0009); both conventions exist behind the
// ErrorConvention parameter of the process and measurement models. See
// doc/sensor_fusion.rst for the trade-off.
//
// The navigation core is one SE2(3) element X = (R, v, p), R body -> LCI,
// v and p in LCI. Its 9 error states are the tangent vector
// xi = (phi, nu, rho) of the invariant error, in that order: with the
// right-invariant eta = X * Xhat^-1, v - vhat = nu + [phi]x vhat to first
// order; with the left-invariant eta = Xhat^-1 * X, v - vhat = Rhat * nu
// (likewise rho). Bias blocks are Euclidean and additive.
// ------------------------------------------------------------------------------

#pragma once

#include <array>
#include <cstdint>
#include <string_view>

namespace Aetherion::Estimation {

    /// Which invariant error the filter linearises about (doc/sensor_fusion.rst,
    /// "Error convention"). With X the true and Xhat the estimated navigation
    /// core: left-invariant eta = Xhat^-1 X (body-frame error components),
    /// right-invariant eta = X Xhat^-1 (world-frame components). The choice is a
    /// template parameter of the models, so both filters exist; it is part of
    /// the configuration descriptor, so each has its own hash.
    enum class ErrorConvention : std::uint8_t
    {
        LeftInvariant,
        RightInvariant,
    };

    [[nodiscard]] constexpr std::string_view toString(ErrorConvention c)
    {
        switch (c)
        {
            case ErrorConvention::LeftInvariant:
                return "left-invariant";
            case ErrorConvention::RightInvariant:
                return "right-invariant";
        }
        return "?";
    }

    /// How the filter carries its covariance (doc/sensor_fusion.rst, "Square-root
    /// covariance"). Joseph: P itself, updated in Joseph form; fails for the
    /// right-invariant error in float32. SquareRoot: a factor S with P = S S^T,
    /// propagated by QR (time update) and the Kailath pre-array (measurement
    /// update); equivalent in conditioning to UD, and what makes the
    /// right-invariant filter usable in float32. Part of the configuration
    /// descriptor, so each form has its own hash.
    enum class CovarianceForm : std::uint8_t
    {
        Joseph,
        SquareRoot,
    };

    [[nodiscard]] constexpr std::string_view toString(CovarianceForm f)
    {
        switch (f)
        {
            case CovarianceForm::Joseph:
                return "joseph";
            case CovarianceForm::SquareRoot:
                return "square-root";
        }
        return "?";
    }

    /// What happens to the covariance when an update moves the estimate by delta (ADR-0009;
    /// doc/sensor_fusion.rst, "Covariance reset"). None: nothing, P keeps describing the error about
    /// the estimate before the correction. Full: P <- J P J^T with the group Jacobian of the
    /// retraction, all orders in delta; the right- and left-invariant filters are then the same
    /// filter in exact arithmetic. Named in the configuration descriptor only when it is not None.
    enum class CovarianceReset : std::uint8_t
    {
        None,
        Full,
    };

    [[nodiscard]] constexpr std::string_view toString(CovarianceReset r)
    {
        switch (r)
        {
            case CovarianceReset::None:
                return "none";
            case CovarianceReset::Full:
                return "full";
        }
        return "?";
    }

    /// How a GNSS position or velocity update is linearised (ADR-0010). SinglePass: once, at the
    /// estimate before the update, the textbook EKF. Relinearised: a second time, at the estimate the
    /// first pass gives, i.e. two passes of the Gauss-Newton iteration of an iterated EKF. A fix after
    /// a long outage moves the estimate so far that the first linearisation is not enough. Named in the
    /// configuration descriptor only when it is not SinglePass.
    enum class GnssUpdate : std::uint8_t
    {
        SinglePass,
        Relinearised,
    };

    [[nodiscard]] constexpr std::string_view toString(GnssUpdate u)
    {
        switch (u)
        {
            case GnssUpdate::SinglePass:
                return "single-pass";
            case GnssUpdate::Relinearised:
                return "relinearised";
        }
        return "?";
    }

    enum class BlockId : std::uint8_t
    {
        NavCore,   ///< SE2(3) attitude, velocity, position
        GyroBias,  ///< Gyroscope bias, body frame
        AccelBias, ///< Accelerometer bias, body frame
        BaroBias,  ///< Barometer bias in metres of pressure altitude
        MagBias,   ///< Magnetometer bias (residual hard iron and sensor offset), body frame
    };

    inline constexpr std::size_t kBlockCount = 5;

    enum class ProcessModelKind : std::uint8_t
    {
        Strapdown,  ///< IMU-driven SE2(3) kinematics in LCI
        RandomWalk, ///< x_dot = w, w white
    };

    struct BlockSpec
    {
        BlockId id;
        std::string_view name;  ///< Stable identifier; part of the configuration hash
        int dim;                ///< Error-state dimension
        std::string_view units; ///< Per-component units, comma-separated groups
        std::string_view frame; ///< Frame the components are resolved in
        ProcessModelKind process;
        int rank; ///< Canonical position; lower comes first
    };

    // Canonical block library. Rank order is the error-vector order; the
    // navigation core is always first. New blocks get a new rank and a new
    // name; an existing entry is never edited in place (it would silently
    // change every configuration hash that uses it -- which is the intent of
    // the hash, but should be a deliberate act, not a side effect).
    inline constexpr std::array<BlockSpec, kBlockCount> kBlockLibrary{ {
        { BlockId::NavCore, "nav_core", 9, "rad[3],m/s[3],m[3]", "LCI", ProcessModelKind::Strapdown, 0 },
        { BlockId::GyroBias, "gyro_bias", 3, "rad/s[3]", "body", ProcessModelKind::RandomWalk, 1 },
        { BlockId::AccelBias, "accel_bias", 3, "m/s^2[3]", "body", ProcessModelKind::RandomWalk, 2 },
        { BlockId::BaroBias, "baro_bias", 1, "m[1]", "none", ProcessModelKind::RandomWalk, 3 },
        { BlockId::MagBias, "mag_bias", 3, "uT[3]", "body", ProcessModelKind::RandomWalk, 4 },
    } };

    [[nodiscard]] constexpr const BlockSpec& blockSpec(BlockId id) { return kBlockLibrary[static_cast<std::size_t>(id)]; }

    [[nodiscard]] constexpr std::string_view toString(ProcessModelKind k)
    {
        switch (k)
        {
            case ProcessModelKind::Strapdown:
                return "strapdown";
            case ProcessModelKind::RandomWalk:
                return "random_walk";
        }
        return "?";
    }

    // Offsets inside the navigation core (tangent order phi, nu, rho).
    namespace NavCoreLayout {
        inline constexpr int kAttitude = 0; ///< phi, rad
        inline constexpr int kVelocity = 3; ///< nu,  m/s
        inline constexpr int kPosition = 6; ///< rho, m
    } // namespace NavCoreLayout

    // The library must be indexed by BlockId and listed in rank order; the
    // offset computation in Configuration.h relies on both.
    static_assert(
        [] {
            for (std::size_t i = 0; i < kBlockCount; ++i)
            {
                if (static_cast<std::size_t>(kBlockLibrary[i].id) != i)
                    return false;
                if (kBlockLibrary[i].rank != static_cast<int>(i))
                    return false;
            }
            return kBlockLibrary[0].id == BlockId::NavCore;
        }(),
        "kBlockLibrary must be indexed by BlockId, in rank order, nav_core first");

} // namespace Aetherion::Estimation

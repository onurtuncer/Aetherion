// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#pragma once

#include "Aetherion/Spatial/Wrench.h"
#include "Aetherion/Math/Lie/SE3.h"
#include <Aetherion/Coordinate/RotatingEarth.h>
#include <Aetherion/Environment/Atmosphere.h>
#include <Aetherion/Environment/WGS84.h>
#include <Aetherion/Environment/GeometricAltitude.h>
#include <Aetherion/Environment/detail/MathWrappers.h>
#include <Aetherion/FlightDynamics/Policies/PolicyConcepts.h>
#include <Aetherion/ODE/RKMK/Core/TapeParameters.h>
#include <Aetherion/Environment/WindModels.h>

namespace Aetherion::FlightDynamics {

    /// @brief Aerodynamic policy that returns a zero wrench (no aerodynamic forces).
    ///
    /// Models a dragless, liftless body (e.g. vacuum trajectory or baseline case).
    /// Satisfies @c AeroPolicy; the compiler optimises the zero addition away entirely.
    struct ZeroAeroPolicy
    {
        template <class S>
        Spatial::Wrench<S>
        operator()(const Math::Lie::SE3<S>&,
            const Eigen::Matrix<S, 6, 1>&,
            S, S) const
        {
            Spatial::Wrench<S> w{};
            w.f.setZero();
            return w;
        }

        /// @brief Tape parameters (ODE/RKMK/Core/TapeParameters.h): none.
        template <class Visitor>
        void forEachTapeParameter(const Visitor& /*visit*/) const noexcept
        {}

        [[nodiscard]] static bool tapeConstantsIdentical(const ZeroAeroPolicy& /*other*/) noexcept { return true; }
    };

    static_assert(AeroPolicy<ZeroAeroPolicy>);

    /// @brief Aerodynamic policy for a sphere: pure drag, no lift, no moments.
    ///
    /// Computes the drag force in the body frame using:
    /// @f[ \mathbf{F}_\mathrm{drag} = -\tfrac{1}{2}\,\rho(h)\,C_D\,S_\mathrm{ref}\,
    ///     |\mathbf{v}_B|\,\mathbf{v}_B @f]
    /// where @f$\mathbf{v}_B = \nu_B^{3:5}@f$ is the body-frame linear velocity and
    /// @f$\rho(h)@f$ is the US 1976 atmospheric density at geocentric altitude
    /// @f$h \approx |\mathbf{r}_\mathrm{ECI}| - R_e@f$.
    ///
    /// Satisfies @c AeroPolicy (works for both @c double and @c CppAD::AD\<double\>).
    struct DragOnlyAeroPolicy
    {
        double CD{ 0.0 };    ///< Drag coefficient [-].
        double S_ref{ 0.0 }; ///< Reference area [m²].

        DragOnlyAeroPolicy() = default;
        DragOnlyAeroPolicy(double cd, double s_ref)
            : CD(cd)
            , S_ref(s_ref)
        {}

        template <class S>
        Spatial::Wrench<S>
        operator()(const Math::Lie::SE3<S>& g,
            const Eigen::Matrix<S, 6, 1>& nu_B,
            S /*mass*/, S /*t*/) const
        {
            using Environment::detail::SquareRoot;

            // ECI-relative body-frame linear velocity (includes Earth rotation)
            const Eigen::Matrix<S, 3, 1> v_B = nu_B.template tail<3>();

            // Earth surface velocity at r_ECI expressed in the body frame:
            //   v_surface_body = R^T * (omega_E x r_ECI)
            // Subtracting this gives the atmosphere-relative (aerodynamic) airspeed.
            constexpr double kOmegaE = Environment::WGS84::kRotationRate_rad_s;
            const auto ws = Coordinate::EarthSurfaceVelocity<S>(g.p);
            const Eigen::Matrix<S, 3, 1> v_surface_body =
                g.R.transpose() * Eigen::Matrix<S, 3, 1>(ws[0], ws[1], ws[2]);
            const Eigen::Matrix<S, 3, 1> v_rel = v_B - v_surface_body;

            // Geometric altitude above the WGS-84 ellipsoid. |r| - a (the equatorial
            // radius) is only right on the equator: at 36 deg latitude it is 7.3 km low.
            const S alt = Environment::GeometricAltitude_m(g.p);

            // US 1976 atmospheric density at altitude
            const S rho = Environment::US1976Atmosphere(alt).rho;

            // Speed — AD-safe sqrt: avoids undefined derivative at v=0
            const S v2 = v_rel.squaredNorm();
            const S v_safe = SquareRoot(v2 + S(1.0e-30));

            // F_drag = −½ ρ CD S_ref |v_rel| v_rel  (body frame, opposes airspeed)
            const S k = S(0.5) * rho * S(CD) * S(S_ref) * v_safe;

            Spatial::Wrench<S> w{};
            w.f.setZero();
            w.f.template tail<3>() = -k * v_rel;
            return w;
        }

        /// @brief Tape parameters (ODE/RKMK/Core/TapeParameters.h): none.
        template <class Visitor>
        void forEachTapeParameter(const Visitor& /*visit*/) const noexcept
        {}

        /// @brief True when @p other has the same constants, bit for bit.
        [[nodiscard]] bool tapeConstantsIdentical(const DragOnlyAeroPolicy& other) const noexcept
        {
            using ODE::RKMK::Core::BitIdentical;
            return BitIdentical(CD, other.CD) &&
                   BitIdentical(S_ref, other.S_ref);
        }
    };

    static_assert(AeroPolicy<DragOnlyAeroPolicy>);

    /// @brief Aerodynamic policy for an asymmetric rigid body with drag and
    ///        rotary damping moments (no lift or cross-coupling terms).
    ///
    /// Computes:
    ///   - **Drag force**:   @f$ \mathbf{F} = -\tfrac{1}{2}\rho\,C_D\,S\,|v_\text{rel}|\,v_\text{rel} @f$
    ///   - **Roll  moment**: @f$ L = \tfrac{1}{4}\rho\,|V|\,S\,b^2\,C_{lp}\,p @f$
    ///   - **Pitch moment**: @f$ M = \tfrac{1}{4}\rho\,|V|\,S\,\bar{c}^2\,C_{mq}\,q @f$
    ///   - **Yaw   moment**: @f$ N = \tfrac{1}{4}\rho\,|V|\,S\,b^2\,C_{nr}\,r @f$
    ///
    /// All quantities in SI (m, kg, s, rad).  Reference lengths @p b and @p cbar
    /// follow the standard non-dimensional rate convention:
    ///   @f$ \hat{p} = pb/(2V),\; \hat{q} = q\bar{c}/(2V),\; \hat{r} = rb/(2V) @f$
    ///
    /// Uses atmosphere-relative airspeed for both drag and moment scaling,
    /// consistent with @c DragOnlyAeroPolicy.  AD-safe for use with CppAD.
    ///
    /// Satisfies @c AeroPolicy.
    struct BrickDampingAeroPolicy
    {
        double CD{ 0.0 };   ///< Drag coefficient [-].
        double S{ 0.0 };    ///< Reference area [m²].
        double b{ 0.0 };    ///< Span reference length [m] (roll and yaw scaling).
        double cbar{ 0.0 }; ///< Chord reference length [m] (pitch scaling).
        double Clp{ 0.0 };  ///< Roll damping derivative @f$C_{l_p}@f$ [-].
        double Cmq{ 0.0 };  ///< Pitch damping derivative @f$C_{m_q}@f$ [-].
        double Cnr{ 0.0 };  ///< Yaw damping derivative @f$C_{n_r}@f$ [-].

        BrickDampingAeroPolicy() = default;
        BrickDampingAeroPolicy(double cd, double s, double b_,
            double cbar_, double clp, double cmq, double cnr)
            : CD(cd)
            , S(s)
            , b(b_)
            , cbar(cbar_)
            , Clp(clp)
            , Cmq(cmq)
            , Cnr(cnr)
        {}

        template <class Sc>
        Spatial::Wrench<Sc>
        operator()(const Math::Lie::SE3<Sc>& g,
            const Eigen::Matrix<Sc, 6, 1>& nu_B,
            Sc /*mass*/, Sc /*t*/) const
        {
            using Environment::detail::SquareRoot;

            // Body angular rates (ECI-relative; Earth-rate correction ~0.015%, neglected)
            const Eigen::Matrix<Sc, 3, 1> omega_B = nu_B.template head<3>();

            // Atmosphere-relative linear velocity (same as DragOnlyAeroPolicy)
            const Eigen::Matrix<Sc, 3, 1> v_B = nu_B.template tail<3>();
            constexpr double kOmegaE = Environment::WGS84::kRotationRate_rad_s;
            const auto ws = Coordinate::EarthSurfaceVelocity<Sc>(g.p);
            const Eigen::Matrix<Sc, 3, 1> v_surface =
                g.R.transpose() * Eigen::Matrix<Sc, 3, 1>(ws[0], ws[1], ws[2]);
            const Eigen::Matrix<Sc, 3, 1> v_rel = v_B - v_surface;

            // Geometric altitude above the WGS-84 ellipsoid and US 1976 density
            const Sc alt = Environment::GeometricAltitude_m(g.p);
            const Sc rho = Environment::US1976Atmosphere(alt).rho;

            // True airspeed — AD-safe sqrt
            const Sc v2 = v_rel.squaredNorm();
            const Sc v_safe = SquareRoot(v2 + Sc(1.0e-30));

            // Drag force: −½ ρ CD S |v_rel| v_rel
            const Sc k_drag = Sc(0.5) * rho * Sc(CD) * Sc(S) * v_safe;

            // Damping moments: ¼ ρ |V| S (ref_len²) C_xrate * rate
            const Sc k_mom = Sc(0.25) * rho * v_safe * Sc(S);
            const Sc b2 = Sc(b * b);
            const Sc cb2 = Sc(cbar * cbar);

            Spatial::Wrench<Sc> w{};
            w.f.setZero();
            // Moments (head<3>): [L, M, N]
            w.f(0) = k_mom * b2 * Sc(Clp) * omega_B(0);
            w.f(1) = k_mom * cb2 * Sc(Cmq) * omega_B(1);
            w.f(2) = k_mom * b2 * Sc(Cnr) * omega_B(2);
            // Force (tail<3>)
            w.f.template tail<3>() = -k_drag * v_rel;
            return w;
        }

        /// @brief Tape parameters (ODE/RKMK/Core/TapeParameters.h): none.
        template <class Visitor>
        void forEachTapeParameter(const Visitor& /*visit*/) const noexcept
        {}

        /// @brief True when @p other has the same constants, bit for bit.
        [[nodiscard]] bool tapeConstantsIdentical(const BrickDampingAeroPolicy& other) const noexcept
        {
            using ODE::RKMK::Core::BitIdentical;
            return BitIdentical(CD, other.CD) &&
                   BitIdentical(S, other.S) &&
                   BitIdentical(b, other.b) &&
                   BitIdentical(cbar, other.cbar) &&
                   BitIdentical(Clp, other.Clp) &&
                   BitIdentical(Cmq, other.Cmq) &&
                   BitIdentical(Cnr, other.Cnr);
        }
    };

    static_assert(AeroPolicy<BrickDampingAeroPolicy>);

    /// @brief Aerodynamic drag policy for a sphere in a constant steady wind.
    ///
    /// Extends @c DragOnlyAeroPolicy by subtracting the ambient wind velocity
    /// (in addition to the Earth surface velocity) from the body-frame velocity
    /// before computing drag.  The wind is specified as a constant vector in the
    /// ECEF frame; it is rotated to ECI at each call using the current ERA
    /// @f$ \theta_{ERA} = \omega_E \, t @f$.
    ///
    /// Drag force:
    /// @f[ \mathbf{F} = -\tfrac{1}{2}\rho\,C_D\,S_\text{ref}\,
    ///     |\mathbf{v}_\text{rel}|\,\mathbf{v}_\text{rel} @f]
    /// where
    /// @f$ \mathbf{v}_\text{rel} = \mathbf{v}_B
    ///     - \mathbf{v}_\text{surface,body}
    ///     - \mathbf{v}_\text{wind,body} @f$.
    ///
    /// Satisfies @c AeroPolicy.
    struct SteadyWindDragPolicy
    {
        double CD{ 0.0 };    ///< Drag coefficient [-].
        double S_ref{ 0.0 }; ///< Reference area [m²].
        /// Wind velocity in ECEF frame [m/s].
        double v_wind_ecef_x{ 0.0 };
        double v_wind_ecef_y{ 0.0 };
        double v_wind_ecef_z{ 0.0 };

        SteadyWindDragPolicy() = default;
        SteadyWindDragPolicy(double cd, double s_ref,
            double wx, double wy, double wz)
            : CD(cd)
            , S_ref(s_ref)
            , v_wind_ecef_x(wx)
            , v_wind_ecef_y(wy)
            , v_wind_ecef_z(wz)
        {}

        template <class S>
        Spatial::Wrench<S>
        operator()(const Math::Lie::SE3<S>& g,
            const Eigen::Matrix<S, 6, 1>& nu_B,
            S /*mass*/, S t) const
        {
            using Environment::detail::SquareRoot;
            using Environment::detail::Sine;
            using Environment::detail::Cosine;

            // ── Earth surface velocity in body frame ──────────────────────
            constexpr double kOmegaE = Environment::WGS84::kRotationRate_rad_s;
            const auto ws = Coordinate::EarthSurfaceVelocity<S>(g.p);
            const Eigen::Matrix<S, 3, 1> v_surface_body =
                g.R.transpose() * Eigen::Matrix<S, 3, 1>(ws[0], ws[1], ws[2]);

            // ── Steady wind: ECEF → ECI (rotate by +θ_ERA around z) ──────
            const S theta = S(kOmegaE) * t;
            const S ct = Cosine(theta);
            const S st = Sine(theta);
            const Eigen::Matrix<S, 3, 1> v_wind_eci(
                ct * S(v_wind_ecef_x) - st * S(v_wind_ecef_y),
                st * S(v_wind_ecef_x) + ct * S(v_wind_ecef_y),
                S(v_wind_ecef_z));
            const Eigen::Matrix<S, 3, 1> v_wind_body =
                g.R.transpose() * v_wind_eci;

            // ── Atmosphere-relative velocity ──────────────────────────────
            const Eigen::Matrix<S, 3, 1> v_B = nu_B.template tail<3>();
            const Eigen::Matrix<S, 3, 1> v_rel = v_B - v_surface_body - v_wind_body;

            // ── Altitude, density, drag ───────────────────────────────────
            const S alt = Environment::GeometricAltitude_m(g.p);
            const S rho = Environment::US1976Atmosphere(alt).rho;
            const S v2 = v_rel.squaredNorm();
            const S v_safe = SquareRoot(v2 + S(1.0e-30));
            const S k = S(0.5) * rho * S(CD) * S(S_ref) * v_safe;

            Spatial::Wrench<S> w{};
            w.f.setZero();
            w.f.template tail<3>() = -k * v_rel;
            return w;
        }
    };

    static_assert(AeroPolicy<SteadyWindDragPolicy>);

    /// @brief General drag policy that supports any pluggable wind model.
    ///
    /// Combines atmosphere-relative drag with an arbitrary @c WindModel:
    /// @f[
    ///   \mathbf{v}_\text{rel} = \mathbf{v}_B
    ///     - \underbrace{R^T(\omega_E \times r_\text{ECI})}_\text{Earth surface}
    ///     - \underbrace{R^T R_\text{ECEF\to ECI}(t)\,\mathbf{v}_\text{wind,ECEF}(h,t)}_\text{wind}
    /// @f]
    ///
    /// The wind velocity is obtained from the WindModel via
    /// @c WindModel::velocity_ecef(h, t), which may depend on altitude, time,
    /// or any other quantity.  Concrete models: @c ZeroWind, @c ConstantECEFWind,
    /// @c LinearWindShear (all in WindModels.h).
    ///
    /// @tparam Wind  A type satisfying the @c WindModel concept.
    /// Satisfies @c AeroPolicy.
    template <class Wind>
    struct WindAwareDragPolicy
    {
        static_assert(Environment::is_wind_model_v<Wind>,
            "Wind must be a registered WindModel (specialise Environment::is_wind_model<Wind>).");
        double CD{ 0.0 };    ///< Drag coefficient [-].
        double S_ref{ 0.0 }; ///< Reference area [m²].
        Wind wind{};         ///< Wind model instance.

        WindAwareDragPolicy() = default;
        WindAwareDragPolicy(double cd, double s_ref, Wind w)
            : CD(cd)
            , S_ref(s_ref)
            , wind(std::move(w))
        {}

        template <class S>
        Spatial::Wrench<S>
        operator()(const Math::Lie::SE3<S>& g,
            const Eigen::Matrix<S, 6, 1>& nu_B,
            S /*mass*/, S t) const
        {
            using Environment::detail::SquareRoot;
            using Environment::detail::Sine;
            using Environment::detail::Cosine;

            // ── Earth surface velocity in body frame ──────────────────────
            constexpr double kOmegaE = Environment::WGS84::kRotationRate_rad_s;
            const auto ws = Coordinate::EarthSurfaceVelocity<S>(g.p);
            const Eigen::Matrix<S, 3, 1> v_surface_body =
                g.R.transpose() * Eigen::Matrix<S, 3, 1>(ws[0], ws[1], ws[2]);

            // ── Geometric altitude above the WGS-84 ellipsoid ─────────────
            const S h = Environment::GeometricAltitude_m(g.p);

            // ── Wind in ECI from model (model receives full ECI position) ─
            // The model is responsible for ECEF→ECI rotation if it works in
            // ECEF internally.  For models that return an ECEF vector
            // independently (ZeroWind, ConstantECEFWind, LinearWindShear),
            // velocity_ecef returns the ECEF wind and we rotate it here.
            // GeodesicCallbackWind returns ECI directly.
            //
            // Convention: all built-in models return ECEF; we apply ERA here.
            const Eigen::Matrix<S, 3, 1> v_wind_ecef = wind.template velocity_ecef<S>(g.p, t);
            const S theta = S(kOmegaE) * t;
            const S ct = Cosine(theta), st = Sine(theta);
            const Eigen::Matrix<S, 3, 1> v_wind_eci(
                ct * v_wind_ecef(0) - st * v_wind_ecef(1),
                st * v_wind_ecef(0) + ct * v_wind_ecef(1),
                v_wind_ecef(2));
            const Eigen::Matrix<S, 3, 1> v_wind_body = g.R.transpose() * v_wind_eci;

            // ── Atmosphere-relative velocity and drag ─────────────────────
            const Eigen::Matrix<S, 3, 1> v_B = nu_B.template tail<3>();
            const Eigen::Matrix<S, 3, 1> v_rel = v_B - v_surface_body - v_wind_body;
            const S rho = Environment::US1976Atmosphere(h).rho;
            const S v_safe = SquareRoot(v_rel.squaredNorm() + S(1.0e-30));
            const S k = S(0.5) * rho * S(CD) * S(S_ref) * v_safe;

            Spatial::Wrench<S> w{};
            w.f.setZero();
            w.f.template tail<3>() = -k * v_rel;
            return w;
        }
    };

    // AeroPolicy static_asserts for WindAwareDragPolicy are in test_WindModels.cpp

} // namespace Aetherion::FlightDynamics
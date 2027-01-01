// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// SpaceGravityPolicies.h -- gravity for orbital flight (ADR-0019): the field of
// the rotating Earth in spherical harmonics, the gravity-gradient torque, and
// the Sun and the Moon.
// ------------------------------------------------------------------------------

#pragma once

#include <Aetherion/Environment/EarthOrientation.h>
#include <Aetherion/Environment/Ephemeris.h>
#include <Aetherion/Environment/SphericalHarmonicGravity.h>
#include <Aetherion/Environment/WGS84.h>
#include <Aetherion/FlightDynamics/Policies/PolicyConcepts.h>
#include <Aetherion/Math/Lie/SE3.h>
#include <Aetherion/ODE/RKMK/Core/TapeParameters.h>
#include <Aetherion/Spatial/Wrench.h>

#include <Eigen/Dense>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

namespace Aetherion::FlightDynamics {

    /// @brief Orientation of a uniformly rotating body against the inertial axes.
    ///
    /// r_fixed = Rz(angle0 + rate t) * poleFromInertial * r_inertial, with Rz the
    /// rotation of the axes about the pole. The defaults are those of the
    /// atmospheric models (Policies/AirRelative.h): ECEF and ECI coincide at t = 0
    /// and share the polar axis.
    struct BodyOrientation
    {
        double angle0_rad{ 0.0 }; ///< Rotation angle at t = 0.
        double rate_rad_s{ Environment::WGS84::kRotationRate_rad_s };
        /// Precession and nutation of the epoch, for inertial axes that are not
        /// those of the pole of date (J2000, GCRF). Held fixed over a run.
        Eigen::Matrix3d poleFromInertial{ Eigen::Matrix3d::Identity() };
        /// Polar motion, from the axis of rotation to the axis of the map. Held fixed too.
        Eigen::Matrix3d fixedFromPole{ Eigen::Matrix3d::Identity() };

        /// @brief The Earth in J2000 axes, with t = 0 at @p utc (Environment::ComputeEarthOrientation).
        [[nodiscard]] static BodyOrientation Earth(std::chrono::sys_time<std::chrono::milliseconds> utc, int taiMinusUtc,
            const Environment::EarthOrientationParameters& observed = {})
        {
            const auto e = Environment::ComputeEarthOrientation(utc, taiMinusUtc, observed);
            return { .angle0_rad = e.angle_rad,
                .rate_rad_s = e.rate_rad_s,
                .poleFromInertial = e.poleFromInertial,
                .fixedFromPole = e.fixedFromPole };
        }

        /// @brief The matrix that takes inertial to body-fixed components at @p t [s].
        template <class S>
        [[nodiscard]] Eigen::Matrix<S, 3, 3> fixedFromInertial(const S& t) const
        {
            using std::cos;
            using std::sin;
            const S angle = angle0_rad + (rate_rad_s * t);
            const S c = cos(angle), s = sin(angle);
            Eigen::Matrix<S, 3, 3> Rz;
            Rz << c, s, S(0.0), -s, c, S(0.0), S(0.0), S(0.0), S(1.0);
            Eigen::Matrix<S, 3, 3> turned = Rz * poleFromInertial.template cast<S>();
            if (fixedFromPole == Eigen::Matrix3d::Identity()) return turned;
            return fixedFromPole.template cast<S>() * turned;
        }

        [[nodiscard]] bool identical(const BodyOrientation& other) const noexcept
        {
            using ODE::RKMK::Core::BitIdentical;
            return BitIdentical(angle0_rad, other.angle0_rad) && BitIdentical(rate_rad_s, other.rate_rad_s) &&
                   BitIdentical(poleFromInertial, other.poleFromInertial) &&
                   BitIdentical(fixedFromPole, other.fixedFromPole);
        }
    };

    /// @brief Gravity of a rotating body in spherical harmonics.
    ///
    /// The pose is inertial (ECI). The wrench is at the centre of mass, in body
    /// axes, moment zero. The field is shared, not copied.
    class SphericalHarmonicGravityPolicy
    {
    public:
        explicit SphericalHarmonicGravityPolicy(std::shared_ptr<const Environment::SphericalHarmonicField> field,
            BodyOrientation orientation = {})
            : m_field(std::move(field))
            , m_orientation(std::move(orientation))
        {
            if (!m_field) throw std::invalid_argument("SphericalHarmonicGravityPolicy: no field");
        }

        [[nodiscard]] const Environment::SphericalHarmonicField& field() const noexcept { return *m_field; }
        [[nodiscard]] const BodyOrientation& orientation() const noexcept { return m_orientation; }

        template <class S>
        Spatial::Wrench<S> operator()(const Math::Lie::SE3<S>& g, S mass, S t) const
        {
            const Eigen::Matrix<S, 3, 3> toFixed = m_orientation.fixedFromInertial(t);
            const Eigen::Matrix<S, 3, 1> r = toFixed * g.p;
            const Environment::Vec3<S> a = m_field->acceleration(Environment::Vec3<S>{ r(0), r(1), r(2) });
            const Eigen::Matrix<S, 3, 1> a_fixed(a[0], a[1], a[2]);

            Spatial::Wrench<S> w{};
            w.f.setZero();
            w.f.template tail<3>() = g.R.transpose() * (toFixed.transpose() * a_fixed) * mass;
            return w;
        }

        /// @brief Tape parameters: none, the field and its rotation are constants of a tape.
        template <class Visitor>
        void forEachTapeParameter(const Visitor& /*visit*/) const noexcept
        {}

        [[nodiscard]] bool tapeConstantsIdentical(const SphericalHarmonicGravityPolicy& other) const noexcept
        {
            return m_field == other.m_field && m_orientation.identical(other.m_orientation);
        }

    private:
        std::shared_ptr<const Environment::SphericalHarmonicField> m_field;
        BodyOrientation m_orientation;
    };

    static_assert(GravityPolicy<SphericalHarmonicGravityPolicy>);

    /// @brief Adds the gravity-gradient torque to another gravity policy.
    ///
    /// @f$ \boldsymbol\tau_B = \frac{3\mu}{r^5}\,\mathbf r_B\times(\mathbf I\,\mathbf r_B) @f$,
    /// with the inertia about the centre of mass in body axes. This is the torque
    /// of a point-mass Earth; that of J2 is smaller by about J2 (a/r)^2, 1e-3.
    template <GravityPolicy Base>
    struct WithGravityGradient
    {
        Base base;
        Eigen::Matrix3d inertia_kg_m2; ///< About the centre of mass, body axes.
        double mu{ Environment::WGS84::kGM_m3_s2 };

        template <class S>
        Spatial::Wrench<S> operator()(const Math::Lie::SE3<S>& g, S mass, S t) const
        {
            Spatial::Wrench<S> w = GravityWrench(base, g, mass, t);
            const Eigen::Matrix<S, 3, 1> r = g.R.transpose() * g.p;
            const S r2 = r.squaredNorm();
            using std::sqrt;
            const S k = S(3.0 * mu) / (r2 * r2 * sqrt(r2));
            const Eigen::Matrix<S, 3, 1> Ir = inertia_kg_m2.template cast<S>() * r;
            w.f.template head<3>() += k * r.cross(Ir);
            return w;
        }

        template <class Visitor>
        // NOLINTNEXTLINE(cppcoreguidelines-missing-std-forward): the base gets the same visitor as an lvalue.
        void forEachTapeParameter(Visitor&& visit) const
            requires ODE::RKMK::Core::TapeParameterised<Base>
        {
            base.forEachTapeParameter(visit);
        }

        [[nodiscard]] bool tapeConstantsIdentical(const WithGravityGradient& other) const
            requires ODE::RKMK::Core::TapeParameterised<Base>
        {
            using ODE::RKMK::Core::BitIdentical;
            return BitIdentical(inertia_kg_m2, other.inertia_kg_m2) && BitIdentical(mu, other.mu) &&
                   base.tapeConstantsIdentical(other.base);
        }
    };

    /// @brief A body that disturbs an orbit: where it is, and its attraction.
    struct ThirdBody
    {
        std::shared_ptr<const Environment::EphemerisArc> path;
        double mu_m3_s2{ 0.0 };
    };

    /// @brief Adds the attraction of other bodies to another gravity policy.
    ///
    /// The inertial axes of the run must be those of the ephemeris, J2000 for the
    /// JPL ones. The force is at the centre of mass; the torque of the bodies is
    /// left out.
    template <GravityPolicy Base>
    struct WithThirdBodies
    {
        Base base;
        std::vector<ThirdBody> bodies;
        double epoch_s{ 0.0 }; ///< Ephemeris time of t = 0 (Environment::EphemerisTime).

        template <class S>
        Spatial::Wrench<S> operator()(const Math::Lie::SE3<S>& g, S mass, S t) const
        {
            Spatial::Wrench<S> w = GravityWrench(base, g, mass, t);
            const Environment::Vec3<S> r{ g.p(0), g.p(1), g.p(2) };
            Eigen::Matrix<S, 3, 1> sum = Eigen::Matrix<S, 3, 1>::Zero();
            for (const auto& body : bodies) {
                const auto a = Environment::ThirdBodyGravity(r, body.path->position(epoch_s, t), body.mu_m3_s2);
                sum += Eigen::Matrix<S, 3, 1>(a[0], a[1], a[2]);
            }
            w.f.template tail<3>() += g.R.transpose() * sum * mass;
            return w;
        }

        template <class Visitor>
        // NOLINTNEXTLINE(cppcoreguidelines-missing-std-forward): the base gets the same visitor as an lvalue.
        void forEachTapeParameter(Visitor&& visit) const
            requires ODE::RKMK::Core::TapeParameterised<Base>
        {
            base.forEachTapeParameter(visit);
        }

        [[nodiscard]] bool tapeConstantsIdentical(const WithThirdBodies& other) const
            requires ODE::RKMK::Core::TapeParameterised<Base>
        {
            using ODE::RKMK::Core::BitIdentical;
            return BitIdentical(epoch_s, other.epoch_s) && base.tapeConstantsIdentical(other.base) &&
                   std::ranges::equal(bodies, other.bodies, [](const ThirdBody& a, const ThirdBody& b) {
                       return a.path == b.path && BitIdentical(a.mu_m3_s2, b.mu_m3_s2);
                   });
        }
    };

} // namespace Aetherion::FlightDynamics

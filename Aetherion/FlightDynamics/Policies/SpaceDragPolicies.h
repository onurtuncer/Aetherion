// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// SpaceDragPolicies.h -- drag in orbit (ADR-0020), and from orbit to the ground
// (ADR-0022).
// ------------------------------------------------------------------------------

#pragma once

#include <Aetherion/Environment/GroundToSpaceAtmosphere.h>
#include <Aetherion/Environment/Thermosphere.h>
#include <Aetherion/Environment/detail/MathWrappers.h>
#include <Aetherion/FlightDynamics/Policies/PolicyConcepts.h>
#include <Aetherion/FlightDynamics/Policies/SpaceGravityPolicies.h> // BodyOrientation
#include <Aetherion/ODE/RKMK/Core/TapeParameters.h>

#include <Eigen/Dense>

#include <memory>
#include <stdexcept>
#include <utility>

namespace Aetherion::FlightDynamics {

    /// @brief Drag with a constant coefficient, against air that turns with the Earth.
    ///
    /// ThermosphereDragPolicy is for orbits and throws below 90 km. GroundToSpaceDragPolicy
    /// is for launch and reentry.
    ///
    /// The pose is inertial. The force acts at one fixed point of the body, the
    /// centre of pressure, with the density and the velocity of that point. The
    /// wrench is about the body origin, as the equations of motion need it.
    /// @tparam Air  Has evaluate(ecef, t), which gives density_kg_m3.
    template <class Air>
    class AirDragPolicy
    {
    public:
        /// @param air          With its t = 0 at that of the run.
        /// @param cd           Drag coefficient, about 2.2 for a compact satellite.
        /// @param area_m2      Area it refers to.
        /// @param orientation  The Earth, as in the gravity policy of the run.
        /// @param point_m      Centre of pressure from the body origin, body axes [m].
        AirDragPolicy(std::shared_ptr<const Air> air, double cd, double area_m2,
            BodyOrientation orientation, Eigen::Vector3d point_m = Eigen::Vector3d::Zero())
            : m_air(std::move(air))
            , m_cdA(cd * area_m2)
            , m_orientation(std::move(orientation))
            , m_point(std::move(point_m))
        {
            if (!m_air) throw std::invalid_argument("AirDragPolicy: no atmosphere");
        }

        template <class S>
        Spatial::Wrench<S> operator()(const Math::Lie::SE3<S>& g, const Eigen::Matrix<S, 6, 1>& nu_B, S /*mass*/, S t) const
        {
            const Eigen::Matrix<S, 3, 1> point = m_point.template cast<S>();
            const Eigen::Matrix<S, 3, 1> at = g.p + (g.R * point);
            const Eigen::Matrix<S, 3, 1> fixed = m_orientation.fixedFromInertial(t) * at;
            const S rho = m_air->evaluate(Environment::Vec3<S>{ fixed(0), fixed(1), fixed(2) }, t).density_kg_m3;

            const Eigen::Matrix<S, 3, 1> spin =
                (m_orientation.rate_rad_s * m_orientation.poleFromInertial.row(2).transpose()).template cast<S>();
            const Eigen::Matrix<S, 3, 1> w_B = nu_B.template head<3>();
            const Eigen::Matrix<S, 3, 1> v = nu_B.template tail<3>() + w_B.cross(point) - (g.R.transpose() * spin.cross(at));
            const Eigen::Matrix<S, 3, 1> force =
                v * (-0.5 * m_cdA * rho * Environment::detail::SquareRoot(S(v.squaredNorm() + 1e-30)));

            Spatial::Wrench<S> w{};
            w.f << point.cross(force), force;
            return w;
        }

        /// @brief Tape parameters (ODE/RKMK/Core/TapeParameters.h): none.
        template <class Visitor>
        void forEachTapeParameter(const Visitor& /*visit*/) const noexcept
        {}

        [[nodiscard]] bool tapeConstantsIdentical(const AirDragPolicy& other) const noexcept
        {
            return m_air == other.m_air && ODE::RKMK::Core::BitIdentical(m_cdA, other.m_cdA) &&
                   m_orientation.identical(other.m_orientation) && ODE::RKMK::Core::BitIdentical(m_point, other.m_point);
        }

    private:
        std::shared_ptr<const Air> m_air;
        double m_cdA;
        BodyOrientation m_orientation;
        Eigen::Vector3d m_point;
    };

    using ThermosphereDragPolicy = AirDragPolicy<Environment::MarshallThermosphere>;
    using GroundToSpaceDragPolicy = AirDragPolicy<Environment::GroundToSpaceAtmosphere>;

    static_assert(AeroPolicy<ThermosphereDragPolicy>);
    static_assert(AeroPolicy<GroundToSpaceDragPolicy>);

} // namespace Aetherion::FlightDynamics

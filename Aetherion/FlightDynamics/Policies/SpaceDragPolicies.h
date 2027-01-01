// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// SpaceDragPolicies.h -- drag in orbit (ADR-0020).
// ------------------------------------------------------------------------------

#pragma once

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

    /// @brief Drag of a satellite in the thermosphere, against air that turns with
    ///        the Earth.
    ///
    /// The pose is inertial. The force is at the body origin and has no moment, as
    /// for DragOnlyAeroPolicy; put the origin at the centre of mass.
    class ThermosphereDragPolicy
    {
    public:
        /// @param air          With its t = 0 at that of the run.
        /// @param cd           Drag coefficient, about 2.2 for a compact satellite.
        /// @param area_m2      Area it refers to.
        /// @param orientation  The Earth, as in the gravity policy of the run.
        ThermosphereDragPolicy(std::shared_ptr<const Environment::MarshallThermosphere> air, double cd, double area_m2,
            BodyOrientation orientation)
            : m_air(std::move(air))
            , m_cdA(cd * area_m2)
            , m_orientation(std::move(orientation))
        {
            if (!m_air) throw std::invalid_argument("ThermosphereDragPolicy: no atmosphere");
        }

        template <class S>
        Spatial::Wrench<S> operator()(const Math::Lie::SE3<S>& g, const Eigen::Matrix<S, 6, 1>& nu_B, S /*mass*/, S t) const
        {
            const Eigen::Matrix<S, 3, 1> fixed = m_orientation.fixedFromInertial(t) * g.p;
            const S rho = m_air->evaluate(Environment::Vec3<S>{ fixed(0), fixed(1), fixed(2) }, t).density_kg_m3;

            const Eigen::Matrix<S, 3, 1> spin =
                (m_orientation.rate_rad_s * m_orientation.poleFromInertial.row(2).transpose()).template cast<S>();
            const Eigen::Matrix<S, 3, 1> v = nu_B.template tail<3>() - (g.R.transpose() * spin.cross(g.p));

            Spatial::Wrench<S> w{};
            w.f.setZero();
            w.f.template tail<3>() = v * (-0.5 * m_cdA * rho * Environment::detail::SquareRoot(S(v.squaredNorm() + 1e-30)));
            return w;
        }

        /// @brief Tape parameters (ODE/RKMK/Core/TapeParameters.h): none.
        template <class Visitor>
        void forEachTapeParameter(const Visitor& /*visit*/) const noexcept
        {}

        [[nodiscard]] bool tapeConstantsIdentical(const ThermosphereDragPolicy& other) const noexcept
        {
            return m_air == other.m_air && ODE::RKMK::Core::BitIdentical(m_cdA, other.m_cdA) &&
                   m_orientation.identical(other.m_orientation);
        }

    private:
        std::shared_ptr<const Environment::MarshallThermosphere> m_air;
        double m_cdA;
        BodyOrientation m_orientation;
    };

    static_assert(AeroPolicy<ThermosphereDragPolicy>);

} // namespace Aetherion::FlightDynamics

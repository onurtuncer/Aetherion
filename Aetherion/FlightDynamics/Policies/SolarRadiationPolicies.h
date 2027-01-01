// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// SolarRadiationPolicies.h -- the pressure of sunlight on a satellite (ADR-0021).
// ------------------------------------------------------------------------------

#pragma once

#include <Aetherion/Environment/Ephemeris.h>
#include <Aetherion/Environment/SolarRadiation.h>
#include <Aetherion/FlightDynamics/Policies/PolicyConcepts.h>
#include <Aetherion/ODE/RKMK/Core/TapeParameters.h>

#include <Eigen/Dense>

#include <memory>

namespace Aetherion::FlightDynamics {

    /// @brief Adds the pressure of sunlight to another aerodynamic policy, for
    ///        example ThermosphereDragPolicy or ZeroAeroPolicy.
    ///
    /// The satellite is a sphere to the light: the force is along the line from the
    /// Sun and does not depend on the attitude. It acts at one fixed point of the
    /// body, and the wrench is about the body origin. The inertial axes of the run must be those of the ephemeris.
    template <AeroPolicy Base>
    struct WithSolarRadiation
    {
        Base base;
        std::shared_ptr<const Environment::EphemerisArc> sun;
        double epoch_s{ 0.0 }; ///< Ephemeris time of t = 0 (Environment::EphemerisTime).
        double cr{ 0.0 };      ///< 1 for a black sphere, up to 2; 1.3 is usual.
        double area_m2{ 0.0 }; ///< Cross-section.
        /// Point where the light presses, from the body origin in body axes.
        Eigen::Vector3d point_m{ Eigen::Vector3d::Zero() };

        template <class S>
        Spatial::Wrench<S> operator()(const Math::Lie::SE3<S>& g, const Eigen::Matrix<S, 6, 1>& nu_B, S mass, S t) const
        {
            Spatial::Wrench<S> w = base(g, nu_B, mass, t);
            const Eigen::Matrix<S, 3, 1> point = point_m.template cast<S>();
            const Eigen::Matrix<S, 3, 1> at = g.p + (g.R * point);
            const auto p = Environment::SolarPressure(Environment::Vec3<S>{ at(0), at(1), at(2) }, sun->position(epoch_s, t));
            const Eigen::Matrix<S, 3, 1> force = g.R.transpose() * Eigen::Matrix<S, 3, 1>(p[0], p[1], p[2]) * S(cr * area_m2);
            w.f.template head<3>() += point.cross(force);
            w.f.template tail<3>() += force;
            return w;
        }

        template <class Visitor>
        // NOLINTNEXTLINE(cppcoreguidelines-missing-std-forward): the base gets the same visitor as an lvalue.
        void forEachTapeParameter(Visitor&& visit) const
            requires ODE::RKMK::Core::TapeParameterised<Base>
        {
            base.forEachTapeParameter(visit);
        }

        [[nodiscard]] bool tapeConstantsIdentical(const WithSolarRadiation& other) const
            requires ODE::RKMK::Core::TapeParameterised<Base>
        {
            using ODE::RKMK::Core::BitIdentical;
            return sun == other.sun && BitIdentical(epoch_s, other.epoch_s) && BitIdentical(cr, other.cr) &&
                   BitIdentical(area_m2, other.area_m2) && BitIdentical(point_m, other.point_m) && base.tapeConstantsIdentical(other.base);
        }
    };

} // namespace Aetherion::FlightDynamics

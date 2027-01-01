// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// SolarPanelPolicies.h -- solar panels with an attitude of their own, in the
// air and in the light (ADR-0023).
// ------------------------------------------------------------------------------

#pragma once

#include <Aetherion/Environment/Ephemeris.h>
#include <Aetherion/Environment/SolarRadiation.h>
#include <Aetherion/Environment/Thermosphere.h>
#include <Aetherion/Environment/detail/MathWrappers.h>
#include <Aetherion/FlightDynamics/Policies/PolicyConcepts.h>
#include <Aetherion/FlightDynamics/Policies/SpaceGravityPolicies.h> // BodyOrientation
#include <Aetherion/ODE/RKMK/Core/TapeParameters.h>

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <utility>
#include <vector>

namespace Aetherion::FlightDynamics {

    /// @brief Force on a flat plate in free-molecular flow, both sides [N].
    ///
    /// The theory of Schaaf and Chambre: the molecules have the thermal speed of the air on top
    /// of the flow. So a plate along the flow has friction, and nothing is singular at any angle or
    /// speed. Right where the free path is long against the plate, above about 150 km.
    ///
    /// @param normal       Unit vector; its sign does not matter.
    /// @param velocity     Of the plate against the air [m/s], same axes.
    /// @param specular     Part of the molecules that bounce as from a mirror. The others leave at the
    ///                     temperature of the plate.
    template <class S>
    [[nodiscard]] Eigen::Matrix<S, 3, 1> PlateInAir(const Eigen::Matrix<S, 3, 1>& normal, const Eigen::Matrix<S, 3, 1>& velocity,
        double area_m2, const S& density_kg_m3, const S& pressure_Pa, const S& temperature_K, double specular, double plate_K)
    {
        using Environment::detail::Exponential, Environment::detail::SquareRoot;
        using std::erf;
        constexpr double rootPi = 1.0 / std::numbers::inv_sqrtpi;
        // The speed in units of the most probable thermal speed, sqrt(2 p / rho).
        const Eigen::Matrix<S, 3, 1> s = velocity * SquareRoot(S(0.5 * density_kg_m3 / pressure_Pa));
        const S x = normal.dot(s);
        const S e = (2.0 / rootPi) * Exponential(S(-x * x));
        const S across = ((1.0 + specular) * ((x * e) + ((1.0 + (2.0 * x * x)) * erf(x)))) +
                         ((1.0 - specular) * rootPi * SquareRoot(S(plate_K / temperature_K)) * x);
        const S along = (1.0 - specular) * (e + (2.0 * x * erf(x)));
        return ((normal * across) + ((s - (normal * x)) * along)) * (-area_m2 * pressure_Pa);
    }

    /// @brief Force of light on a flat plate, for each newton that the light has on the same area of a black plate that
    ///        faces it. Both sides are alike.
    ///
    /// @param normal   Unit vector; its sign does not matter.
    /// @param toSun    Unit vector.
    /// @param specular Part of the light reflected as from a mirror.
    /// @param diffuse  Part reflected to all directions. The rest is absorbed.
    template <class S>
    [[nodiscard]] Eigen::Matrix<S, 3, 1> PlateInLight(
        const Eigen::Matrix<S, 3, 1>& normal, const Eigen::Matrix<S, 3, 1>& toSun, double specular, double diffuse)
    {
        const S c = normal.dot(toSun);
        const S size = Environment::detail::SquareRoot(S((c * c) + 1e-24)); // |c| with a derivative
        return (toSun * S((specular - 1.0) * size)) - (normal * S(2.0 * c * ((specular * size) + (diffuse / 3.0))));
    }

    /// @brief A flat panel that can turn about a hinge. All vectors are in body axes.
    struct SolarPanel
    {
        double area_m2{ 0.0 };                               ///< Of one side.
        Eigen::Vector3d centre_m{ Eigen::Vector3d::Zero() }; ///< From the body origin. The forces act here.
        Eigen::Vector3d hinge{ Eigen::Vector3d::UnitY() };
        /// Normal of the panel at angle zero, for a panel that does not follow the Sun.
        Eigen::Vector3d normal{ Eigen::Vector3d::UnitZ() };
        bool followsSun{ true }; ///< Turned about the hinge so that it faces the Sun as well as it can.
        double angle_rad{ 0.0 }; ///< Turned on from there, right-handed about the hinge.

        double lightSpecular{ 0.05 };
        double lightDiffuse{ 0.15 };
        double airSpecular{ 0.0 };
        double temperature_K{ 300.0 };
    };

    /// @brief Adds panels to another aerodynamic policy, which is then the body of the satellite alone: for example
    ///        WithSolarRadiation<ThermosphereDragPolicy>.
    ///
    /// A panel that follows the Sun does so at once and also in the shadow. Turning it has no mass and no
    /// reaction on the body, and nothing casts a shadow on it but the Earth.
    ///
    /// @tparam Air  Has evaluate(ecef, t), which gives density, pressure and temperature.
    template <AeroPolicy Base, class Air = Environment::MarshallThermosphere>
    class WithSolarPanels
    {
    public:
        /// @param air          nullptr for no drag on the panels. With its t = 0 at that of the run.
        /// @param orientation  The Earth, as in the gravity policy of the run.
        /// @param sun          In the inertial axes of the run.
        /// @param epoch_s      Ephemeris time of t = 0 (Environment::EphemerisTime).
        /// @throws std::invalid_argument for a hinge or a normal of no length, a normal along the hinge, or
        ///         reflected parts that are negative or more than one together.
        WithSolarPanels(Base base, std::vector<SolarPanel> panels, std::shared_ptr<const Air> air, BodyOrientation orientation,
            std::shared_ptr<const Environment::EphemerisArc> sun, double epoch_s)
            : m_base(std::move(base))
            , m_panels(std::move(panels))
            , m_air(std::move(air))
            , m_orientation(std::move(orientation))
            , m_sun(std::move(sun))
            , m_epoch_s(epoch_s)
        {
            if (!m_sun) throw std::invalid_argument("WithSolarPanels: no Sun");
            const auto part = [](double v) { return v >= 0.0 && v <= 1.0; };
            for (auto& p : m_panels) {
                p.hinge.normalize();
                p.normal -= p.hinge * p.hinge.dot(p.normal);
                const double length = p.normal.norm();
                if (!(p.hinge.norm() > 0.5) || !(length > 1e-6))
                    throw std::invalid_argument("WithSolarPanels: a hinge of no length, or a normal along it");
                p.normal /= length;
                if (!part(p.lightSpecular) || !part(p.lightDiffuse) || !part(p.lightSpecular + p.lightDiffuse) || !part(p.airSpecular))
                    throw std::invalid_argument("WithSolarPanels: a reflected part is not between 0 and 1");
                if (!(p.area_m2 >= 0.0) || !(p.temperature_K > 0.0))
                    throw std::invalid_argument("WithSolarPanels: an area or a temperature is negative");
            }
        }

        [[nodiscard]] const Base& base() const noexcept { return m_base; }
        [[nodiscard]] const std::vector<SolarPanel>& panels() const noexcept { return m_panels; }

        /// @brief Normal of a panel for a Sun in the direction @p toSun, both in body axes.
        template <class S>
        [[nodiscard]] static Eigen::Matrix<S, 3, 1> normal(const SolarPanel& panel, const Eigen::Matrix<S, 3, 1>& toSun)
        {
            const Eigen::Matrix<S, 3, 1> hinge = panel.hinge.template cast<S>();
            Eigen::Matrix<S, 3, 1> n = panel.normal.template cast<S>();
            if (panel.followsSun) {
                // With the Sun along the hinge every angle is as good: then the normal of angle zero.
                n = (toSun - (hinge * hinge.dot(toSun))) + (n * 1e-9);
                n /= Environment::detail::SquareRoot(S(n.squaredNorm()));
            }
            return (n * std::cos(panel.angle_rad)) + (hinge.cross(n) * std::sin(panel.angle_rad));
        }

        template <class S>
        Spatial::Wrench<S> operator()(const Math::Lie::SE3<S>& g, const Eigen::Matrix<S, 6, 1>& nu_B, S mass, S t) const
        {
            using V = Eigen::Matrix<S, 3, 1>;
            Spatial::Wrench<S> w = m_base(g, nu_B, mass, t);
            const Environment::Vec3<S> r{ g.p(0), g.p(1), g.p(2) };

            // Light and air are those of the body origin.
            const auto sun = m_sun->position(m_epoch_s, t);
            const auto light = Environment::SolarPressure(r, sun);
            const V line(sun[0] - r[0], sun[1] - r[1], sun[2] - r[2]);
            const V toSun = g.R.transpose() * V(line / Environment::detail::SquareRoot(S(line.squaredNorm())));
            const S pressure = -toSun.dot(V(g.R.transpose() * V(light[0], light[1], light[2])));

            S rho(0.0), p(1.0), T(1.0);
            V wind = V::Zero(), spin = V::Zero();
            if (m_air) {
                const V fixed = m_orientation.fixedFromInertial(t) * g.p;
                const auto state = m_air->evaluate(Environment::Vec3<S>{ fixed(0), fixed(1), fixed(2) }, t);
                rho = state.density_kg_m3;
                p = state.pressure_Pa;
                T = state.temperature_K;
                const V turn = (m_orientation.rate_rad_s * m_orientation.poleFromInertial.row(2).transpose()).template cast<S>();
                wind = g.R.transpose() * turn.cross(g.p);
                spin = nu_B.template head<3>() - (g.R.transpose() * turn);
            }
            for (const auto& panel : m_panels) {
                const V n = normal(panel, toSun);
                const V centre = panel.centre_m.template cast<S>();
                V force = PlateInLight(n, toSun, panel.lightSpecular, panel.lightDiffuse) * S(pressure * panel.area_m2);
                if (m_air) {
                    const V velocity = nu_B.template tail<3>() - wind + spin.cross(centre);
                    force += PlateInAir(n, velocity, panel.area_m2, rho, p, T, panel.airSpecular, panel.temperature_K);
                }
                w.f.template head<3>() += centre.cross(force);
                w.f.template tail<3>() += force;
            }
            return w;
        }

        template <class Visitor>
        // NOLINTNEXTLINE(cppcoreguidelines-missing-std-forward): the base gets the same visitor as an lvalue.
        void forEachTapeParameter(Visitor&& visit) const
            requires ODE::RKMK::Core::TapeParameterised<Base>
        {
            m_base.forEachTapeParameter(visit);
        }

        [[nodiscard]] bool tapeConstantsIdentical(const WithSolarPanels& other) const
            requires ODE::RKMK::Core::TapeParameterised<Base>
        {
            using ODE::RKMK::Core::BitIdentical;
            const auto same = [](const SolarPanel& a, const SolarPanel& b) {
                return BitIdentical(a.area_m2, b.area_m2) && BitIdentical(a.centre_m, b.centre_m) && BitIdentical(a.hinge, b.hinge) &&
                       BitIdentical(a.normal, b.normal) && a.followsSun == b.followsSun && BitIdentical(a.angle_rad, b.angle_rad) &&
                       BitIdentical(a.lightSpecular, b.lightSpecular) && BitIdentical(a.lightDiffuse, b.lightDiffuse) &&
                       BitIdentical(a.airSpecular, b.airSpecular) && BitIdentical(a.temperature_K, b.temperature_K);
            };
            return m_air == other.m_air && m_sun == other.m_sun && BitIdentical(m_epoch_s, other.m_epoch_s) &&
                   m_orientation.identical(other.m_orientation) && std::ranges::equal(m_panels, other.m_panels, same) &&
                   m_base.tapeConstantsIdentical(other.m_base);
        }

    private:
        Base m_base;
        std::vector<SolarPanel> m_panels;
        std::shared_ptr<const Air> m_air;
        BodyOrientation m_orientation;
        std::shared_ptr<const Environment::EphemerisArc> m_sun;
        double m_epoch_s;
    };

} // namespace Aetherion::FlightDynamics

// ------------------------------------------------------------------------------
// Project: Aetherion
// SPDX-License-Identifier: MIT
// ------------------------------------------------------------------------------
//
// VectorField.h
//
// Euclidean part of the 6-DoF rigid body ODE on SE(3) x R^7.
//
//   x    = [nu_B(6); m(1)]  in R^7
//   xdot = operator()(t, g, x)
//        = [dnu_B/dt(6); dm/dt(1)]
//
// Newton-Euler equations (body frame, about the body origin):
//
//   M * dnu_B/dt = W_ext - ad*(nu_B) * M * nu_B
//   dm/dt        = mdot(t, m)
//
// where W_ext = sum of gravity + aero + propulsion wrenches in body frame,
// all about the body origin.
//
// Templated on Scalar S -- works for both double and CppAD::AD<double>.
//
// Mass properties. M is Featherstone's spatial inertia about the body origin
// (eq. 2.63), built by Spatial::Inertia from InertialParameters: the inertia
// tensor is about the centre of mass and is shifted to the origin by the
// parallel-axis term m [c]x [c]x^T, with c the centre of mass relative to the
// origin; the off-diagonal blocks are m [c]x. Both M and M_inv are stored.
// The mass handed to the wrench policies is the one M was built with, so the
// gravitational acceleration is g whatever the mass state says; x(6) is
// integrated by the mass policy and is for the owner to read. Mass properties
// change only through setInertialParameters(), which a variable-mass vehicle
// calls before each step (TwoStageRocketSimulator does, zero-order hold).
//
// Wrench reference point. M is about the body origin, so every wrench summed
// into W_ext must be about the body origin too. The aero and propulsion
// policies return theirs about the origin already: the vehicle model's moment
// reference centre, where the DAVE-ML moment coefficients are defined. The
// gravity policy is given the pose with its position at the centre of mass
// and returns the wrench there, where gravity acts (force m g in body axes,
// and a gravity-gradient torque if the model has one); operator() moves it to
// the origin, adding the moment c x F. (Until 2027-01-01 the policy was given
// the position of the origin, an error of 3e-6 m/s^2 for each metre of height
// between the two.) The
// moment used to be dropped, so a body at rest with its centre of mass off
// the origin turned under gravity alone (second pre-DOI audit, finding N01).
// The rocket example had its own transfer in RocketGravityPolicy; that
// policy is gone and the example uses J2GravityPolicy.
//
#pragma once

#include <concepts>
#include <cstddef>
#include <vector>

#include <Eigen/Dense>

#include <Aetherion/FlightDynamics/Policies/PolicyConcepts.h>
#include <Aetherion/FlightDynamics/Policies/AeroPolicies.h>
#include <Aetherion/FlightDynamics/Policies/PropulsionPolicies.h>
#include <Aetherion/FlightDynamics/Policies/MassPolicies.h>
#include <Aetherion/ODE/RKMK/Core/TapeCoordinates.h>
#include <Aetherion/ODE/RKMK/Core/TapeParameters.h>
#include <Aetherion/RigidBody/KinematicsXiField.h>
#include <Aetherion/RigidBody/InertialParameters.h>
#include <Aetherion/Spatial/Adjoint.h>
#include <Aetherion/Spatial/Inertia.h>
#include <Aetherion/Spatial/Twist.h>
#include <Aetherion/Spatial/WrenchShift.h>

namespace Aetherion::RigidBody {

    namespace FD = Aetherion::FlightDynamics;

    /// @brief Euclidean part of the 6-DoF rigid-body ODE on @f$ SE(3) \times \mathbb{R}^7 @f$.
    ///
    /// Implements the Newton-Euler equations of motion in the body frame:
    /// @f[
    ///   \mathbf{M}\,\dot{\nu}_B = \mathbf{W}_\mathrm{ext} - \mathrm{ad}^*(\nu_B)\,\mathbf{M}\,\nu_B
    /// @f]
    /// @f[
    ///   \dot{m} = \dot{m}(t, m)
    /// @f]
    /// where @f$\mathbf{M}@f$ is the 6×6 spatial inertia, @f$\nu_B = [\omega_B;\,v_B]@f$
    /// is the body twist, and @f$\mathbf{W}_\mathrm{ext}@f$ is the sum of gravity,
    /// aerodynamic, and propulsion wrenches (all in body frame, about the body
    /// origin; the gravity policy's wrench is moved there from the centre of
    /// mass, see @c operator()).
    ///
    /// The callable @c operator()(t, g, x) returns @f$\dot{\mathbf{x}} \in \mathbb{R}^7@f$
    /// with layout @f$[\dot{\nu}_B(6);\, \dot{m}(1)]@f$.
    ///
    /// @tparam Gravity    Gravity policy satisfying @c GravityPolicy concept.
    /// @tparam Aero       Aerodynamic policy satisfying @c AeroPolicy concept (default: zero).
    /// @tparam Thrust     Propulsion policy satisfying @c PropulsionPolicy concept (default: zero).
    /// @tparam MassMdot   Mass-rate policy satisfying @c MassPolicy concept (default: constant).
    template <
        FD::GravityPolicy Gravity,
        FD::AeroPolicy Aero = FD::ZeroAeroPolicy,
        FD::PropulsionPolicy Thrust = FD::ZeroPropulsionPolicy,
        FD::MassPolicy MassMdot = FD::ConstantMassPolicy>
    struct VectorField
    {
        Eigen::Matrix<double, 6, 6> M;                    ///< 6×6 spatial inertia about the body origin (body frame).
        Eigen::Matrix<double, 6, 6> M_inv;                ///< Inverse of @c M.
        double mass_kg{ 0.0 };                            ///< Mass @c M was built with [kg]; handed to the wrench policies.
        Eigen::Vector3d com_m{ Eigen::Vector3d::Zero() }; ///< Centre of mass from the body origin, body frame [m]; gravity is evaluated and acts here.

        Gravity gravity;     ///< Gravity wrench policy instance; returns the wrench at the centre of mass.
        Aero aero;           ///< Aerodynamic wrench policy instance.
        Thrust thrust;       ///< Propulsion wrench policy instance.
        MassMdot mass_model; ///< Mass-rate model policy instance.

        /// @brief Construct from inertial parameters and all policy instances.
        /// @param ip  Inertial parameters (mass, inertia tensor, CoG offset).
        /// @param g   Gravity policy instance.
        /// @param a   Aerodynamic policy instance.
        /// @param th  Propulsion policy instance.
        /// @param mm  Mass-rate policy instance.
        explicit VectorField(
            const InertialParameters& ip,
            Gravity g,
            Aero a,
            Thrust th,
            MassMdot mm)
            : gravity(std::move(g))
            , aero(std::move(a))
            , thrust(std::move(th))
            , mass_model(std::move(mm))
        {
            setInertialParameters(ip);
        }

        /// @brief Rebuild @c M, @c M_inv and @c mass_kg from new mass properties.
        ///
        /// The inertia tensor in @p ip is about the centre of mass and
        /// @c (xbar_m, ybar_m, zbar_m) is the centre of mass relative to the body
        /// origin, so @c M is the Featherstone spatial inertia about the origin:
        /// the tensor shifted by the parallel-axis term @f$ m[c]_\times[c]_\times^{\mathsf T} @f$
        /// in the rotational block and @f$ m[c]_\times @f$ in the coupling blocks.
        /// Without the shift the matrix is not the kinetic-energy metric of any
        /// rigid body (it is indefinite for a large enough offset). The centre
        /// of mass is kept in @c com_m for the gravity wrench. This is the
        /// only way the mass properties change; call it before each step for a
        /// variable-mass vehicle.
        void setInertialParameters(const InertialParameters& ip)
        {
            com_m = Eigen::Vector3d(ip.xbar_m, ip.ybar_m, ip.zbar_m);
            const Spatial::Inertia<double> inertia(ip.mass_kg, inertiaTensor(ip), com_m);
            M = inertia.M;
            M_inv = M.inverse();
            mass_kg = ip.mass_kg;
        }

        // Convenience constructors for the common case where trailing policy types are
        // default-constructible.  Guarded by requires so that concept checks (e.g.
        // ConstructibleFromInertialParameters) yield a soft SFINAE failure rather than
        // a hard error when a policy (such as F16AeroPolicy) has no default constructor.

        explicit VectorField(
            const InertialParameters& ip,
            Gravity g,
            Aero a,
            Thrust th)
            requires std::default_initializable<MassMdot>
            : VectorField(ip, std::move(g), std::move(a), std::move(th), MassMdot{})
        {}

        explicit VectorField(
            const InertialParameters& ip,
            Gravity g,
            Aero a)
            requires std::default_initializable<Thrust> && std::default_initializable<MassMdot>
            : VectorField(ip, std::move(g), std::move(a), Thrust{}, MassMdot{})
        {}

        explicit VectorField(
            const InertialParameters& ip,
            Gravity g)
            requires std::default_initializable<Aero> && std::default_initializable<Thrust> && std::default_initializable<MassMdot>
            : VectorField(ip, std::move(g), Aero{}, Thrust{}, MassMdot{})
        {}

        explicit VectorField(const InertialParameters& ip)
            requires std::default_initializable<Gravity> && std::default_initializable<Aero> && std::default_initializable<Thrust> && std::default_initializable<MassMdot>
            : VectorField(ip, Gravity{}, Aero{}, Thrust{}, MassMdot{})
        {}

        /// @brief Evaluate the ODE right-hand side @f$\dot{\mathbf{x}}@f$.
        ///
        /// @param t  Current time [s].
        /// @param g  Current SE(3) pose (rotation + ECI position).
        /// @param x  Current Euclidean state @f$[\nu_B(6);\, m(1)]@f$.
        /// @return   Time derivative @f$[\dot{\nu}_B(6);\, \dot{m}(1)]@f$.
        template <class S>
        Eigen::Matrix<S, 7, 1>
        operator()(S t,
            const Math::Lie::SE3<S>& g,
            const Eigen::Matrix<S, 7, 1>& x) const
        {
            const Eigen::Matrix<S, 6, 1> nu_B = x.template head<6>();

            // 1. External wrenches about the body origin, with the mass M was
            //    built with: gravity divided by M must give g, whatever the
            //    integrated mass state x(6) says (it only feeds the mass
            //    policy below). Gravity is evaluated where the centre of mass
            //    is, acts there, and is moved to the origin (moment c x F) so
            //    that it is about the same point as M. The aero and propulsion
            //    wrenches are about the origin already.
            const S m = S(mass_kg);
            Spatial::Wrench<S> W_ext{};
            if (com_m.isZero(0.0))
                W_ext = FD::GravityWrench(gravity, g, m, t);
            else {
                const Eigen::Matrix<S, 3, 1> c = com_m.template cast<S>();
                const Eigen::Matrix<S, 3, 1> at = g.p + (g.R * c);
                W_ext = Spatial::ShiftWrenchToNewPoint(FD::GravityWrench(gravity, Math::Lie::SE3<S>{ g.R, at }, m, t), c);
            }
            W_ext.f += aero(g, nu_B, m, t).f;
            W_ext.f += thrust(g, nu_B, m, t).f;

            // 2. Newton-Euler:  M_inv * (W_ext - ad*(nu_B) * M * nu_B)
            const Eigen::Matrix<S, 6, 6> M_S = M.template cast<S>();
            const Eigen::Matrix<S, 6, 6> M_inv_S = M_inv.template cast<S>();

            const Eigen::Matrix<S, 6, 1> h = M_S * nu_B;

            // ad*(nu) h = [w x h_w + v x h_v; w x h_v]. The momentum is
            // h_v = m v + m (w x c), and v x m v is zero, so only the second
            // part, which is the lower left block of M times w, is crossed with
            // v. Left in, v x m v is the difference of products of the size
            // m |v|^2: at orbital speed its rounding error is a false torque
            // that spins a small body and keeps the Newton residual of an
            // implicit step above its tolerance.
            const Eigen::Matrix<S, 3, 1> w = nu_B.template head<3>();
            const Eigen::Matrix<S, 3, 1> v = nu_B.template tail<3>();
            const Eigen::Matrix<S, 3, 1> h_w = h.template head<3>();
            const Eigen::Matrix<S, 3, 1> h_v = h.template tail<3>();
            const Eigen::Matrix<S, 3, 1> h_offset = M_S.template block<3, 3>(3, 0) * w;
            Eigen::Matrix<S, 6, 1> bias;
            bias.template head<3>() = w.cross(h_w) + v.cross(h_offset);
            bias.template tail<3>() = w.cross(h_v);

            const Eigen::Matrix<S, 6, 1> dnu = M_inv_S * (W_ext.f - bias);

            // 3. Mass equation, on the integrated mass state
            const S dm = mass_model.mdot(t, x(6));

            Eigen::Matrix<S, 7, 1> xdot;
            xdot.template head<6>() = dnu;
            xdot(6) = dm;
            return xdot;
        }

        // Tape parameters (ODE/RKMK/Core/TapeParameters.h): offered when all
        // four policies offer them. The field has none of its own; the
        // inertia, its inverse, the mass and the centre of mass are constants
        // of a tape, so a tape is not kept across a change of mass properties.

        /// @brief Visits the doubles of the policies that may change between steps.
        template <class Visitor>
        // Invoke the same visitor as an lvalue throughout the traversal.
        // NOLINTNEXTLINE(cppcoreguidelines-missing-std-forward)
        void forEachTapeParameter(Visitor&& visit) const
            requires ODE::RKMK::Core::TapeParameterised<Gravity> && ODE::RKMK::Core::TapeParameterised<Aero> && ODE::RKMK::Core::TapeParameterised<Thrust> && ODE::RKMK::Core::TapeParameterised<MassMdot>
        {
            gravity.forEachTapeParameter(visit);
            aero.forEachTapeParameter(visit);
            thrust.forEachTapeParameter(visit);
            mass_model.forEachTapeParameter(visit);
        }

        /// @brief Names and SI units of the tape parameters, for the
        ///        derivative of a step (ADR-0011). A policy that names none
        ///        contributes none; a quantity two policies store under one
        ///        name, such as the gust, is one coordinate.
        [[nodiscard]] std::vector<ODE::RKMK::Core::TapeCoordinate> tapeCoordinates() const
            requires ODE::RKMK::Core::TapeParameterised<Gravity> && ODE::RKMK::Core::TapeParameterised<Aero> && ODE::RKMK::Core::TapeParameterised<Thrust> && ODE::RKMK::Core::TapeParameterised<MassMdot>
        {
            std::vector<ODE::RKMK::Core::TapeCoordinate> all;
            std::size_t offset = 0;
            const auto add = [&](const auto& policy) {
                if constexpr (requires { policy.tapeCoordinates(); })
                    ODE::RKMK::Core::AppendTapeCoordinates(all, policy.tapeCoordinates(), offset);
                policy.forEachTapeParameter([&offset](const double& /*value*/) { ++offset; });
            };
            add(gravity);
            add(aero);
            add(thrust);
            add(mass_model);
            return all;
        }

        /// @brief True when @p other would put the same constants on a tape, bit for bit.
        [[nodiscard]] bool tapeConstantsIdentical(const VectorField& other) const
            requires ODE::RKMK::Core::TapeParameterised<Gravity> && ODE::RKMK::Core::TapeParameterised<Aero> && ODE::RKMK::Core::TapeParameterised<Thrust> && ODE::RKMK::Core::TapeParameterised<MassMdot>
        {
            using ODE::RKMK::Core::BitIdentical;
            return BitIdentical(M, other.M) && BitIdentical(M_inv, other.M_inv) && BitIdentical(mass_kg, other.mass_kg) && BitIdentical(com_m, other.com_m) && gravity.tapeConstantsIdentical(other.gravity) && aero.tapeConstantsIdentical(other.aero) && thrust.tapeConstantsIdentical(other.thrust) && mass_model.tapeConstantsIdentical(other.mass_model);
        }
    };

} // namespace Aetherion::RigidBody

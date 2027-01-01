// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// IssOrbit.cpp -- eight hours of the International Space Station, for
// doc/tutorials/first_orbit.rst.
//
//     IssOrbit central | field | all | drag
//
// central  a point-mass Earth
// field    GEM-T1 to degree 8, on the Earth as it stands at the epoch
// all      the field, the Sun and the Moon
// drag     all of it, and the air of a day with average solar activity
//
// The initial state and the epoch are those of NASA's orbital check cases.
// ------------------------------------------------------------------------------

#include <Aetherion/Environment/Ephemeris.h>
#include <Aetherion/Environment/SphericalHarmonicGravity.h>
#include <Aetherion/Environment/Thermosphere.h>
#include <Aetherion/FlightDynamics/Policies/AeroPolicies.h>
#include <Aetherion/FlightDynamics/Policies/GravityPolicies.h>
#include <Aetherion/FlightDynamics/Policies/SpaceDragPolicies.h>
#include <Aetherion/FlightDynamics/Policies/SpaceGravityPolicies.h>
#include <Aetherion/ODE/RKMK/Integrators/ExplicitDop853_RKMK_ProductSE3.h>
#include <Aetherion/RigidBody/SixDofStepper.h>
#include <Aetherion/RigidBody/VectorField.h>

#include <Eigen/Dense>

#include <chrono>
#include <cmath>
#include <exception>
#include <iomanip>
#include <iostream>
#include <memory>
#include <numbers>
#include <string_view>

using namespace Aetherion;

namespace {

    const std::chrono::sys_time<std::chrono::milliseconds> kEpoch =
        std::chrono::sys_days{ std::chrono::year{ 2007 } / 11 / 20 };
    constexpr int kLeapSeconds = 33; // TAI - UTC in 2007

    void print(double t, const RigidBody::StateD& s)
    {
        constexpr double deg = 180.0 / std::numbers::pi;
        const Eigen::Vector3d r = s.g.p, v = s.g.R * s.nu_B.tail<3>(), h = r.cross(v);
        std::cout << std::setw(7) << t / 3600.0 << std::setprecision(3) << std::setw(13) << r.norm() / 1e3
                  << std::setprecision(4) << std::setw(13) << std::acos(h.z() / h.norm()) * deg << std::setw(11)
                  << std::atan2(h.x(), -h.y()) * deg << std::setprecision(1) << std::setw(14) << r.x() << std::setw(14)
                  << r.y() << std::setw(14) << r.z() << '\n';
    }

    template <class Gravity, class Aero = FlightDynamics::ZeroAeroPolicy>
    void fly(const Gravity& gravity, const Aero& aero = {})
    {
        using VF = RigidBody::VectorField<Gravity, Aero>;
        using Dop853 = ODE::RKMK::Integrators::ExplicitDop853_RKMK_ProductSE3<RigidBody::KinematicsXiField, VF, 7>;
        using Stepper = RigidBody::SixDoFStepper<VF, 7, Dop853>;

        // A sphere: its attitude does not matter here.
        RigidBody::InertialParameters body{};
        body.mass_kg = 1000.0;
        body.Ixx = body.Iyy = body.Izz = 500.0;
        const Stepper stepper(VF(body, gravity, aero));

        // Body axes along J2000 at the start, so the velocity is the same in both.
        RigidBody::StateD s{};
        s.g.R = Eigen::Matrix3d::Identity();
        s.g.p = Eigen::Vector3d(-4292653.41, 955168.47, 5139356.57);
        s.nu_B << 0.0, 0.0, 0.0, 109.649663, -7527.726490, 1484.521489;
        s.m = body.mass_kg;

        std::cout << std::fixed << std::setprecision(1)
                  << " time_h    radius_km  incline_deg   node_deg           x_m           y_m           z_m\n";
        print(0.0, s);
        const double h = 30.0;
        for (int k = 1; k <= 960; ++k) {
            s = Stepper::unpack(stepper.step((k - 1) * h, s, h));
            std::cout << std::setprecision(1);
            if (k % 120 == 0) print(k * h, s);
        }
    }

    FlightDynamics::BodyOrientation earth()
    {
        return FlightDynamics::BodyOrientation::Earth(kEpoch, kLeapSeconds, { .ut1MinusUtc_s = -0.469 });
    }

    FlightDynamics::SphericalHarmonicGravityPolicy field()
    {
        return FlightDynamics::SphericalHarmonicGravityPolicy(
            std::make_shared<const Environment::SphericalHarmonicField>(Environment::SphericalHarmonicField::GemT1()),
            earth());
    }

    FlightDynamics::WithThirdBodies<FlightDynamics::SphericalHarmonicGravityPolicy> all()
    {
        const auto arcs = Environment::ReadEphemerisArcs("de405_2007-11-19.txt"); // the Sun, the Moon
        return { .base = field(),
            .bodies = { { std::make_shared<const Environment::EphemerisArc>(arcs.at(0)), 1.3271244e20 },
                { std::make_shared<const Environment::EphemerisArc>(arcs.at(1)), 4.90266e12 } },
            .epoch_s = Environment::EphemerisTime(kEpoch, kLeapSeconds) };
    }

    FlightDynamics::ThermosphereDragPolicy drag()
    {
        // 1000 kg with 3.5 m^2: about the station's area for each kilogram.
        const Environment::SolarActivity average{ .f107 = 128.8, .f107Mean = 128.8, .ap = 15.7 };
        return { std::make_shared<const Environment::MarshallThermosphere>(average, kEpoch), 2.0, 3.5, earth() };
    }

} // namespace

int main(int argc, char** argv)
{
    try {
        const std::string_view model = argc == 2 ? argv[1] : "";
        if (model == "central")
            fly(FlightDynamics::CentralGravityPolicy{ .mu = 3.98600436e14 });
        else if (model == "field")
            fly(field());
        else if (model == "all")
            fly(all());
        else if (model == "drag")
            fly(all(), drag());
        else {
            std::cerr << "usage: IssOrbit central | field | all | drag\n";
            return 2;
        }
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "IssOrbit: " << e.what() << '\n';
        return 1;
    }
}

// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// test_RocketAtmosphere.cpp -- the two-stage rocket in the air from the ground to
// space (ADR-0022).
// ------------------------------------------------------------------------------

#include <Aetherion/Environment/Atmosphere.h>
#include <Aetherion/Environment/GroundToSpaceAtmosphere.h>
#include <Aetherion/FlightDynamics/TwoStageRocket/TwoStageRocketSimulator.h>
#include <Aetherion/ODE/RKMK/Integrators/RadauIIA_RKMK_ProductSE3.h>
#include <Aetherion/RigidBody/State.h>
#include <Aetherion/Serialization/DAVEML/DAVEMLAeroModel.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <Eigen/Dense>

#include <cmath>
#include <memory>
#include <numbers>
#include <string>

using namespace Aetherion;
using namespace Aetherion::Examples::TwoStageRocket;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

    using Implicit = TwoStageRocketSimulator<7,
        ODE::RKMK::Integrators::RadauIIA_RKMK_ProductSE3<RigidBody::KinematicsXiField, TwoStageRocketVF, 7>>;

    auto model(const char* name)
    {
        return std::make_shared<Serialization::DAVEMLAeroModel>(std::string(TWOSTAGE_DATA_DIR) + "/" + name);
    }

    /// On the pad of scenario 17: the equator, to the east, 55.22 degrees up.
    template <class Simulator = TwoStageRocketSimulator<>>
    Simulator onThePad()
    {
        constexpr double up = 55.22 * std::numbers::pi / 180.0, R = 6378137.0, rate = 7.292115e-5;
        RocketStageModel stage(model("twostage_inertia.dml"), model("twostage_prop.dml"));
        const auto ip = stage.inertialParameters();
        RigidBody::StateD s{};
        s.g.p = { R, 0.0, 0.0 };
        // Body x along the rocket, body y to the south.
        s.g.R.col(0) << std::sin(up), std::cos(up), 0.0;
        s.g.R.col(1) << 0.0, 0.0, -1.0;
        s.g.R.col(2) = s.g.R.col(0).cross(s.g.R.col(1));
        s.nu_B << s.g.R.transpose() * Eigen::Vector3d(0.0, 0.0, rate), s.g.R.transpose() * Eigen::Vector3d(0.0, rate * R, 0.0);
        s.m = ip.mass_kg;
        return Simulator(ip, s, 0.0, model("twostage_inertia.dml"), model("twostage_prop.dml"), model("twostage_aero.dml"), 131.807);
    }

    template <class Simulator>
    void fly(Simulator& sim, int steps, double h)
    {
        for (int i = 0; i < steps; ++i) REQUIRE(sim.step(h).converged);
    }

} // namespace

TEST_CASE("Rocket: its air is that of the ground-to-space atmosphere, in the forces and in the report", "[rocket][atmosphere]")
{
    auto sim = onThePad();
    REQUIRE(sim.aero().spaceAtmosphere() != nullptr);
    auto s = sim.state();
    for (const double km : { 5.0, 40.0, 80.0, 100.0, 138.0, 230.0 }) {
        s.g.p.x() = 6378137.0 + (km * 1e3);
        s.nu_B.tail<3>() = s.g.R.transpose() * Eigen::Vector3d(900.0, 3000.0, 20.0);
        sim.setState(s, 50.0);
        const auto joined = sim.snapshot2();
        sim.setAtmosphere(nullptr);
        const auto old = sim.snapshot2();
        sim.setAtmosphere(TwoStageRocketSimulator<>::defaultAtmosphere());
        CAPTURE(km);
        // The force follows the density that is reported.
        CHECK_THAT(joined.aero_bodyForce_N_X / old.aero_bodyForce_N_X, WithinRel(joined.airDensity_kg_m3 / old.airDensity_kg_m3, 1e-6));
        CHECK_THAT(old.airDensity_kg_m3, WithinRel(Environment::US1976Atmosphere(km * 1e3).rho, 1e-9));
        if (km < 84.0) {
            CHECK_THAT(joined.airDensity_kg_m3, WithinRel(old.airDensity_kg_m3, 1e-5));
            CHECK_THAT(joined.mach, WithinRel(old.mach, 1e-5));
        }
        if (km > 120.0) CHECK(joined.airDensity_kg_m3 > 5.0 * old.airDensity_kg_m3);
    }
}

TEST_CASE("Rocket: a day that is not standard, near the ground and not in space", "[rocket][atmosphere]")
{
    auto sim = onThePad();
    const auto density = [&sim](double km) {
        auto s = sim.state();
        s.g.p.x() = 6378137.0 + (km * 1e3);
        sim.setState(s, 0.0);
        return sim.snapshot2().airDensity_kg_m3;
    };
    const double ground = density(0.0), space = density(150.0);
    const Environment::AtmosphereOffsets hot{ .deltaT_K = 20.0, .deltaP_sl_Pa = -1500.0 };
    sim.aero().setAtmosphereOffsets(hot);
    CHECK_THAT(density(0.0), WithinRel(ground * (99825.0 / 101325.0) * (288.15 / 308.15), 1e-5));
    CHECK_THAT(density(30.0), WithinRel(Environment::US1976Atmosphere(30e3, hot).rho, 1e-5));
    CHECK(density(150.0) == space);
}

TEST_CASE("Rocket: both integrators end at the same place, and the air above 85 km moves it", "[rocket][atmosphere]")
{
    auto implicit = onThePad<Implicit>();
    auto dop = onThePad();
    auto old = onThePad();
    old.setAtmosphere(nullptr);
    fly(implicit, 2000, 0.1);
    for (int i = 0; i < 2000; ++i) {
        const auto r = dop.step(0.1);
        REQUIRE(r.converged);
        REQUIRE(r.error_over_limit < 1.0);
    }
    fly(old, 2000, 0.1);
    const auto a = implicit.snapshot2(), b = dop.snapshot2(), c = old.snapshot2();
    CAPTURE(a.altitudeMsl_m, b.altitudeMsl_m, c.altitudeMsl_m, a.eulerAngle_rad_Pitch, b.eulerAngle_rad_Pitch);
    CHECK_THAT(a.altitudeMsl_m, WithinAbs(b.altitudeMsl_m, 1.0));
    CHECK_THAT(a.eulerAngle_rad_Pitch, WithinAbs(b.eulerAngle_rad_Pitch, 1e-5));
    CHECK_THAT(c.altitudeMsl_m - b.altitudeMsl_m, WithinAbs(85.0, 10.0));
}

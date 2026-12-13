// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// Event location in the two-stage rocket's stage model (Scenario 17).
//
// Thrust and mdot are constant between S1 burnout, S2 ignition and S2 burnout, so
// each event time is exact. The simulator splits a step at it; these tests pin the
// arithmetic that makes the split exact, because a first-order error here moves
// the Scenario 17 altitude by hundreds of metres between dt = 10 ms and 1 ms.
// ------------------------------------------------------------------------------

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <Aetherion/FlightDynamics/TwoStageRocket/RocketStageModel.h>
#include <Aetherion/Serialization/DAVEML/DAVEMLAeroModel.h>

#include <cmath>
#include <limits>
#include <memory>

#ifndef TWOSTAGE_INERTIA_FILE
#define TWOSTAGE_INERTIA_FILE ""
#endif
#ifndef TWOSTAGE_PROP_FILE
#define TWOSTAGE_PROP_FILE ""
#endif

using Aetherion::Examples::TwoStageRocket::RocketStageModel;
using Catch::Approx;

namespace {
    RocketStageModel makeModel()
    {
        auto inertia = std::make_shared<Aetherion::Serialization::DAVEMLAeroModel>(TWOSTAGE_INERTIA_FILE);
        auto prop = std::make_shared<Aetherion::Serialization::DAVEMLAeroModel>(TWOSTAGE_PROP_FILE);
        return RocketStageModel(std::move(inertia), std::move(prop));
    }
}

TEST_CASE("S1 burnout is located exactly and stages on the step that ends there", "[rocket][events]")
{
    auto m = makeModel();
    constexpr double remaining_kg = 1234.5;
    m.fuelState().stg1FuelUsed_kg = RocketStageModel::kStg1MaxFuel_kg - remaining_kg;

    const auto p = m.propulsion(100.0);
    REQUIRE(p.mdot_kgs > 0.0);
    REQUIRE(p.thrust_N > 0.0);

    const double tEvent = m.timeToNextEvent(100.0);
    CHECK(tEvent == Approx(remaining_kg / p.mdot_kgs).epsilon(1e-12));

    SECTION("a step ending at the event stages and leaves no propellant")
    {
        CHECK(m.advance(tEvent, p.mdot_kgs));
        CHECK(m.fuelState().staged);
        CHECK(m.fuelState().stg1FuelUsed_kg == RocketStageModel::kStg1MaxFuel_kg);
    }

    SECTION("a step ending short of the event does not")
    {
        CHECK_FALSE(m.advance(0.5 * tEvent, p.mdot_kgs));
        CHECK_FALSE(m.fuelState().staged);
    }
}

TEST_CASE("S2 ignites at its gate time, not at the next step boundary", "[rocket][events]")
{
    auto m = makeModel();
    m.fuelState().stg1FuelUsed_kg = RocketStageModel::kStg1MaxFuel_kg;
    m.fuelState().staged = true;
    m.stg2IgnitionTime_s = 150.0;

    CHECK(m.propulsion(149.0).thrust_N == 0.0);
    CHECK(m.timeToNextEvent(149.0) == Approx(1.0).epsilon(1e-12));
    CHECK(m.timeToNextEvent(149.999) == Approx(0.001).epsilon(1e-9));

    // On arrival at the gate S2 is firing.
    CHECK(m.propulsion(150.0).thrust_N > 0.0);
}

TEST_CASE("S2 burnout cuts thrust at the event, with no overshoot step", "[rocket][events]")
{
    auto m = makeModel();
    m.fuelState().stg1FuelUsed_kg = RocketStageModel::kStg1MaxFuel_kg;
    m.fuelState().staged = true;
    m.stg2IgnitionTime_s = 0.0;
    constexpr double remaining_kg = 321.0;
    m.fuelState().stg2FuelUsed_kg = RocketStageModel::kStg2MaxFuel_kg - remaining_kg;

    const auto p = m.propulsion(10.0);
    REQUIRE(p.thrust_N > 0.0);

    const double tEvent = m.timeToNextEvent(10.0);
    CHECK(tEvent == Approx(remaining_kg / p.mdot_kgs).epsilon(1e-12));

    m.advance(tEvent, p.mdot_kgs);
    CHECK(m.fuelState().stg2FuelUsed_kg == RocketStageModel::kStg2MaxFuel_kg);
    CHECK(m.propulsion(10.0 + tEvent).thrust_N == 0.0);
    CHECK(m.timeToNextEvent(10.0 + tEvent) == std::numeric_limits<double>::infinity());
}

TEST_CASE("The mid-step fuel state is the midpoint of the step and never passes capacity", "[rocket][events]")
{
    auto m = makeModel();
    m.fuelState().stg1FuelUsed_kg = 1000.0;

    const auto mid = m.midStepFuel(0.2, 1500.0);
    CHECK(mid.stg1FuelUsed_kg == Approx(1000.0 + 0.5 * 1500.0 * 0.2));
    CHECK(mid.stg2FuelUsed_kg == 0.0);

    // The inertia DML at the midpoint lies between the values at the two ends.
    const double m0 = m.inertialParameters().mass_kg;
    auto end = m.fuelState();
    end.stg1FuelUsed_kg += 1500.0 * 0.2;
    const double m1 = m.inertialParameters(end).mass_kg;
    const double mm = m.inertialParameters(mid).mass_kg;
    CHECK(mm == Approx(0.5 * (m0 + m1)).epsilon(1e-9)); // mass is linear in propellant used

    m.fuelState().stg1FuelUsed_kg = RocketStageModel::kStg1MaxFuel_kg - 1.0;
    CHECK(m.midStepFuel(10.0, 1500.0).stg1FuelUsed_kg == RocketStageModel::kStg1MaxFuel_kg);
}

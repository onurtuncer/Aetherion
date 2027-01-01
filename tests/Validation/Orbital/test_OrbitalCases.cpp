// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// test_OrbitalCases.cpp
//
// All 26 orbital check cases of NASA/TM-2015-218675, eight hours each, against
// NASA's simulations (ADR-0018). data/Orbital_checkcases/README.md says what the
// reference data are; doc/examples/orbital_cases.rst has the results.
// ------------------------------------------------------------------------------

#include "OrbitalCases.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <string>
#include <vector>

using namespace OrbitalCases;

namespace {

    const std::filesystem::path kData = AETHERION_DATA_DIR;

    struct Tolerance
    {
        double position_m, attitude_deg;
    };

    /// To the closest of NASA's simulations. Without drag and harmonics all programs solve the same equations, and the
    /// data have 0.1 mm. The others follow from what the programs do differently.
    Tolerance tolerance(const Case& c)
    {
        if (c.id == "11") return { 1.0, 1e-2 };
        if (c.air == Air::Met) return { 1.5, 1e-7 }; // 0.06 % of the density
        if (c.id == "06C" || c.id == "06D") return { 1e-2, 1e-5 };
        if (c.degree > 0) return { 2e-2, 1e-6 };
        return { 2e-4, c.gravityGradient ? 1e-4 : 1e-6 };
    }

    /// Not comparable: 5B of A is empty, and 6A of D has no drag.
    bool usable(const History& h)
    {
        return !(h.caseId == "05B" && h.sim == "A") && !(h.caseId == "06A" && h.sim == "D");
    }

} // namespace

TEST_CASE("NASA orbital cases: every case agrees with NASA's simulations", "[nasa][orbit]")
{
    const auto histories = readHistories(kData / "Orbital_checkcases/states.csv");
    const auto all = cases();
    REQUIRE(all.size() == 26);
    for (const auto& c : all) {
        DYNAMIC_SECTION("case " << c.id)
        {
            const auto mine = fly(c, 10.0, kData);
            std::vector<const History*> nasa;
            for (const auto& h : histories)
                if (h.caseId == c.id && usable(h)) nasa.push_back(&h);
            REQUIRE(nasa.size() >= 2);

            std::vector<double> position, attitude;
            double spread = 0.0;
            for (const auto* h : nasa) {
                const auto d = compare(mine, h->states);
                position.push_back(d.position_m);
                attitude.push_back(d.attitude_deg);
                for (const auto* other : nasa) spread = std::max(spread, compare(h->states, other->states).position_m);
            }
            std::ranges::sort(position);
            std::ranges::sort(attitude);
            CAPTURE(position, attitude, spread);
            CHECK(position.at(0) < tolerance(c).position_m);
            CHECK(attitude.at(0) < tolerance(c).attitude_deg);
            // And no outlier: the second closest is as close as NASA's programs are to each other, and the
            // data have 0.1 mm.
            CHECK(position.at(1) < spread + 2e-4);
        }
    }
}

TEST_CASE("NASA orbital cases: the initial states follow from the definitions", "[nasa][orbit]")
{
    for (const auto& h : readHistories(kData / "Orbital_checkcases/states.csv")) {
        if (!usable(h)) continue;
        const auto all = cases();
        const auto c = std::ranges::find(all, h.caseId, &Case::id);
        REQUIRE(c != all.end());
        const auto d = compare({ initialState(*c) }, { h.states.at(0) });
        CAPTURE(h.caseId, h.sim);
        CHECK(d.position_m < 1e-3);
        CHECK(d.attitude_deg < 2e-5);
        if (h.states.at(0).omega.norm() > 0.0) CHECK(d.rate_deg_s < 1e-8); // D writes zero at t = 0 in many cases
    }
}

TEST_CASE("NASA orbital cases: density and temperature of cases 5A to 5C", "[nasa][orbit][thermosphere]")
{
    const auto samples = readAtmosphere(kData / "Orbital_checkcases/atmosphere.csv");
    using VF = RigidBody::VectorField<CentralGravityPolicy>;
    using Stepper = RigidBody::SixDoFStepper<VF, 7,
        ODE::RKMK::Integrators::ExplicitDop853_RKMK_ProductSE3<RigidBody::KinematicsXiField, VF, 7>>;
    const Stepper stepper(VF(inertia(Body::Sphere), CentralGravityPolicy{ .mu = kMu }));
    const auto orientation = earth();
    for (const auto& c : cases()) {
        if (!c.id.starts_with("05")) continue;
        const Environment::MarshallThermosphere air(c.activity, kEpoch, Environment::DayCount::WholeDaysFromOne);
        const auto first = initialState(c);
        RigidBody::StateD s{};
        s.g = Math::Lie::SE3<double>{ Matrix3d::Identity(), first.r };
        s.nu_B << 0.0, 0.0, 0.0, first.v;
        s.m = 1.0;
        int count = 0;
        double density = 0.0, temperature = 0.0;
        for (const auto& a : samples) {
            if (a.caseId != c.id) continue;
            REQUIRE(a.t == 60.0 * count);
            const Vector3d x = orientation.fixedFromInertial(a.t) * s.g.p;
            const auto state = air.evaluate(Environment::Vec3<double>{ x.x(), x.y(), x.z() }, a.t);
            density = std::max(density, std::abs((state.density_kg_m3 / a.density) - 1.0));
            temperature = std::max(temperature, std::abs(state.temperature_K - a.temperature));
            s = Stepper::unpack(stepper.step(a.t, s, 60.0));
            ++count;
        }
        CAPTURE(c.id, density, temperature);
        CHECK(count == 481);
        CHECK(density < 1e-3);
        CHECK(temperature < 2e-3);
    }
}

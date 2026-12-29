// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// The rocket ascent study (src/Examples/RocketAscentEkf, ADR-0009) through
// stage-1 burnout and staging: 0 to 45 s of Scenario 17, flown with a coarse
// plant step to keep the test short.
//
//   1. The truth is one the filter can follow: attitude continuous through
//      staging, and the ideal IMU reproduces it by dead reckoning.
//   2. With the covariance reset the two conventions are one filter on it.
//   3. The mixed-precision filter of the study is InvariantEKF when its
//      covariance scalar is double, and keeps the covariance in float32 when
//      it is left-invariant.
//   4. A GNSS outage changes nothing before it starts, and the filter recovers
//      after it.
// ------------------------------------------------------------------------------

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>

#include "../../src/Examples/RocketAscentEkf/AscentStudy.h"

#ifndef AETHERION_TWOSTAGE_DML_DIR
#define AETHERION_TWOSTAGE_DML_DIR ""
#endif

using namespace Aetherion::Examples::RocketAscentEkf;
using namespace Aetherion::Estimation;

namespace {
    constexpr auto RI = ErrorConvention::RightInvariant;
    constexpr auto LI = ErrorConvention::LeftInvariant;
    constexpr auto Full = CovarianceReset::Full;

    const AscentTruth& ascent()
    {
        static const AscentTruth truth = flyScenario17(AETHERION_TWOSTAGE_DML_DIR, 45.0, 0.01, 0.01);
        return truth;
    }

    /// Largest relative difference of the NEES of two runs, record by record.
    double neesDifference(const Run& a, const Run& b)
    {
        REQUIRE(a.finite);
        REQUIRE(b.finite);
        REQUIRE(a.rows.size() == b.rows.size());
        double worst = 0.0;
        for (std::size_t i = 0; i < a.rows.size(); ++i)
            worst = std::max(worst, std::abs(a.rows[i].nees - b.rows[i].nees) / b.rows[i].nees);
        return worst;
    }
} // namespace

TEST_CASE("Rocket ascent truth: continuous attitude, and an IMU that reproduces it", "[rocket][estimation]")
{
    const AscentTruth& truth = ascent();
    REQUIRE(truth.steps() == 4500);
    // Past staging (37.4 s), on the ballistic coast.
    CHECK(truth.altitude_m.back() > 2.0e4);

    // The velocity-direction attitude of scripts/iekf_convention_mc.py turned by up to 2.3 rad in one step here.
    double turn = 0.0;
    for (const auto& u : truth.imu)
        turn = std::max(turn, u.gyro_rad_s.norm() * truth.dt);
    INFO("largest rotation in one step " << turn << " rad");
    CHECK(turn < 5e-3);

    const StrapdownProcessModel<double> model(truth.frame);
    EstimationState<double> x = truth.x.front();
    for (const auto& u : truth.imu)
        x = model.propagate(x, u, truth.dt);
    INFO("dead reckoning after 45 s: " << (x.X.p - truth.x.back().X.p).norm() << " m, "
                                       << (x.X.v - truth.x.back().X.v).norm() << " m/s");
    CHECK((x.X.p - truth.x.back().X.p).norm() < 0.2);
    CHECK((x.X.v - truth.x.back().X.v).norm() < 0.01);
    CHECK((x.X.R - truth.x.back().X.R).norm() < 1e-6);
}

TEST_CASE("Rocket ascent: with the covariance reset the conventions are one filter", "[rocket][estimation][reset]")
{
    const Settings s;
    const double with =
        neesDifference(flyFilter<double, double, RI, Full>(ascent(), s, 1), flyFilter<double, double, LI, Full>(ascent(), s, 1));
    INFO("largest relative NEES difference " << with);
    CHECK(with < 1e-2);
}

TEST_CASE("Rocket ascent: the mixed-precision filter", "[rocket][estimation][float32]")
{
    const Settings s;
    const Run reference = flyFilter<double, double, LI, Full>(ascent(), s, 1);
    const Run sameScalar = flyFilter<double, double, LI, Full, kGnssUpdate, true>(ascent(), s, 1);
    CHECK(neesDifference(sameScalar, reference) < 1e-6);
    CHECK((sameScalar.final.X.p - reference.final.X.p).norm() < 1e-6);

    const Run onceLibrary = flyFilter<double, double, LI, Full, GnssUpdate::SinglePass>(ascent(), s, 1);
    const Run onceMixed = flyFilter<double, double, LI, Full, GnssUpdate::SinglePass, true>(ascent(), s, 1);
    CHECK(neesDifference(onceMixed, onceLibrary) < 1e-6);
    CHECK(neesDifference(onceLibrary, reference) > 1e-6); // the option reaches the filter

    const Run mixed = flyFilter<double, float, LI, Full>(ascent(), s, 1);
    const double d = neesDifference(mixed, reference);
    INFO("float32 covariance, left-invariant: largest relative NEES difference " << d);
    CHECK(d < 1e-3);
}

TEST_CASE("Rocket ascent: a GNSS outage", "[rocket][estimation][outage]")
{
    Settings s;
    const Run without = flyFilter<double, double, LI, Full>(ascent(), s, 1);
    s.outageStart = 20.0;
    s.outageEnd = 40.0;
    const Run with = flyFilter<double, double, LI, Full>(ascent(), s, 1);
    REQUIRE(with.finite);
    REQUIRE(with.rows.size() == without.rows.size());

    double before = 0.0, atTheEnd = 0.0;
    for (std::size_t i = 0; i < with.rows.size(); ++i)
    {
        const Row& a = with.rows[i];
        const Row& b = without.rows[i];
        if (a.t <= 20.0)
            before = std::max(before, std::abs(a.position - b.position)); // the same measurements, so the same filter
        if (a.t <= 40.0)
            atTheEnd = a.position;
    }
    INFO("position error at the end of the outage " << atTheEnd << " m, at 45 s " << with.rows.back().position << " m");
    CHECK(before == 0.0);
    CHECK(atTheEnd > 5.0);
    CHECK(with.rows.back().position < 1.5);
}

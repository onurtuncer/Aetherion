// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// test_F16StepSensitivity.cpp
//
// The derivative of one step of the F-16 plant at trim (ADR-0011): each block
// against centred differences of complete steps, with the controls and gusts
// named by the vehicle model.
// ------------------------------------------------------------------------------

#include <catch2/catch_test_macros.hpp>
#include <cppad/cppad.hpp>

#include <Aetherion/FlightDynamics/Policies/F16/F16Types.h>
#include <Aetherion/FlightDynamics/Trim/TrimBodyRates.h>
#include <Aetherion/FlightDynamics/Trim/TrimSolver.h>
#include <Aetherion/FlightDynamics/Trim/TrimWeight.h>
#include <Aetherion/ODE/RKMK/Core/StepLinearization.h>
#include <Aetherion/RigidBody/BuildInitialState.h>
#include <Aetherion/RigidBody/Config.h>
#include <Aetherion/RigidBody/SixDofStepper.h>
#include <Aetherion/RigidBody/State.h>
#include <Aetherion/RigidBody/StateLayout.h>
#include <Aetherion/Serialization/DAVEML/LoadInertiaFromDAVEML.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

using namespace Aetherion;

#ifndef DAVEML_F16_AERO_FILE
#define DAVEML_F16_AERO_FILE ""
#endif
#ifndef DAVEML_F16_PROP_FILE
#define DAVEML_F16_PROP_FILE ""
#endif

namespace {

    using F16VF = Examples::F16SteadyFlight::F16VF;
    using Stepper = RigidBody::SixDoFStepper<F16VF>;
    using ODE::RKMK::Core::TapeCoordinate;

    std::string siblingFile(const std::string& path, const std::string& name)
    {
        const auto slash = path.find_last_of("/\\");
        return (slash == std::string::npos ? std::string() : path.substr(0, slash + 1)) + name;
    }

    /// Set the controls [deg, %], with the named input moved by d [SI].
    void set(F16VF& vf, const std::string& name, double d, std::array<double, 4> controls)
    {
        Environment::GustState gust{};
        auto [el, ail, rdr, pwr] = controls;
        const double deg = 180.0 / std::numbers::pi;
        if (name == "elevator") el += deg * d;
        if (name == "aileron") ail += deg * d;
        if (name == "rudder") rdr += deg * d;
        if (name == "throttle") pwr += 100.0 * d;
        if (name == "gust_u") gust.u_mps = d;
        if (name == "gust_v") gust.v_mps = d;
        if (name == "gust_w") gust.w_mps = d;
        if (name == "gust_p") gust.p_rad_s = d;
        if (name == "gust_q") gust.q_rad_s = d;
        if (name == "gust_r") gust.r_rad_s = d;
        vf.aero.setControls(el, ail, rdr);
        vf.thrust.pwr_pct = pwr;
        vf.aero.setGust(gust);
        vf.thrust.setGust(gust);
    }

    RigidBody::StateD moved(const RigidBody::StateD& s, const Eigen::VectorXd& a)
    {
        RigidBody::StateD m = s;
        m.g = s.g * Math::Lie::SE3<double>::Exp(Eigen::Matrix<double, 6, 1>(a.head<6>()));
        m.nu_B += a.segment<6>(6);
        m.m += a(12);
        return m;
    }

    Eigen::VectorXd difference(const RigidBody::StateD& a, const RigidBody::StateD& b)
    {
        const Eigen::Matrix3d E = a.g.R.transpose() * b.g.R;
        Eigen::VectorXd d(13);
        d << 0.5 * (E(2, 1) - E(1, 2)), 0.5 * (E(0, 2) - E(2, 0)), 0.5 * (E(1, 0) - E(0, 1)),
            a.g.R.transpose() * (b.g.p - a.g.p), b.nu_B - a.nu_B, b.m - a.m;
        return d;
    }
}

TEST_CASE("F16 plant: the derivative of a step at trim, column by column", "[f16][sensitivity]")
{
    const std::string aeroFile = DAVEML_F16_AERO_FILE;
    const std::string propFile = DAVEML_F16_PROP_FILE;
    REQUIRE_FALSE(aeroFile.empty());
    REQUIRE_FALSE(propFile.empty());

    constexpr double kFt_m = 0.3048;
    constexpr double kDeg = std::numbers::pi / 180.0;
    constexpr double kLat = 36.01917, kLon = -75.67444, kHeading = 45.0, kAlt_ft = 10013.0, kVt_fps = 565.685, kXcg_ft = 1.132;

    const auto ip = Serialization::LoadInertiaFromDAVEML(siblingFile(aeroFile, "F16_inertia.dml"));
    const auto aero = std::make_shared<const Serialization::DAVEMLAeroModel>(aeroFile);
    const auto prop = std::make_shared<const Serialization::DAVEMLPropModel>(propFile);

    const double vt = kVt_fps * kFt_m;
    const double vN = vt * std::cos(kHeading * kDeg), vE = vt * std::sin(kHeading * kDeg);
    FlightDynamics::TrimInputs tin{};
    tin.vt_fps = kVt_fps;
    tin.alt_ft = kAlt_ft;
    tin.weight_lbf = FlightDynamics::LevelFlightTrimWeight_lbf(ip.mass_kg, kLat, kAlt_ft * kFt_m, vN, vE);
    tin.bodyRates = FlightDynamics::LevelFlightBodyRates(kLat, kAlt_ft * kFt_m, vN, vE, kHeading, 0.0, 0.0);
    const FlightDynamics::TrimSolver solver(*aero, *prop, kXcg_ft);
    const FlightDynamics::TrimPoint trim = solver.solve(tin);
    REQUIRE(trim.converged);

    RigidBody::Config cfg{};
    cfg.pose.lat_deg = kLat;
    cfg.pose.lon_deg = kLon;
    cfg.pose.alt_m = kAlt_ft * kFt_m;
    cfg.pose.azimuth_deg = kHeading;
    cfg.pose.zenith_deg = 90.0 - trim.alpha_deg;
    cfg.pose.roll_deg = 0.0;
    cfg.velocityNED.north_mps = vN;
    cfg.velocityNED.east_mps = vE;
    cfg.velocityNED.down_mps = 0.0;
    cfg.bodyRates = FlightDynamics::LevelFlightBodyRates(kLat, kAlt_ft * kFt_m, vN, vE, kHeading, trim.alpha_deg, 0.0);
    cfg.inertialParameters = ip;
    const auto x0 = RigidBody::BuildInitialStateVector(cfg, 0.0);
    using L = RigidBody::StateLayout;
    RigidBody::StateD s{};
    s.g.p = Eigen::Vector3d(x0[L::IDX_P], x0[L::IDX_P + 1], x0[L::IDX_P + 2]);
    s.g.R = (Eigen::Quaterniond(x0[L::IDX_Q], x0[L::IDX_Q + 1], x0[L::IDX_Q + 2], x0[L::IDX_Q + 3]).normalized()).toRotationMatrix();
    s.nu_B << x0[L::IDX_W], x0[L::IDX_W + 1], x0[L::IDX_W + 2], x0[L::IDX_V], x0[L::IDX_V + 1], x0[L::IDX_V + 2];
    s.m = x0[L::IDX_M];
    const F16VF field(ip, FlightDynamics::J2GravityPolicy{},
        FlightDynamics::F16AeroPolicy(aero, trim.el_deg, 0.0, 0.0, kXcg_ft * kFt_m),
        FlightDynamics::F16PropPolicy(prop, trim.pwr_pct));

    ODE::RKMK::Core::NewtonOptions opt{};
    opt.abs_tol = 1e-13;
    opt.rel_tol = 1e-14;
    Stepper stepper(field, opt);

    ODE::RKMK::Core::SensitivityRequest request;
    for (const auto& c : field.tapeCoordinates())
        (c.name.starts_with("gust") ? request.parameters : request.controls).push_back(c);
    REQUIRE(request.controls.size() == 4);   // elevator, aileron, rudder, throttle
    REQUIRE(request.parameters.size() == 6); // the gust, stored twice, is one set of coordinates
    CHECK(request.parameters[0].slots.size() == 2);
    CHECK(request.parameters[3].slots.size() == 1); // the engine has no use for angular gusts

    const double h = 0.02;
    // The trim sits on breakpoints of the tables: sideslip and the lateral
    // controls are zero, and their tables have a knot there.
    const auto atTrim = stepper.linearize(0.0, s, h, request);
    INFO("at trim: " << to_string(atTrim->status()) << ", " << atTrim->diagnostics().detail);
    CHECK(atTrim->step().converged);
    CHECK(atTrim->status() == ODE::RKMK::Core::SensitivityStatus::NonsmoothPoint);

    // A little sideslip and lateral control moves it off them.
    s.nu_B(4) += 3.0;
    const double ail0 = 1.0;
    const double rdr0 = -1.0;
    stepper.vectorField().aero.setControls(trim.el_deg, ail0, rdr0);
    const auto lin = stepper.linearize(0.0, s, h, request);
    INFO("off the knots: " << to_string(lin->status()) << ", " << lin->diagnostics().detail);
    REQUIRE(lin->ok());
    CHECK(stepper.describes(lin, 0.0, s, h));

    Eigen::MatrixXd D(13, 23);
    D << lin->A(), lin->B(), lin->P();
    std::vector<std::string> names;
    for (const auto* list : { &lin->layout().state, &lin->layout().controls, &lin->layout().parameters })
        for (const TapeCoordinate& c : *list) names.push_back(c.name);
    REQUIRE(names.size() == 23);
    CHECK(names[6] == "omega_x");

    const auto take = [&](int j, double d) {
        Stepper other(field, opt);
        const std::string name = j < 13 ? std::string() : names[static_cast<std::size_t>(j)];
        set(other.vectorField(), name, d, { trim.el_deg, ail0, rdr0, trim.pwr_pct });
        const auto r = other.step(0.0, j < 13 ? moved(s, d * Eigen::VectorXd::Unit(13, j)) : s, h);
        REQUIRE(r.converged);
        return Stepper::unpack(r);
    };
    const RigidBody::StateD mid = take(0, 0.0);
    for (int j = 0; j < 23; ++j) {
        // Per block of rows (rotation, translation, rates, velocity, mass),
        // because they are in different units. ECI positions are 6.4e6 m, so
        // the translation rows of a difference carry 1e-9 m / e of rounding.
        Eigen::VectorXd best = Eigen::VectorXd::Constant(13, 1e9);
        for (const double e : { 1e-1, 1e-2, 1e-3, 1e-4 }) {
            double d = e;
            if (j < 3) d = 0.1 * e;
            if (j >= 3 && j < 6) d = 100.0 * e;
            const Eigen::VectorXd fd = (difference(mid, take(j, d)) - difference(mid, take(j, -d))) / (2.0 * d);
            best = best.cwiseMin((fd - D.col(j)).cwiseAbs());
        }
        INFO("column " << names[static_cast<std::size_t>(j)] << "\nderivative " << D.col(j).transpose()
                       << "\ndifference " << best.transpose());
        for (const auto& [first, count] : { std::pair{ 0, 3 }, { 3, 3 }, { 6, 3 }, { 9, 3 }, { 12, 1 } }) {
            const double size = D.col(j).segment(first, count).cwiseAbs().maxCoeff();
            const double floor = first == 3 ? 1e-7 : 1e-9;
            CHECK(best.segment(first, count).maxCoeff() <= 1e-6 * size + floor);
        }
    }

    // Elevator: trailing edge down (positive) pitches the nose down.
    CHECK(lin->B()(7, 0) < 0.0);
    // Throttle: more thrust, more forward speed.
    CHECK(lin->B()(9, 3) > 0.0);
}

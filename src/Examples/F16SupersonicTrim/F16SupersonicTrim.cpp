// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// F16SupersonicTrim.cpp  —  NASA TM-2015-218675 Atmospheric Check-Case 12
//
// F-16 supersonic steady straight-and-level flight at Mach ≈ 2.01, 30 013 ft.
// Open-loop simulation: controls held at trim values, no autopilot.
//
// Reuses F16SteadyFlightSimulator unchanged — same physics, different IC.
//

#include <Aetherion/Environment/WGS84.h>
#include <Aetherion/Examples/F16SupersonicTrim/F16SupersonicTrimApplication.h>

#include <Aetherion/Examples/F16SteadyFlight/F16SteadyFlightSimulator.h>

#include <Aetherion/Simulation/Log.h>
#include <Aetherion/Simulation/SnapshotTraits.h>
#include <Aetherion/RigidBody/BuildInitialState.h>
#include <Aetherion/FlightDynamics/Trim/TrimSolver.h>
#include <Aetherion/FlightDynamics/Trim/TrimBodyRates.h>
#include <Aetherion/FlightDynamics/Trim/TrimWeight.h>
#include <Aetherion/Serialization/DAVEML/DAVEMLAeroModel.h>
#include <Aetherion/Serialization/DAVEML/DAVEMLPropModel.h>
#include <Aetherion/Serialization/DAVEML/LoadInertiaFromDAVEML.h>
#include <Aetherion/RigidBody/Config.h>
#include <Aetherion/RigidBody/GeodeticPoseNED.h>
#include <Aetherion/RigidBody/StateLayout.h>
#include <Aetherion/Environment/Atmosphere.h>

#include <numbers>
#include <cmath>
#include <stdexcept>

// ── DML file paths — injected by CMake ───────────────────────────────────────
// AV Rule 30 deviation (#define for constants): see CODING_STANDARDS.md,
// Pre-Processing Directives.
#ifndef F16_INERTIA_FILE
#define F16_INERTIA_FILE ""
#endif
#ifndef F16_AERO_FILE
#define F16_AERO_FILE ""
#endif
#ifndef F16_PROP_FILE
#define F16_PROP_FILE ""
#endif

// ── NASA Check-Case 12 initial conditions ─────────────────────────────────────
namespace {
    constexpr double kLat_deg = 36.01917; // Kitty Hawk, NC
    constexpr double kLon_deg = -75.67444;
    constexpr double kAlt_ft = 30013.0;         // supersonic altitude
    constexpr double kAlt_m = kAlt_ft * 0.3048; // 9 147.5624 m

    constexpr double kHeading_deg = 45.0; // NE (same as Case 11)
    constexpr double kRoll_deg = 0.0;     // wings-level, as NASA sims 04/05 (sim 02 starts at −0.172°)

    // NE velocity components in ft/s: v_N = v_E = 1414.2 ft/s
    // → TAS = √(vN² + vE²) = 1414.2 × √2 ≈ 1999.967 ft/s ≈ Mach 2.01 at 30 013 ft
    constexpr double kVelocity_fps = 1414.200033;
    constexpr double kVelocity_mps = kVelocity_fps * 0.3048; // ≈ 430.906 m/s

    // True airspeed: 2000 ft/s ≈ 1184.96 KTAS
    // Using the exact NASA initial condition: TAS = vN × √2
    constexpr double kTAS_fps = kVelocity_fps * std::numbers::sqrt2;

    constexpr double kLbf_N = 4.448221615260751;
    constexpr double kFtLbf_Nm = 1.355817948329279;

    // CG at 35 % MAC, aero reference at 25 % MAC, MAC = 11.32 ft
    constexpr double kXcgFromAC_m = (35.0 - 25.0) / 100.0 * 11.32 * 0.3048;
}

namespace Aetherion::Examples::F16SupersonicTrim {

    using Sim = F16SteadyFlight::F16SteadyFlightSimulator;

    // ── logStartupBanner ──────────────────────────────────────────────────────────

    void F16SupersonicTrimApplication::logStartupBanner() const
    {
        AE_CORE_INFO("=======================================================");
        AE_CORE_INFO("Aetherion - NASA TM-2015-218675 Atmospheric Check-Case 12");
        AE_CORE_INFO("F-16 supersonic steady straight-and-level flight");
        AE_CORE_INFO("  Location : {:.5f} N, {:.5f} E  (Kitty Hawk, NC)", kLat_deg, kLon_deg);
        AE_CORE_INFO("  Altitude : {:.0f} ft ({:.2f} m)", kAlt_ft, kAlt_m);
        AE_CORE_INFO("  Heading  : {:.1f} deg NE", kHeading_deg);
        AE_CORE_INFO("  TAS      : {:.3f} ft/s  ({:.2f} KTAS)",
            kTAS_fps, kTAS_fps / 1.68781);
        AE_CORE_INFO("=======================================================");
    }

    // ── writeCsvHeader ────────────────────────────────────────────────────────────

    void F16SupersonicTrimApplication::writeCsvHeader(std::ofstream& csv) const
    {
        Simulation::Snapshot2Traits::write_header(csv);
    }

    // ── prepareSimulation ─────────────────────────────────────────────────────────

    void F16SupersonicTrimApplication::prepareSimulation() const
    {
        const auto& simCfg = getConfig();

        // ── 1. Load inertia ───────────────────────────────────────────────────────
        const std::string inertiaPath = F16_INERTIA_FILE;
        if (inertiaPath.empty())
            throw std::runtime_error("F16_INERTIA_FILE not configured.");
        AE_CORE_INFO("Loading inertia from '{}'", inertiaPath);
        const RigidBody::InertialParameters ip = Serialization::LoadInertiaFromDAVEML(inertiaPath);
        AE_CORE_INFO("  mass = {:.4f} kg  ({:.4f} slug)", ip.mass_kg, ip.mass_kg / 14.5939);
        AE_CORE_INFO("  Ixx={:.1f}  Iyy={:.1f}  Izz={:.1f}  Ixz={:.1f}  [kg·m²]",
            ip.Ixx, ip.Iyy, ip.Izz, ip.Ixz);

        // ── 2. Load aero and prop models ──────────────────────────────────────────
        const std::string aeroPath = F16_AERO_FILE;
        const std::string propPath = F16_PROP_FILE;
        if (aeroPath.empty() || propPath.empty())
            throw std::runtime_error("F16_AERO_FILE or F16_PROP_FILE not configured.");
        AE_CORE_INFO("Loading aero model from '{}'", aeroPath);
        auto aero_model = std::make_shared<const Serialization::DAVEMLAeroModel>(aeroPath);
        AE_CORE_INFO("Loading prop model from '{}'", propPath);
        auto prop_model = std::make_shared<const Serialization::DAVEMLPropModel>(propPath);

        // ── 3. Trim solver ────────────────────────────────────────────────────────
        // Apparent weight at the trim point: J2 attraction — the same gravity
        // J2GravityPolicy applies during integration — less the centripetal relief of
        // level flight over the rotating Earth.  Trimming against the static weight
        // would leave the vehicle with excess lift on the first step.
        const double weight_lbf = FlightDynamics::LevelFlightTrimWeight_lbf(
            ip.mass_kg, kLat_deg, kAlt_m, kVelocity_mps, kVelocity_mps);
        FlightDynamics::TrimInputs tin{};
        tin.vt_fps = kTAS_fps;
        tin.alt_ft = kAlt_ft;
        tin.weight_lbf = weight_lbf;
        // Aero damping at the rate F16AeroPolicy will actually see — the transport
        // rate.  Pitch attitude is not known yet and q does not depend on it.
        tin.bodyRates = FlightDynamics::LevelFlightBodyRates(
            kLat_deg, kAlt_m, kVelocity_mps, kVelocity_mps, kHeading_deg, 0.0, kRoll_deg);

        AE_CORE_INFO("Running trim solver  (W = {:.1f} lbf,  V = {:.3f} ft/s,  h = {:.0f} ft) ...",
            weight_lbf, kTAS_fps, kAlt_ft);
        const double xcg_ft = kXcgFromAC_m / FlightDynamics::TrimSolver::kFt_m;
        FlightDynamics::TrimSolver solver(*aero_model, *prop_model, xcg_ft);
        const FlightDynamics::TrimPoint trim = solver.solve(tin);

        if (!trim.converged)
            throw std::runtime_error("Trim solver did not converge.");

        AE_CORE_INFO("Trim converged:");
        AE_CORE_INFO("  alpha = {:.4f} deg", trim.alpha_deg);
        AE_CORE_INFO("  el    = {:.4f} deg", trim.el_deg);
        AE_CORE_INFO("  pwr   = {:.4f} %%", trim.pwr_pct);
        AE_CORE_INFO("  |r|   = {:.3e} lbf", trim.residual_norm);

        // ── Propulsive wrench at trim ─────────────────────────────────────────────
        {
            const double a_fps = Environment::US1976Atmosphere(kAlt_m).a / FlightDynamics::TrimSolver::kFt_m;
            const double mach = kTAS_fps / a_fps;

            Serialization::DAVEMLPropModel::Inputs<double> pi{};
            pi.pwr_pct = trim.pwr_pct;
            pi.alt_ft = kAlt_ft;
            pi.mach = mach;
            const auto po = prop_model->evaluate<double>(pi);

            AE_CORE_INFO("Propulsive wrench at trim  (Mach = {:.4f}):", mach);
            AE_CORE_INFO("  Fx = {:.1f} N  ({:.1f} lbf)",
                po.fx_N, po.fx_N / kLbf_N);
            AE_CORE_INFO("  Fy = {:.4f} N,  Fz = {:.4f} N", po.fy_N, po.fz_N);
            AE_CORE_INFO("  My = {:.2f} N·m  ({:.2f} ft·lbf)",
                po.my_Nm, po.my_Nm / kFtLbf_Nm);
            AE_CORE_INFO("  Mx = {:.4f} N·m,  Mz = {:.4f} N·m", po.mx_Nm, po.mz_Nm);
        }

        // ── 4. Build initial state ────────────────────────────────────────────────
        RigidBody::Config cfg{};
        cfg.pose.lat_deg = kLat_deg;
        cfg.pose.lon_deg = kLon_deg;
        cfg.pose.alt_m = kAlt_m;
        cfg.pose.azimuth_deg = kHeading_deg;
        cfg.pose.zenith_deg = 90.0 - trim.alpha_deg;
        cfg.pose.roll_deg = kRoll_deg;
        cfg.velocityNED.north_mps = kVelocity_mps;
        cfg.velocityNED.east_mps = kVelocity_mps;
        cfg.velocityNED.down_mps = 0.0;
        // Attitude held fixed against the local-level frame, which tips forward at the
        // transport rate as the vehicle moves over the curved Earth.
        cfg.bodyRates = FlightDynamics::LevelFlightBodyRates(
            kLat_deg, kAlt_m, kVelocity_mps, kVelocity_mps, kHeading_deg, trim.alpha_deg, kRoll_deg);
        cfg.inertialParameters = ip;

        const double theta0 = computeInitialERA(simCfg.startTime);
        const RigidBody::StateD x0 = buildInitialState(cfg, theta0);
        AE_CORE_INFO("Initial ECI position = [{:.3f}, {:.3f}, {:.3f}] m",
            x0.g.p.x(), x0.g.p.y(), x0.g.p.z());

        m_Simulator = constructSimulator(ip, trim, aero_model, prop_model, x0, theta0,
            kXcgFromAC_m);
    }

    // ── writeInitialSnapshot ──────────────────────────────────────────────────────

    void F16SupersonicTrimApplication::writeInitialSnapshot(std::ofstream& csv) const
    {
        const auto s2 = m_Simulator->snapshot2();
        Simulation::Snapshot2Traits::write_row(csv, s2);
        AE_CORE_INFO("t={:.6f} s  alt={:.3f} m  TAS={:.4f} m/s  Mach={:.4f}",
            s2.time, s2.altitudeMsl_m, s2.trueAirspeed_m_s, s2.mach);
    }

    // ── stepAndRecord ─────────────────────────────────────────────────────────────

    auto F16SupersonicTrimApplication::stepAndRecord(
        std::ofstream& csv, double h, bool doWrite) const -> StepObservation
    {
        const auto res = m_Simulator->step(h);
        const auto s2 = m_Simulator->snapshot2();

        if (doWrite)
            Simulation::Snapshot2Traits::write_row(csv, s2);

        AE_CORE_TRACE("  t={:.4f} s  alt={:.2f} m  TAS={:.4f} m/s  Mach={:.4f}",
            s2.time, s2.altitudeMsl_m, s2.trueAirspeed_m_s, s2.mach);

        return StepObservation{
            .time_s = s2.time,
            .altitude_m = s2.altitudeMsl_m,
            .speed_mps = s2.feVelocity_m_s.norm(),
            .latitude_rad = s2.latitude_rad,
            .longitude_rad = s2.longitude_rad,
            .converged = res.converged,
            .residual = ODE::RKMK::ResidualNorm(res),
            .error_over_limit = ODE::RKMK::ErrorOverLimit(res),
        };
    }

    // ── logFinalSummary ───────────────────────────────────────────────────────────

    void F16SupersonicTrimApplication::logFinalSummary() const
    {
        const auto s2 = m_Simulator->snapshot2();
        constexpr double kToDeg = 180.0 / std::numbers::pi;

        AE_CORE_INFO("=======================================================");
        AE_CORE_INFO("Simulation complete.");
        AE_CORE_INFO("  Final time      : {:.4f} s", s2.time);
        AE_CORE_INFO("  Final altitude  : {:.4f} m  ({:.1f} ft)",
            s2.altitudeMsl_m, s2.altitudeMsl_m / 0.3048);
        AE_CORE_INFO("  Final TAS       : {:.6f} m/s  ({:.2f} KTAS)",
            s2.trueAirspeed_m_s, s2.trueAirspeed_m_s / 0.5144444);
        AE_CORE_INFO("  Final Mach      : {:.6f}", s2.mach);
        AE_CORE_INFO("  Final pitch     : {:.4f} deg", s2.eulerAngle_rad_Pitch * kToDeg);
        AE_CORE_INFO("  Final roll      : {:.4f} deg", s2.eulerAngle_rad_Roll * kToDeg);
        AE_CORE_INFO("  Final latitude  : {:.8f} deg", s2.latitude_rad * kToDeg);
        AE_CORE_INFO("  Final longitude : {:.8f} deg", s2.longitude_rad * kToDeg);
        AE_CORE_INFO("Output written to '{}'", getConfig().outputFileName);
        AE_CORE_INFO("=======================================================");
    }

    // ── Private helpers ───────────────────────────────────────────────────────────

    double F16SupersonicTrimApplication::computeInitialERA(double t0) noexcept
    {
        constexpr double kOmegaE = Aetherion::Environment::WGS84::kRotationRate_rad_s;
        return kOmegaE * t0;
    }

    RigidBody::StateD F16SupersonicTrimApplication::buildInitialState(
        const RigidBody::Config& cfg, double theta0)
    {
        const auto x0 = RigidBody::BuildInitialStateVector(cfg, theta0);

        RigidBody::StateD state;
        using Layout = RigidBody::StateLayout;

        state.g.p = Eigen::Vector3d(
            x0[Layout::IDX_P], x0[Layout::IDX_P + 1], x0[Layout::IDX_P + 2]);

        const Eigen::Quaterniond q(
            x0[Layout::IDX_Q], x0[Layout::IDX_Q + 1],
            x0[Layout::IDX_Q + 2], x0[Layout::IDX_Q + 3]);
        state.g.R = q.normalized().toRotationMatrix();

        state.nu_B << x0[Layout::IDX_W], x0[Layout::IDX_W + 1], x0[Layout::IDX_W + 2],
            x0[Layout::IDX_V], x0[Layout::IDX_V + 1], x0[Layout::IDX_V + 2];

        state.m = x0[Layout::IDX_M];
        return state;
    }

    std::unique_ptr<Sim>
    F16SupersonicTrimApplication::constructSimulator(
        const RigidBody::InertialParameters& ip,
        const FlightDynamics::TrimPoint& trim,
        const std::shared_ptr<const Serialization::DAVEMLAeroModel>& aero,
        const std::shared_ptr<const Serialization::DAVEMLPropModel>& prop,
        const RigidBody::StateD& x0,
        double theta0,
        double xcg_from_ac_m)
    {
        AE_CORE_INFO("Constructing F16SupersonicTrim simulator (reuses F16SteadyFlightSimulator)...");
        AE_CORE_INFO("  xcg_from_ac = {:.4f} m  ({:.4f} ft)", xcg_from_ac_m, xcg_from_ac_m / 0.3048);
        return std::make_unique<Sim>(ip, trim, aero, prop, x0, theta0, xcg_from_ac_m);
    }

} // namespace Aetherion::Examples::F16SupersonicTrim

// ── Entry point ───────────────────────────────────────────────────────────────

namespace Aetherion::Simulation {
    Application* CreateApplication(int argc, char** argv)
    {
        return new Examples::F16SupersonicTrim::F16SupersonicTrimApplication(argc, argv);
    }
}

#include <Aetherion/Simulation/EntryPoint.h>

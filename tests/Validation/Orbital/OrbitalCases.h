// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// OrbitalCases.h -- the 26 orbital check cases of NASA/TM-2015-218675, flown
// with the library and compared with NASA's simulations (ADR-0018).
// ------------------------------------------------------------------------------

#pragma once

#include <Aetherion/Environment/Ephemeris.h>
#include <Aetherion/Environment/SphericalHarmonicGravity.h>
#include <Aetherion/Environment/Thermosphere.h>
#include <Aetherion/FlightDynamics/Policies/GravityPolicies.h>
#include <Aetherion/FlightDynamics/Policies/SpaceDragPolicies.h>
#include <Aetherion/FlightDynamics/Policies/SpaceGravityPolicies.h>
#include <Aetherion/ODE/RKMK/Integrators/ExplicitDop853_RKMK_ProductSE3.h>
#include <Aetherion/RigidBody/InertialParameters.h>
#include <Aetherion/RigidBody/SixDofStepper.h>
#include <Aetherion/RigidBody/VectorField.h>

#include <Eigen/Dense>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <numbers>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace OrbitalCases {

    using namespace Aetherion;
    using namespace Aetherion::FlightDynamics;
    using Eigen::Matrix3d;
    using Eigen::Vector3d;

    inline constexpr double kDeg = std::numbers::pi / 180.0;
    inline constexpr double kMu = 3.98600436e14, kMuSun = 1.3271244e20, kMuMoon = 4.90266e12; // Table 73
    inline constexpr int kLeapSeconds = 33;                                                   // the report lists 32; 33 is the value of November 2007
    inline const std::chrono::sys_time<std::chrono::milliseconds> kEpoch =
        std::chrono::sys_days{ std::chrono::year{ 2007 } / 11 / 20 };

    // --- NASA's histories ---------------------------------------------------

    struct State
    {
        double t{};
        Vector3d r, v, omega; ///< Centre of mass in J2000; rate of the body in body axes.
        Matrix3d attitude;    ///< Body to J2000.
    };

    struct History
    {
        std::string caseId, sim;
        std::vector<State> states;
    };

    inline Matrix3d fromEuler321(double roll, double pitch, double yaw)
    {
        return (Eigen::AngleAxisd(yaw, Vector3d::UnitZ()) * Eigen::AngleAxisd(pitch, Vector3d::UnitY()) *
                Eigen::AngleAxisd(roll, Vector3d::UnitX()))
            .toRotationMatrix();
    }

    inline std::vector<std::string> split(const std::string& line)
    {
        std::vector<std::string> words;
        std::istringstream in(line);
        for (std::string w; std::getline(in, w, ',');) words.push_back(w);
        return words;
    }

    inline std::vector<History> readHistories(const std::filesystem::path& file)
    {
        std::ifstream in(file);
        if (!in) throw std::runtime_error("cannot open " + file.string());
        std::vector<History> all;
        std::string line;
        std::getline(in, line);
        while (std::getline(in, line)) {
            const auto w = split(line);
            if (w.size() != 15) throw std::runtime_error("states.csv: " + line);
            if (all.empty() || all.back().caseId != w[0] || all.back().sim != w[1]) all.push_back({ w[0], w[1], {} });
            const auto x = [&](std::size_t i) { return std::stod(w.at(i)); };
            all.back().states.push_back({ x(2), { x(3), x(4), x(5) }, { x(6), x(7), x(8) }, { x(9), x(10), x(11) },
                fromEuler321(x(12), x(13), x(14)) });
        }
        return all;
    }

    struct AirSample
    {
        std::string caseId;
        double t, density, temperature;
    };

    inline std::vector<AirSample> readAtmosphere(const std::filesystem::path& file)
    {
        std::ifstream in(file);
        if (!in) throw std::runtime_error("cannot open " + file.string());
        std::vector<AirSample> all;
        std::string line;
        std::getline(in, line);
        while (std::getline(in, line)) {
            const auto w = split(line);
            all.push_back({ w.at(0), std::stod(w.at(1)), std::stod(w.at(2)), std::stod(w.at(3)) });
        }
        return all;
    }

    // --- The cases (Volume II, Appendix C, with the errata of the case pages) ---

    enum class Body : std::uint8_t
    {
        Iss,
        Sphere,
        Cylinder
    };
    enum class Air : std::uint8_t
    {
        None,
        Constant,
        Met
    };

    /// A load in body axes at the centre of mass, from begin to end.
    struct Pulse
    {
        double begin, end;
        Vector3d torque, force;
    };

    struct Case
    {
        std::string id;
        Body body{ Body::Iss };
        bool elliptical{ false };
        int degree{ 0 }; ///< Of the gravity field; 0 is a point mass.
        bool sunAndMoon{ false };
        Air air{ Air::None };
        Environment::SolarActivity activity{ .f107 = 128.8, .f107Mean = 128.8, .ap = 15.7 };
        bool gravityGradient{ false };
        Matrix3d bodyFromLvlh{ Matrix3d::Identity() };
        bool inertiallyStill{ false };
        Vector3d extraRate{ Vector3d::Zero() }; ///< On top of the rate of the LVLH axes, body axes.
        std::optional<Pulse> pulse;
    };

    /// Rotation of the axes, as the report writes it.
    inline Matrix3d axes(double degrees, const Vector3d& about)
    {
        return Eigen::AngleAxisd(-degrees * kDeg, about).toRotationMatrix();
    }

    inline std::vector<Case> cases()
    {
        const Matrix3d iss = axes(-11.6, Vector3d::UnitY());
        const Matrix3d rod = axes(1.0, Vector3d::UnitZ()) * axes(85.0, Vector3d::UnitY()); // 1-2-3, erratum
        const Environment::SolarActivity low{ .f107 = 70.0, .f107Mean = 70.0, .ap = 0.0 };
        const Environment::SolarActivity high{ .f107 = 250.0, .f107Mean = 250.0, .ap = 25.0 };
        const Pulse turn{ 1000.0, 2000.0, { 10.0, 0.0, 0.0 }, Vector3d::Zero() };
        const Pulse push{ 1000.0, 2000.0, { 10.0, 0.0, 0.0 }, { 10.0, 0.0, 0.0 } };
        const Vector3d pitching(0.0, 0.01 * kDeg, 0.0);
        const auto S = Body::Sphere, C = Body::Cylinder;
        return {
            { .id = "02", .bodyFromLvlh = iss },
            { .id = "03A", .degree = 4, .bodyFromLvlh = iss },
            { .id = "03B", .degree = 8, .bodyFromLvlh = iss },
            { .id = "04", .sunAndMoon = true, .bodyFromLvlh = iss },
            { .id = "05A", .elliptical = true, .activity = low, .bodyFromLvlh = iss },
            { .id = "05B", .elliptical = true, .bodyFromLvlh = iss },
            { .id = "05C", .elliptical = true, .activity = high, .bodyFromLvlh = iss },
            { .id = "06A", .body = S, .elliptical = true, .air = Air::Constant, .bodyFromLvlh = iss },
            { .id = "06B", .body = S, .elliptical = true, .air = Air::Met, .bodyFromLvlh = iss },
            { .id = "06C", .body = C, .pulse = Pulse{ 1000.0, 1093.0, Vector3d::Zero(), { 0.0, -29000.0, 0.0 } } },
            { .id = "06D", .body = C, .pulse = Pulse{ 1000.0, 1048.0, Vector3d::Zero(), { 66400.0, 0.0, 0.0 } } },
            { .id = "07A", .body = S, .elliptical = true, .degree = 4, .sunAndMoon = true, .bodyFromLvlh = iss },
            { .id = "07B", .body = S, .elliptical = true, .degree = 8, .sunAndMoon = true, .bodyFromLvlh = iss },
            { .id = "07C", .body = S, .elliptical = true, .degree = 4, .sunAndMoon = true, .air = Air::Met, .bodyFromLvlh = iss },
            { .id = "07D", .body = S, .elliptical = true, .degree = 8, .sunAndMoon = true, .air = Air::Met, .bodyFromLvlh = iss },
            { .id = "08A", .bodyFromLvlh = iss, .inertiallyStill = true },
            { .id = "08B", .bodyFromLvlh = iss },
            { .id = "09A", .bodyFromLvlh = iss, .inertiallyStill = true, .pulse = turn },
            { .id = "09B", .bodyFromLvlh = iss, .pulse = turn },
            { .id = "09C", .bodyFromLvlh = iss, .inertiallyStill = true, .pulse = push },
            { .id = "09D", .bodyFromLvlh = iss, .pulse = push },
            { .id = "10A", .body = C, .gravityGradient = true, .bodyFromLvlh = rod },
            { .id = "10B", .body = C, .gravityGradient = true, .bodyFromLvlh = rod, .extraRate = pitching },
            { .id = "10C", .body = C, .elliptical = true, .gravityGradient = true, .bodyFromLvlh = rod },
            { .id = "10D", .body = C, .elliptical = true, .gravityGradient = true, .bodyFromLvlh = rod, .extraRate = pitching },
            { .id = "11", .elliptical = true, .degree = 8, .sunAndMoon = true, .air = Air::Met, .gravityGradient = true, .bodyFromLvlh = iss },
        };
    }

    /// NASA's bodies, with their centre of mass away from the body origin.
    inline RigidBody::InertialParameters inertia(Body body)
    {
        RigidBody::InertialParameters ip{};
        if (body == Body::Iss) {
            ip.mass_kg = 400000.0;
            ip.Ixx = 1.02e8;
            ip.Iyy = 0.91e8;
            ip.Izz = 1.64e8;
            ip.Ixy = 6.96e6;
            ip.Iyz = -5.90e5;
            ip.Ixz = 5.48e6;
            ip.xbar_m = -3.0;
            ip.ybar_m = -1.5;
            ip.zbar_m = 4.0;
        } else if (body == Body::Sphere) {
            ip.mass_kg = 1.0;
            ip.Ixx = ip.Iyy = ip.Izz = 2.0 / (5.0 * std::numbers::pi);
        } else {
            ip.mass_kg = 1000.0;
            ip.Ixx = 500.0;
            ip.Iyy = ip.Izz = 12250.0;
            ip.xbar_m = 6.0;
        }
        return ip;
    }

    /// Position, velocity, attitude and rate at t = 0, from the definition and not from NASA's histories.
    inline State initialState(const Case& c)
    {
        State s;
        s.r = c.elliptical ? Vector3d(-4315967.74, 960356.20, 5167269.53) : Vector3d(-4292653.41, 955168.47, 5139356.57);
        s.v = c.elliptical ? Vector3d(129.091037, -7491.513855, 1452.515654) : Vector3d(109.649663, -7527.726490, 1484.521489);
        const Vector3d h = s.r.cross(s.v);
        Matrix3d lvlhFromInertial;
        lvlhFromInertial.row(2) = -s.r.normalized();
        lvlhFromInertial.row(1) = -h.normalized();
        lvlhFromInertial.row(0) = lvlhFromInertial.row(1).cross(lvlhFromInertial.row(2));
        s.attitude = (c.bodyFromLvlh * lvlhFromInertial).transpose();
        s.omega = c.inertiallyStill ? Vector3d(Vector3d::Zero())
                                    : Vector3d((c.bodyFromLvlh * Vector3d(0.0, -h.norm() / s.r.squaredNorm(), 0.0)) + c.extraRate);
        return s;
    }

    // --- Flying them --------------------------------------------------------

    /// Drag and a constant load, about the body origin.
    struct Loads
    {
        std::optional<ThermosphereDragPolicy> drag;
        double constantDensity{ 0.0 }, cdA{ 0.0 };
        Vector3d point{ Vector3d::Zero() }; ///< The centre of mass, where NASA applies everything.
        Vector3d torque{ Vector3d::Zero() }, force{ Vector3d::Zero() };

        template <class S>
        Spatial::Wrench<S> operator()(const Math::Lie::SE3<S>& g, const Eigen::Matrix<S, 6, 1>& nu, S mass, S t) const
        {
            Spatial::Wrench<S> w{};
            w.f.setZero();
            if (drag) w = (*drag)(g, nu, mass, t);
            Eigen::Matrix<S, 3, 1> f = force.template cast<S>();
            const Eigen::Matrix<S, 3, 1> c = point.template cast<S>();
            if (constantDensity > 0.0) {
                const Eigen::Matrix<S, 3, 1> spin(S(0.0), S(0.0), S(7.292115146706979e-5));
                const Eigen::Matrix<S, 3, 1> v = nu.template tail<3>() - (g.R.transpose() * spin.cross(g.p));
                f += v * (-0.5 * constantDensity * cdA * v.norm());
            }
            w.f.template head<3>() += torque.template cast<S>() + c.cross(f);
            w.f.template tail<3>() += f;
            return w;
        }
    };

    inline BodyOrientation earth()
    {
        return BodyOrientation::Earth(kEpoch, kLeapSeconds, { .ut1MinusUtc_s = -0.469 });
    }

    /// States every hour.
    template <class Gravity>
    std::vector<State> fly(const Case& c, const Gravity& gravity, double step, Environment::DayCount count)
    {
        using VF = RigidBody::VectorField<Gravity, Loads>;
        using Stepper = RigidBody::SixDoFStepper<VF, 7,
            ODE::RKMK::Integrators::ExplicitDop853_RKMK_ProductSE3<RigidBody::KinematicsXiField, VF, 7>>;
        const auto ip = inertia(c.body);
        const Vector3d com(ip.xbar_m, ip.ybar_m, ip.zbar_m);

        Loads quiet{ .point = com };
        const double cdA = c.body == Body::Iss ? 2.0 * 1400.0 : 0.02;
        if (c.air == Air::Met)
            quiet.drag.emplace(std::make_shared<const Environment::MarshallThermosphere>(c.activity, kEpoch, count), 1.0, cdA, earth(), com);
        if (c.air == Air::Constant) {
            quiet.constantDensity = 1.4e-12;
            quiet.cdA = cdA;
        }
        Loads loaded = quiet;
        if (c.pulse) {
            loaded.torque = c.pulse->torque;
            loaded.force = c.pulse->force;
        }
        const Stepper free(VF(ip, gravity, quiet)), pushed(VF(ip, gravity, loaded));

        const State first = initialState(c);
        RigidBody::StateD s{};
        s.g = Math::Lie::SE3<double>{ first.attitude, first.r - (first.attitude * com) };
        s.nu_B << first.omega, (first.attitude.transpose() * first.v) - first.omega.cross(com);
        s.m = ip.mass_kg;

        // No step crosses the beginning or the end of a pulse.
        std::vector<double> stops;
        if (c.pulse) stops = { c.pulse->begin, c.pulse->end };
        for (int k = 1; k <= 8; ++k) stops.push_back(3600.0 * k);
        std::ranges::sort(stops);

        const auto sample = [&](double t) {
            const Vector3d w = s.nu_B.head<3>();
            return State{ t, s.g.p + (s.g.R * com), s.g.R * (Vector3d(s.nu_B.tail<3>()) + w.cross(com)), w, s.g.R };
        };
        std::vector<State> out{ sample(0.0) };
        double t = 0.0;
        for (const double stop : stops) {
            const bool on = c.pulse && t >= c.pulse->begin && t < c.pulse->end;
            const int n = static_cast<int>(std::ceil((stop - t) / step));
            const double h = (stop - t) / n;
            for (int k = 0; k < n; ++k) s = Stepper::unpack((on ? pushed : free).step(t + (k * h), s, h));
            t = stop;
            if (std::fmod(t, 3600.0) == 0.0) out.push_back(sample(t));
        }
        return out;
    }

    inline std::vector<State> fly(const Case& c, double step, const std::filesystem::path& data,
        Environment::DayCount count = Environment::DayCount::WholeDaysFromOne)
    {
        const auto ip = inertia(c.body);
        Matrix3d I = Matrix3d::Zero();
        if (c.gravityGradient) I << ip.Ixx, -ip.Ixy, -ip.Ixz, -ip.Ixy, ip.Iyy, -ip.Iyz, -ip.Ixz, -ip.Iyz, ip.Izz;
        const auto with = [&](auto base) {
            WithThirdBodies<decltype(base)> bodies{ .base = std::move(base) };
            if (c.sunAndMoon) {
                const auto arcs = Environment::ReadEphemerisArcs(data / "ephemeris/de405_2007-11-19.txt");
                bodies.bodies = { { std::make_shared<const Environment::EphemerisArc>(arcs.at(0)), kMuSun },
                    { std::make_shared<const Environment::EphemerisArc>(arcs.at(1)), kMuMoon } };
                bodies.epoch_s = Environment::EphemerisTime(kEpoch, kLeapSeconds);
            }
            return fly(c, WithGravityGradient<decltype(bodies)>{ .base = bodies, .inertia_kg_m2 = I, .mu = kMu }, step, count);
        };
        if (c.degree == 0) return with(CentralGravityPolicy{ .mu = kMu });
        return with(SphericalHarmonicGravityPolicy(
            std::make_shared<const Environment::SphericalHarmonicField>(Environment::SphericalHarmonicField::GemT1(c.degree)), earth()));
    }

    // --- Comparing ----------------------------------------------------------

    struct Difference
    {
        double position_m{}, velocity_m_s{}, attitude_deg{}, rate_deg_s{};
    };

    /// Largest over the hours.
    inline Difference compare(const std::vector<State>& a, const std::vector<State>& b)
    {
        if (a.size() != b.size()) throw std::runtime_error("histories of different length");
        Difference d;
        for (std::size_t i = 0; i < a.size(); ++i) {
            if (std::abs(a[i].t - b[i].t) > 1e-3) throw std::runtime_error("histories at different times");
            d.position_m = std::max(d.position_m, (a[i].r - b[i].r).norm());
            d.velocity_m_s = std::max(d.velocity_m_s, (a[i].v - b[i].v).norm());
            const double half = (a[i].attitude - b[i].attitude).norm() / std::sqrt(8.0);
            d.attitude_deg = std::max(d.attitude_deg, 2.0 * std::asin(std::min(1.0, half)) / kDeg);
            d.rate_deg_s = std::max(d.rate_deg_s, (a[i].omega - b[i].omega).norm() / kDeg);
        }
        return d;
    }

} // namespace OrbitalCases

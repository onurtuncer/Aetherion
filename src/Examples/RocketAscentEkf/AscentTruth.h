// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// AscentTruth.h
//
// Truth and ideal IMU for the estimator from the NASA TM-2015-218675 Scenario 17
// two-stage rocket (TwoStageRocketSimulator), 0 to 200 s: stage 1 burn, staging,
// a 94 s coast, stage 2 burn, coast. The attitude is the integrated rigid-body
// attitude, so it is continuous through every propulsion event.
//
// The tracked point is the simulator's body origin, the moment reference centre.
// Position and velocity of that state are continuous through staging, although
// the reference centre itself moves in the vehicle there (see
// doc/examples/two_stage_rocket.rst); an IMU "at the state origin" is therefore
// kinematically consistent, which is all the estimator needs.
//
// The IMU is an integrating one, as real strapdown units are: over each sample
// interval h the gyro reads the mean rate Log(R_k^T R_{k+1}) / h and the
// accelerometer the velocity increment free of gravity, (dv - g h) / h, in the
// mid-interval body axes. An engine event inside an interval is then a
// smaller increment, not a missed one.
// ------------------------------------------------------------------------------

#pragma once

#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Dense>

#include <Aetherion/Environment/WGS84.h>
#include <Aetherion/Estimation/EstimationState.h>
#include <Aetherion/Estimation/LCIFrame.h>
#include <Aetherion/Estimation/ProcessModel.h>
#include <Aetherion/FlightDynamics/TwoStageRocket/RocketStageModel.h>
#include <Aetherion/FlightDynamics/TwoStageRocket/TwoStageRocketSimulator.h>
#include <Aetherion/Math/Lie/SO3.h>
#include <Aetherion/RigidBody/BuildInitialState.h>
#include <Aetherion/RigidBody/Config.h>
#include <Aetherion/RigidBody/StateLayout.h>
#include <Aetherion/Serialization/DAVEML/DAVEMLAeroModel.h>

namespace Aetherion::Examples::RocketAscentEkf {

    struct AscentTruth
    {
        double dt = 0.01;                                   ///< IMU sample interval [s]
        Estimation::LCIFrame<double> frame;                 ///< origin at the pad, axes NED there at t = 0
        std::vector<Estimation::EstimationState<double>> x; ///< navigation core at k dt; biases zero
        std::vector<Estimation::ImuSample<double>> imu;     ///< ideal reading over [k dt, (k+1) dt]
        std::vector<Eigen::Vector3d> bodyRate;              ///< inertial body rate at k dt [rad/s]
        std::vector<double> altitude_m;                     ///< as in the NASA output format

        [[nodiscard]] std::size_t steps() const { return imu.size(); }
    };

    /// Fly Scenario 17 with the initial conditions and the stage-2 timing of the TwoStageRocket example.
    /// `dmlDir` holds twostage_{inertia,prop,aero}.dml. The plant is integrated with `plantStep` (the TM asks for
    /// 0.001 s or less) and sampled every `dt`, which must be a multiple of it. `duration` cuts the record short; the
    /// stage-2 ignition time is that of the full 200 s flight whatever the duration.
    [[nodiscard]] inline AscentTruth
    flyScenario17(const std::string& dmlDir, double duration = 200.0, double dt = 0.01, double plantStep = 0.001)
    {
        using namespace Aetherion::Examples::TwoStageRocket;
        namespace SO3 = Math::Lie::SO3;
        using Vec3 = Eigen::Vector3d;

        const int sub = static_cast<int>(std::lround(dt / plantStep));
        if (sub < 1 || std::abs(sub * plantStep - dt) > 1e-12)
            throw std::invalid_argument("flyScenario17: dt must be a multiple of the plant step");

        auto inertia = std::make_shared<Serialization::DAVEMLAeroModel>(dmlDir + "/twostage_inertia.dml");
        auto prop = std::make_shared<Serialization::DAVEMLAeroModel>(dmlDir + "/twostage_prop.dml");
        auto aero = std::make_shared<const Serialization::DAVEMLAeroModel>(dmlDir + "/twostage_aero.dml");

        // Stage 2 burns out 7 s before the end of the 200 s flight (doc/examples/two_stage_rocket.rst).
        const std::unordered_map<std::string, double> stage2{ { "stg1firing", 0.0 }, { "stg2firing", 1.0 } };
        const double mdot2 = prop->evaluateRaw<double>(stage2).at("mdot");
        const double ignition2 = 200.0 - 7.0 - RocketStageModel::kStg2MaxFuel_kg / mdot2;

        RigidBody::Config cfg{};
        cfg.pose.azimuth_deg = 90.0;
        cfg.pose.zenith_deg = 90.0 - 55.22;
        cfg.inertialParameters = RocketStageModel(inertia, prop).inertialParameters();
        const auto flat = RigidBody::BuildInitialStateVector(cfg, 0.0);
        using Layout = RigidBody::StateLayout;
        RigidBody::StateD s0{};
        s0.g.p = Vec3(flat[Layout::IDX_P], flat[Layout::IDX_P + 1], flat[Layout::IDX_P + 2]);
        s0.g.R = Eigen::Quaterniond(flat[Layout::IDX_Q], flat[Layout::IDX_Q + 1], flat[Layout::IDX_Q + 2], flat[Layout::IDX_Q + 3])
                     .normalized()
                     .toRotationMatrix();
        for (int i = 0; i < 3; ++i)
        {
            s0.nu_B[i] = flat[Layout::IDX_W + i];
            s0.nu_B[3 + i] = flat[Layout::IDX_V + i];
        }
        s0.m = flat[Layout::IDX_M];

        TwoStageRocketSimulator<> sim(cfg.inertialParameters, s0, 0.0, inertia, prop, aero, ignition2);
        // The published results of the study (doc/examples/rocket_ascent_ekf.rst) were flown in this air. That of
        // ADR-0022 moves the end by 85 m, for truth and filter alike.
        sim.setAtmosphere(nullptr);

        AscentTruth out;
        out.dt = dt;
        out.frame = Estimation::LCIFrame<double>::FromGeodetic(0.0, 0.0, 0.0, 0.0);
        const auto record = [&] {
            const RigidBody::StateD& s = sim.state();
            Estimation::EstimationState<double> x;
            x.X.R = out.frame.R_WL.transpose() * s.g.R;
            x.X.v = out.frame.rotateToLCI(s.g.R * s.nu_B.tail<3>());
            x.X.p = out.frame.toLCI(s.g.p);
            out.x.push_back(x);
            out.bodyRate.emplace_back(s.nu_B.head<3>());
            out.altitude_m.push_back(sim.snapshot2().altitudeMsl_m);
        };

        const auto n = static_cast<std::size_t>(std::lround(duration / dt));
        out.x.reserve(n + 1);
        out.imu.reserve(n);
        record();
        for (std::size_t k = 0; k < n; ++k)
        {
            for (int i = 0; i < sub; ++i)
                if (!sim.step(plantStep).converged)
                    throw std::runtime_error("flyScenario17: the plant integrator did not converge");
            record();
            const auto& a = out.x[k].X;
            const auto& b = out.x[k + 1].X;
            const Vec3 phi = SO3::Log_R(Eigen::Matrix3d(a.R.transpose() * b.R));
            const Eigen::Matrix3d Rmid = a.R * SO3::Exp_R(Vec3(0.5 * phi));
            const Vec3 g = 0.5 * (out.frame.gravity(a.p) + out.frame.gravity(b.p));
            out.imu.push_back({ phi / dt, Rmid.transpose() * ((b.v - a.v) / dt - g) });
        }
        return out;
    }

} // namespace Aetherion::Examples::RocketAscentEkf

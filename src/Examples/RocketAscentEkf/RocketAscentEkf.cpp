// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// RocketAscentEkf.cpp
//
// Monte Carlo of the reference invariant EKF on the NASA TM-2015-218675
// Scenario 17 two-stage rocket: right- and left-invariant error, with and
// without the covariance reset, in double, in float32, and with a double state
// and a float32 covariance, on paired seeds
// (ADR-0009; doc/examples/rocket_ascent_ekf.rst).
//
//   RocketAscentEkf [--seeds <n>] [--first-seed <k>] [--heading-error-deg <x>]
//                   [--gnss-outage <start:end>] [--imu-dt <s>] [--duration <s>] [--threads <n>]
//                   [--gnss-update relinearised|single-pass] [--output <prefix>] [--truth <file>]
//
// Flying the ascent at the 1 ms step the TM asks for takes minutes; --truth
// reuses a <prefix>_truth.csv written before instead.
//
// Writes <prefix>_truth.csv (the ascent), <prefix>_runs.csv (one row per run)
// and <prefix>_series.csv (every record of every run) and prints a table.
// ------------------------------------------------------------------------------

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <Aetherion/Simulation/ArgumentParser.h>

#include "AscentStudy.h"

#ifndef AETHERION_TWOSTAGE_DML_DIR
#define AETHERION_TWOSTAGE_DML_DIR ""
#endif

namespace {
    using namespace Aetherion::Examples::RocketAscentEkf;
    using Aetherion::Estimation::CovarianceReset;
    using Aetherion::Estimation::ErrorConvention;
    using Aetherion::Estimation::GnssUpdate;

    struct Variant
    {
        const char* scalar;
        const char* convention;
        const char* reset;
        Run (*fly)(const AscentTruth&, const Settings&, std::uint64_t);
    };

    constexpr auto RI = ErrorConvention::RightInvariant;
    constexpr auto LI = ErrorConvention::LeftInvariant;
    constexpr auto None = CovarianceReset::None;
    constexpr auto Full = CovarianceReset::Full;

    /// "mixed": state in double, covariance in float32.
    template <GnssUpdate U>
    constexpr std::array kVariants{
        Variant{ "double", "RI", "none", &flyFilter<double, double, RI, None, U> },
        Variant{ "double", "LI", "none", &flyFilter<double, double, LI, None, U> },
        Variant{ "double", "RI", "full", &flyFilter<double, double, RI, Full, U> },
        Variant{ "double", "LI", "full", &flyFilter<double, double, LI, Full, U> },
        Variant{ "mixed", "RI", "none", &flyFilter<double, float, RI, None, U> },
        Variant{ "mixed", "LI", "none", &flyFilter<double, float, LI, None, U> },
        Variant{ "mixed", "RI", "full", &flyFilter<double, float, RI, Full, U> },
        Variant{ "mixed", "LI", "full", &flyFilter<double, float, LI, Full, U> },
        Variant{ "float", "RI", "none", &flyFilter<float, float, RI, None, U> },
        Variant{ "float", "LI", "none", &flyFilter<float, float, LI, None, U> },
        Variant{ "float", "RI", "full", &flyFilter<float, float, RI, Full, U> },
        Variant{ "float", "LI", "full", &flyFilter<float, float, LI, Full, U> },
    };

    /// Mean or RMS over the second half of a run.
    struct Summary
    {
        bool finite = false;
        double nees = std::numeric_limits<double>::quiet_NaN(), neesNav = nees, heading = nees, tilt = nees, velocity = nees,
               position = nees;
    };

    Summary summarise(const Run& run)
    {
        Summary s;
        s.finite = run.finite;
        if (!run.finite || run.rows.empty())
            return s;
        double n = 0.0;
        s.nees = s.neesNav = s.heading = s.tilt = s.velocity = s.position = 0.0;
        for (std::size_t i = run.rows.size() / 2; i < run.rows.size(); ++i, n += 1.0)
        {
            const Row& r = run.rows[i];
            s.nees += r.nees;
            s.neesNav += r.neesNav;
            s.heading += r.heading_deg * r.heading_deg;
            s.tilt += r.tilt_deg * r.tilt_deg;
            s.velocity += r.velocity * r.velocity;
            s.position += r.position * r.position;
        }
        s.nees /= n;
        s.neesNav /= n;
        for (double* q : { &s.heading, &s.tilt, &s.velocity, &s.position })
            *q = std::sqrt(*q / n);
        return s;
    }

    /// Everything the study uses of the truth, at full precision: t, altitude, R (row by row), v, p, body rate, then
    /// the ideal IMU over the interval that starts at t (zero in the last row). LCI frame, SI units.
    void writeTruth(const std::string& path, const AscentTruth& truth)
    {
        std::ofstream f(path);
        f << "t_s,altitude_m,R11,R12,R13,R21,R22,R23,R31,R32,R33,vn_m_s,ve_m_s,vd_m_s,north_m,east_m,down_m,"
             "p_rad_s,q_rad_s,r_rad_s,gyro_x_rad_s,gyro_y_rad_s,gyro_z_rad_s,accel_x_m_s2,accel_y_m_s2,accel_z_m_s2\n"
          << std::setprecision(17);
        for (std::size_t k = 0; k < truth.x.size(); ++k)
        {
            const auto& X = truth.x[k].X;
            const Aetherion::Estimation::ImuSample<double> u =
                k < truth.steps() ? truth.imu[k] : Aetherion::Estimation::ImuSample<double>{ Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero() };
            f << static_cast<double>(k) * truth.dt << ',' << truth.altitude_m[k];
            for (int i = 0; i < 9; ++i)
                f << ',' << X.R(i / 3, i % 3);
            for (const Eigen::Vector3d* v : { &X.v, &X.p, &truth.bodyRate[k], &u.gyro_rad_s, &u.accel_m_s2 })
                f << ',' << (*v)[0] << ',' << (*v)[1] << ',' << (*v)[2];
            f << '\n';
        }
    }

    AscentTruth readTruth(const std::string& path)
    {
        std::ifstream f(path);
        std::string line;
        if (!std::getline(f, line) || !line.starts_with("t_s,altitude_m,R11"))
            throw std::runtime_error("not a truth file of this program: " + path);
        AscentTruth out;
        out.frame = Aetherion::Estimation::LCIFrame<double>::FromGeodetic(0.0, 0.0, 0.0, 0.0);
        double previous = 0.0;
        while (std::getline(f, line))
        {
            std::istringstream cells(line);
            std::array<double, 26> c{};
            std::string cell;
            for (double& q : c)
            {
                if (!std::getline(cells, cell, ','))
                    throw std::runtime_error("short row in " + path);
                q = std::stod(cell);
            }
            const auto vec = [&](std::size_t i) { return Eigen::Vector3d(c[i], c[i + 1], c[i + 2]); };
            Aetherion::Estimation::EstimationState<double> x;
            x.X.R << c[2], c[3], c[4], c[5], c[6], c[7], c[8], c[9], c[10];
            x.X.v = vec(11);
            x.X.p = vec(14);
            if (out.x.size() == 1)
                out.dt = c[0] - previous;
            previous = c[0];
            out.x.push_back(x);
            out.altitude_m.push_back(c[1]);
            out.bodyRate.push_back(vec(17));
            out.imu.push_back({ vec(20), vec(23) });
        }
        if (out.x.size() < 2)
            throw std::runtime_error("no ascent in " + path);
        out.imu.pop_back();
        return out;
    }
} // namespace

int main(int argc, char** argv)
{
    Settings settings;
    int seeds = 20, firstSeed = 1, threads = static_cast<int>(std::max(1U, std::thread::hardware_concurrency()));
    double duration = 200.0, imuDt = 0.01;
    std::string prefix = "rocket_ascent_ekf", truthFile;
    bool singlePass = false;

    Aetherion::Simulation::ArgumentParser parser("RocketAscentEkf", [](int code) { std::exit(code); });
    parser.addArgument("--seeds", "Number of paired seeds (default 20)", [&](const std::string& v) { seeds = std::stoi(v); });
    parser.addArgument("--first-seed", "First seed (default 1)", [&](const std::string& v) { firstSeed = std::stoi(v); });
    parser.addArgument("--heading-error-deg",
        "Start with exactly this heading error, random sign, and the same sigma (default: drawn, sigma 1 deg)",
        [&](const std::string& v) {
            settings.heading_deg = std::stod(v);
            settings.headingFixed = true;
        });
    parser.addArgument("--gnss-outage", "No GNSS between these times, as start:end [s] (default: none)", [&](const std::string& v) {
        const std::size_t colon = v.find(':');
        if (colon == std::string::npos)
            throw std::invalid_argument("--gnss-outage takes start:end");
        settings.outageStart = std::stod(v.substr(0, colon));
        settings.outageEnd = std::stod(v.substr(colon + 1));
        if (!(settings.outageEnd > settings.outageStart))
            throw std::invalid_argument("--gnss-outage: the end must be after the start");
    });
    parser.addArgument("--gnss-update", "relinearised (default) or single-pass (ADR-0010)", [&](const std::string& v) {
        if (v != toString(GnssUpdate::SinglePass) && v != toString(GnssUpdate::Relinearised))
            throw std::invalid_argument("--gnss-update must be relinearised or single-pass");
        singlePass = v == toString(GnssUpdate::SinglePass);
    });
    parser.addArgument("--imu-dt", "IMU sample interval [s], a multiple of 0.001 (default 0.01)", [&](const std::string& v) { imuDt = std::stod(v); });
    parser.addArgument("--duration", "Length of the ascent [s] (default 200)", [&](const std::string& v) { duration = std::stod(v); });
    parser.addArgument("--threads", "Worker threads (default: all)", [&](const std::string& v) { threads = std::stoi(v); });
    parser.addArgument("--output", "Output prefix (default rocket_ascent_ekf)", [&](const std::string& v) { prefix = v; });
    parser.addArgument("--truth", "Reuse this <prefix>_truth.csv instead of flying the rocket", [&](const std::string& v) { truthFile = v; });

    try
    {
        parser.parse(argc, argv);
        if (seeds < 1 || threads < 1)
            throw std::invalid_argument("--seeds and --threads must be at least 1");

        const AscentTruth truth = truthFile.empty() ? flyScenario17(AETHERION_TWOSTAGE_DML_DIR, duration, imuDt) : readTruth(truthFile);
        if (truthFile.empty())
            writeTruth(prefix + "_truth.csv", truth);
        // GNSS at 10 Hz, records at 5 Hz, whatever the IMU rate.
        settings.gnssEvery = std::max(1, static_cast<int>(std::lround(0.1 / truth.dt)));
        settings.recordEvery = 2 * settings.gnssEvery;

        double turn = 0.0;
        for (const auto& u : truth.imu)
            turn = std::max(turn, u.gyro_rad_s.norm() * truth.dt);
        std::cout << "Scenario 17: " << truth.steps() << " IMU steps, final altitude " << std::fixed << std::setprecision(1)
                  << truth.altitude_m.back() / 1e3 << " km, " << truth.x.back().X.p.norm() / 1e3
                  << " km from the pad, largest rotation in one step " << std::scientific << std::setprecision(2) << turn << " rad\n";

        // The ideal IMU through the filter's own propagation, no noise: what the discretisation costs.
        {
            const Aetherion::Estimation::StrapdownProcessModel<double> model(truth.frame);
            auto x = truth.x[0];
            for (const auto& u : truth.imu)
                x = model.propagate(x, u, truth.dt);
            std::cout << "Noise-free dead reckoning error at the end: " << (x.X.p - truth.x.back().X.p).norm() << " m, "
                      << (x.X.v - truth.x.back().X.v).norm() << " m/s\n";
        }

        const auto& variants = singlePass ? kVariants<GnssUpdate::SinglePass> : kVariants<GnssUpdate::Relinearised>;
        const std::size_t nv = variants.size();
        const auto total = nv * static_cast<std::size_t>(seeds);
        std::vector<Run> runs(total);
        std::atomic<std::size_t> next{ 0 };
        std::vector<std::exception_ptr> failures(static_cast<std::size_t>(threads));
        {
            std::vector<std::jthread> pool;
            pool.reserve(static_cast<std::size_t>(threads));
            for (int w = 0; w < threads; ++w)
                pool.emplace_back([&, w] {
                    try
                    {
                        for (std::size_t j = next++; j < total; j = next++)
                            runs[j] = variants[j % nv].fly(truth, settings, static_cast<std::uint64_t>(firstSeed) + j / nv);
                    } catch (...)
                    {
                        failures[static_cast<std::size_t>(w)] = std::current_exception();
                    }
                });
        }
        for (const auto& e : failures)
            if (e)
                std::rethrow_exception(e);

        std::ofstream perRun(prefix + "_runs.csv"), series(prefix + "_series.csv");
        perRun << "scalar,convention,reset,seed,finite,nees,nees_nav,heading_rms_deg,tilt_rms_deg,velocity_rms_m_s,position_rms_m\n"
               << std::setprecision(10);
        series << "scalar,convention,reset,seed,t_s,nees,nees_nav,heading_deg,tilt_deg,velocity_m_s,position_m,sigma_heading_deg,sigma_tilt_deg\n"
               << std::setprecision(8);
        std::cout << std::fixed << "\nSecond half of each run, " << seeds << " seeds, GNSS update " << (singlePass ? "single-pass" : "relinearised")
                  << ". NEES of 16 states: 16 is consistent.\n"
                  << "scalar  conv  reset  finite   NEES mean  NEES median   nav NEES  heading RMS  tilt RMS  pos RMS\n";
        for (std::size_t v = 0; v < nv; ++v)
        {
            const Variant& var = variants[v];
            std::vector<double> nees;
            double nav = 0.0, heading = 0.0, tilt = 0.0, position = 0.0;
            for (int i = 0; i < seeds; ++i)
            {
                const Run& run = runs[static_cast<std::size_t>(i) * nv + v];
                const Summary s = summarise(run);
                perRun << var.scalar << ',' << var.convention << ',' << var.reset << ',' << firstSeed + i << ',' << s.finite << ','
                       << s.nees << ',' << s.neesNav << ',' << s.heading << ',' << s.tilt << ',' << s.velocity << ',' << s.position
                       << '\n';
                for (const Row& r : run.rows)
                    series << var.scalar << ',' << var.convention << ',' << var.reset << ',' << firstSeed + i << ',' << r.t << ','
                           << r.nees << ',' << r.neesNav << ',' << r.heading_deg << ',' << r.tilt_deg << ',' << r.velocity << ','
                           << r.position << ',' << r.sigmaHeading_deg << ',' << r.sigmaTilt_deg << '\n';
                if (!s.finite)
                    continue;
                nees.push_back(s.nees);
                nav += s.neesNav;
                heading += s.heading * s.heading;
                tilt += s.tilt * s.tilt;
                position += s.position * s.position;
            }
            const auto n = static_cast<double>(nees.size());
            double mean = 0.0;
            for (const double q : nees)
                mean += q / n;
            std::sort(nees.begin(), nees.end());
            const double median = nees.empty() ? std::numeric_limits<double>::quiet_NaN()
                                               : 0.5 * (nees[(nees.size() - 1) / 2] + nees[nees.size() / 2]);
            std::cout << std::left << std::setw(8) << var.scalar << std::setw(6) << var.convention << std::setw(7) << var.reset
                      << std::right << std::setw(3) << nees.size() << '/' << std::left << std::setw(4) << seeds << std::right
                      << std::setprecision(3) << std::setw(11) << mean << std::setw(13) << median << std::setw(11) << nav / n
                      << std::setw(13) << std::sqrt(heading / n) << std::setw(10) << std::sqrt(tilt / n) << std::setw(9)
                      << std::sqrt(position / n) << '\n';
        }
        return 0;
    } catch (const std::exception& e)
    {
        std::cerr << "RocketAscentEkf: " << e.what() << '\n';
        return 1;
    }
}

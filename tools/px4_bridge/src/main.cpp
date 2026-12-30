// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// aetherion_px4_bridge: flies an Aetherion plant FMU with stock PX4 SITL
// (ADR-0008). Usage: doc/howto/fly_f16_with_px4_bridge.rst.

#include "Bridge.h"
#include "TcpLink.h"

#include <cmath>
#include <cstdlib>
#include <exception>
#include <format>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

    using namespace Aetherion::Px4Bridge;

    constexpr const char* kUsage =
        R"(Usage: aetherion_px4_bridge --profile FILE --fmus DIR [options]

  --profile FILE     vehicle profile (tools/px4_bridge/profiles)
  --fmus DIR         directory the profile's FMU paths start from
  --scenario NAME    wind and seeds, from the profile (default: calm)
  --duration S       simulated time [s] (default: 200)
  --speed MODE       realtime (default) or max
  --instance N       PX4 instance; listens on port 4560 + N (default: 0)
  --bind ADDRESS     local address (default: 127.0.0.1; the link has no authentication)
  --timeout S        longest wait for PX4, to connect and per step [s] (default: 60)
  --log FILE         write one CSV row per step
)";

    struct Options
    {
        std::string profile, fmus, scenario{ "calm" }, bind{ "127.0.0.1" }, log;
        double duration_s{ 200.0 }, timeout_s{ 60.0 };
        int instance{ 0 };
        bool realTime{ true };
    };

    Options parse(int argc, char** argv)
    {
        Options o;
        for (int i = 1; i < argc; ++i) {
            const std::string name = argv[i];
            if (name == "--help" || name == "-h") {
                std::cout << kUsage;
                std::exit(EXIT_SUCCESS); // NOLINT(concurrency-mt-unsafe): no thread has started
            }
            if (i + 1 >= argc) throw std::invalid_argument(std::format("'{}' needs a value", name));
            const std::string value = argv[++i];
            if (name == "--profile")
                o.profile = value;
            else if (name == "--fmus")
                o.fmus = value;
            else if (name == "--scenario")
                o.scenario = value;
            else if (name == "--duration")
                o.duration_s = std::stod(value);
            else if (name == "--timeout")
                o.timeout_s = std::stod(value);
            else if (name == "--instance")
                o.instance = std::stoi(value);
            else if (name == "--bind")
                o.bind = value;
            else if (name == "--log")
                o.log = value;
            else if (name == "--speed" && (value == "realtime" || value == "max"))
                o.realTime = value == "realtime";
            else
                throw std::invalid_argument(std::format("unknown option '{} {}'", name, value));
        }
        if (o.profile.empty() || o.fmus.empty()) throw std::invalid_argument("--profile and --fmus are required");
        if (!(o.duration_s > 0.0) || !(o.timeout_s > 0.0) || o.instance < 0 || o.instance > 1000)
            throw std::invalid_argument("--duration, --timeout or --instance is out of range");
        return o;
    }

    int fly(const Options& o)
    {
        Profile profile = loadProfile(o.profile);
        applyScenario(profile, o.scenario);
        Vehicle vehicle(profile, o.fmus);

        std::ofstream log;
        if (!o.log.empty()) {
            log.open(o.log);
            if (!log) throw std::runtime_error(std::format("cannot write the log '{}'", o.log));
            writeLogHeader(log, profile, o.scenario, vehicle);
        }
        const std::chrono::milliseconds timeout(std::llround(o.timeout_s * 1000.0));
        TcpServer server(o.bind, static_cast<std::uint16_t>(4560 + o.instance));
        std::cout << std::format("{} ({}), waiting for PX4 on {}:{}\n", profile.name, o.scenario, o.bind, server.port())
                  << std::flush;
        const auto link = server.accept(timeout);
        std::cout << "PX4 connected\n"
                  << std::flush;

        RunOptions run;
        run.steps = std::lround(o.duration_s / vehicle.clock().period_s());
        run.replyTimeout = timeout;
        run.realTime = o.realTime;
        run.log = log.is_open() ? &log : nullptr;
        run.status = &std::cout;
        const RunSummary s = Aetherion::Px4Bridge::run(vehicle, *link, run);
        std::cout << std::format("{:.1f} s simulated in {:.1f} s ({:.2f} x real time), {} of {} steps flown by PX4\n",
            vehicle.clock().seconds(s.steps), s.wallTime_s, s.speed, s.stepsFlownByPx4, s.steps);
        if (s.staleReplies || s.corruptMessages)
            std::cout << std::format("late replies dropped: {}, corrupt messages: {}\n", s.staleReplies, s.corruptMessages);
        for (const auto& [channel, n] : vehicle.missedSamples())
            std::cout << std::format("channel {}: {} samples were never sent\n", channel, n);
        return EXIT_SUCCESS;
    }

} // namespace

int main(int argc, char** argv)
{
    try {
        return fly(parse(argc, argv));
    } catch (const std::invalid_argument& e) {
        std::cerr << "aetherion_px4_bridge: " << e.what() << "\n\n"
                  << kUsage;
    } catch (const std::exception& e) {
        std::cerr << "aetherion_px4_bridge: " << e.what() << '\n';
    }
    return EXIT_FAILURE;
}

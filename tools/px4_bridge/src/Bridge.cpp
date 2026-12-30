// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include "Bridge.h"

#include <algorithm>
#include <format>
#include <ostream>
#include <set>
#include <string>
#include <thread>

namespace Aetherion::Px4Bridge {

    void writeLogHeader(std::ostream& out, const Profile& profile, const std::string& scenario, const Vehicle& vehicle)
    {
        out << std::format("# profile: {}\n# scenario: {}\n# step_us: {}\n# measurement contract: {}\n", profile.name,
            scenario, profile.step_usec, kContractVersion);
        for (const auto& [name, version] : vehicle.versions()) out << std::format("# fmu {}: {}\n", name, version);
        const auto parameters = [&](const FmuSpec& f) {
            for (const auto& [name, value] : f.parameters)
                std::visit([&](const auto& v) { out << std::format("# parameter {}:{} = {}\n", f.name, name, v); }, value);
        };
        parameters(profile.plant);
        parameters(profile.hold);
        for (const auto& s : profile.sensors) parameters(s);
        for (const auto& [channel, source] : profile.channels) out << std::format("# channel {}: {}\n", channel, source);
        out << std::format("# dither seed: {}; half widths: {} m/s2, {} rad/s, {} Pa, {} uT\n", profile.seed,
            IdealProjection::kAccelerometerDither_m_s2, IdealProjection::kGyroDither_rad_s,
            IdealProjection::kPressureDither_Pa, IdealProjection::kMagnetometerDither_uT);
        out << "t_s,mode,lat_deg,lon_deg,alt_m,tas_m_s,roll_rad,pitch_rad,yaw_rad";
        std::set<std::string> ports; // The rows follow this order, not the profile's.
        for (const auto& a : profile.actuators) ports.insert(a.port);
        for (const auto& port : ports) out << ',' << port;
        out << '\n';
    }

    RunSummary run(Vehicle& vehicle, Link& link, const RunOptions& options)
    {
        using Clock = std::chrono::steady_clock;
        const StepClock& clock = vehicle.clock();
        Lockstep lockstep(link, options.replyTimeout);
        ModeSwitch mode;
        std::optional<ControlsMessage> reply;
        RunSummary summary;
        const auto start = Clock::now();
        const auto simulated = [&](long k) {
            return start + std::chrono::duration_cast<Clock::duration>(std::chrono::microseconds(clock.time_usec(k)));
        };

        for (long k = 1; k <= options.steps; ++k) {
            const Mode flying = mode.mode();
            const auto& s = vehicle.step(k, flying == Mode::Px4 ? &reply->controls : nullptr);
            if (flying == Mode::Px4) ++summary.stepsFlownByPx4;
            if (options.log) {
                const auto& t = s.truth;
                *options.log << std::format("{},{},{},{},{},{},{},{},{}", clock.seconds(k), to_string(flying),
                    t.latitude_deg, t.longitude_deg, t.altitude_m, t.trueAirspeed_m_s, t.roll_rad, t.pitch_rad, t.yaw_rad);
                for (const auto& [port, value] : s.inputs) *options.log << ',' << value;
                *options.log << '\n';
            }
            if (options.onStep) options.onStep(k, s, flying);

            const auto time = clock.time_usec(k);
            reply = lockstep.exchange(time, encodeStep(time, s.measurements, s.fresh, s.truth));
            if (const auto changed = mode.update(reply); changed && options.status)
                *options.status << std::format("t = {:.3f} s: {} flies\n", clock.seconds(k), to_string(*changed))
                                << std::flush;
            summary.steps = k;
            // Before the first reply nothing else holds the bridge back.
            if (options.realTime || !lockstep.locked()) std::this_thread::sleep_until(simulated(k));
        }
        summary.wallTime_s = std::chrono::duration<double>(Clock::now() - start).count();
        summary.speed = summary.wallTime_s > 0.0 ? clock.seconds(summary.steps) / summary.wallTime_s : 0.0;
        summary.staleReplies = lockstep.staleReplies();
        summary.corruptMessages = lockstep.corruptMessages();
        return summary;
    }

} // namespace Aetherion::Px4Bridge

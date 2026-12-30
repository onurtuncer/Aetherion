// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include "MeasurementContract.h"

#include <algorithm>
#include <format>
#include <utility>

namespace Aetherion::Px4Bridge {

    const std::vector<ContractPort>& contractPorts()
    {
        using enum PortType;
        static const std::vector<ContractPort> ports{
            { "contract", "meas_contract_version", Integer, "1" },
            { "imu", "imu_count", Integer, "1" },
            { "imu", "imu_t_s", Real, "s" },
            { "imu", "imu_f_x_m_s2", Real, "m/s2" },
            { "imu", "imu_f_y_m_s2", Real, "m/s2" },
            { "imu", "imu_f_z_m_s2", Real, "m/s2" },
            { "imu", "imu_p_rad_s", Real, "rad/s" },
            { "imu", "imu_q_rad_s", Real, "rad/s" },
            { "imu", "imu_r_rad_s", Real, "rad/s" },
            { "baro", "baro_count", Integer, "1" },
            { "baro", "baro_t_s", Real, "s" },
            { "baro", "baro_p_pa", Real, "Pa" },
            { "baro", "baro_temp_c", Real, "degC" },
            { "gnss", "gnss_count", Integer, "1" },
            { "gnss", "gnss_t_s", Real, "s" },
            { "gnss", "gnss_fix_type", Integer, "1" },
            { "gnss", "gnss_lat_deg", Real, "deg" },
            { "gnss", "gnss_lon_deg", Real, "deg" },
            { "gnss", "gnss_alt_m", Real, "m" },
            { "gnss", "gnss_v_north_m_s", Real, "m/s" },
            { "gnss", "gnss_v_east_m_s", Real, "m/s" },
            { "gnss", "gnss_v_down_m_s", Real, "m/s" },
            { "gnss", "gnss_h_acc_m", Real, "m" },
            { "gnss", "gnss_v_acc_m", Real, "m" },
            { "gnss", "gnss_s_acc_m_s", Real, "m/s" },
            { "mag", "mag_count", Integer, "1" },
            { "mag", "mag_t_s", Real, "s" },
            { "mag", "mag_x_ut", Real, "uT" },
            { "mag", "mag_y_ut", Real, "uT" },
            { "mag", "mag_z_ut", Real, "uT" },
            { "diffp", "diffp_count", Integer, "1" },
            { "diffp", "diffp_t_s", Real, "s" },
            { "diffp", "diffp_pa", Real, "Pa" },
        };
        return ports;
    }

    MeasurementPorts::MeasurementPorts(Source source)
        : m_source(std::move(source))
    {
        std::map<std::string, std::pair<int, std::string>> found; // channel -> ports present, first missing name
        std::map<std::string, int> total;
        for (const auto& p : contractPorts()) {
            ++total[p.channel];
            const auto it = m_source.ports.find(p.name);
            if (it == m_source.ports.end()) {
                if (found[p.channel].second.empty()) found[p.channel].second = p.name;
                continue;
            }
            if (it->second != p.type)
                throw ContractError(std::format("measurement port '{}' must be {}", p.name,
                    p.type == PortType::Integer ? "Integer" : "Real"));
            ++found[p.channel].first;
        }
        if (found["contract"].first == 0) throw ContractError("the decoder publishes no 'meas_contract_version'");
        if (const int v = m_source.integer("meas_contract_version"); v != kContractVersion)
            throw ContractError(std::format("the decoder implements measurement contract {}, the bridge {}", v,
                kContractVersion));
        for (const auto& [channel, state] : found) {
            if (channel == "contract" || state.first == 0) continue;
            if (state.first != total[channel])
                throw ContractError(std::format("measurement channel '{}' is incomplete: '{}' is missing", channel,
                    state.second));
            m_channels.push_back(channel);
        }
    }

    bool MeasurementPorts::has(const std::string& channel) const
    {
        return std::ranges::find(m_channels, channel) != m_channels.end();
    }

    Measurements MeasurementPorts::read() const
    {
        const auto& i = m_source.integer;
        const auto& r = m_source.real;
        Measurements m;
        if (has("imu"))
            m.imu = ImuSample{ i("imu_count"), r("imu_t_s"),
                { r("imu_f_x_m_s2"), r("imu_f_y_m_s2"), r("imu_f_z_m_s2") },
                { r("imu_p_rad_s"), r("imu_q_rad_s"), r("imu_r_rad_s") } };
        if (has("baro")) m.baro = BaroSample{ i("baro_count"), r("baro_t_s"), r("baro_p_pa"), r("baro_temp_c") };
        if (has("gnss"))
            m.gnss = GnssSample{ i("gnss_count"), r("gnss_t_s"), i("gnss_fix_type"), r("gnss_lat_deg"),
                r("gnss_lon_deg"), r("gnss_alt_m"),
                { r("gnss_v_north_m_s"), r("gnss_v_east_m_s"), r("gnss_v_down_m_s") }, r("gnss_h_acc_m"),
                r("gnss_v_acc_m"), r("gnss_s_acc_m_s") };
        if (has("mag"))
            m.mag = MagSample{ i("mag_count"), r("mag_t_s"), { r("mag_x_ut"), r("mag_y_ut"), r("mag_z_ut") } };
        if (has("diffp")) m.diffp = DiffPressureSample{ i("diffp_count"), r("diffp_t_s"), r("diffp_pa") };
        return m;
    }

    namespace {

        template <class Sample>
        std::optional<int> countOf(const std::optional<Sample>& s)
        {
            return s ? std::optional<int>(s->count) : std::nullopt;
        }

        std::map<std::string, std::optional<int>> counts(const Measurements& m)
        {
            return { { "imu", countOf(m.imu) }, { "baro", countOf(m.baro) }, { "gnss", countOf(m.gnss) },
                { "mag", countOf(m.mag) }, { "diffp", countOf(m.diffp) } };
        }

    } // namespace

    SampleTracker::SampleTracker(const Measurements& initial)
        : m_counts(counts(initial))
    {
        if (!initial.imu) throw ContractError("no measurement source supplies the required IMU channel");
    }

    Fresh SampleTracker::update(const Measurements& now)
    {
        const auto next = counts(now);
        std::map<std::string, bool> fresh;
        for (const auto& [channel, count] : next) {
            const auto before = m_counts[channel];
            if (count.has_value() != before.has_value())
                throw ContractError(std::format("measurement channel '{}' appeared or disappeared during the run", channel));
            if (!count) continue;
            const long rise = static_cast<long>(*count) - *before;
            if (channel == "imu" && rise != 1)
                throw ContractError(std::format("the IMU count went from {} to {}; it must rise by one per step", *before,
                    *count));
            if (rise < 0)
                throw ContractError(std::format("the count of channel '{}' fell from {} to {}", channel, *before, *count));
            if (rise > 1) m_missed[channel] += rise - 1;
            fresh[channel] = rise > 0;
        }
        m_counts = next;
        return { fresh["imu"], fresh["baro"], fresh["gnss"], fresh["mag"], fresh["diffp"] };
    }

} // namespace Aetherion::Px4Bridge

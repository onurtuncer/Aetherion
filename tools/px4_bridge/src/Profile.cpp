// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include "Profile.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <charconv>
#include <format>
#include <fstream>
#include <iterator>
#include <set>
#include <stdexcept>

namespace Aetherion::Px4Bridge {

    namespace {

        using Json = nlohmann::json;

        /// An object whose keys must all be asked for.
        class Object final
        {
        public:
            Object(const Json& j, std::string where)
                : m_json(&j)
                , m_where(std::move(where))
            {
                if (!j.is_object()) throw std::runtime_error(std::format("profile: '{}' must be an object", m_where));
            }

            [[nodiscard]] const Json* find(const std::string& key)
            {
                m_asked.insert(key);
                const auto it = m_json->find(key);
                return it == m_json->end() ? nullptr : &*it;
            }
            [[nodiscard]] const Json& at(const std::string& key)
            {
                if (const Json* j = find(key)) return *j;
                throw std::runtime_error(std::format("profile: '{}' is missing", path(key)));
            }
            template <class T>
            [[nodiscard]] T get(const std::string& key)
            {
                return convert<T>(at(key), key);
            }
            template <class T>
            [[nodiscard]] T get(const std::string& key, T otherwise)
            {
                const Json* j = find(key);
                return j ? convert<T>(*j, key) : otherwise;
            }
            [[nodiscard]] std::string path(const std::string& key) const
            {
                return m_where.empty() ? key : m_where + "." + key;
            }
            void finish() const
            {
                for (const auto& [key, value] : m_json->items())
                    if (!m_asked.contains(key))
                        throw std::runtime_error(std::format("profile: unknown key '{}'", path(key)));
            }

        private:
            template <class T>
            [[nodiscard]] T convert(const Json& j, const std::string& key) const
            {
                try {
                    return j.get<T>();
                } catch (const Json::exception& e) {
                    throw std::runtime_error(std::format("profile: '{}': {}", path(key), e.what()));
                }
            }

            const Json* m_json;
            std::string m_where;
            std::set<std::string> m_asked;
        };

        Parameters parameters(const Json& j, const std::string& where)
        {
            if (!j.is_object()) throw std::runtime_error(std::format("profile: '{}' must be an object", where));
            Parameters out;
            for (const auto& [name, value] : j.items()) {
                if (value.is_boolean())
                    out[name] = value.get<bool>();
                else if (value.is_number())
                    out[name] = value.get<double>();
                else if (value.is_string())
                    out[name] = value.get<std::string>();
                else
                    throw std::runtime_error(
                        std::format("profile: '{}.{}' must be a number, a boolean or a string", where, name));
            }
            return out;
        }

        Inputs inputs(Object& fmu, const std::string& key, const std::string& source)
        {
            Inputs out;
            const Json* list = fmu.find(key);
            if (!list) return out;
            if (!list->is_object())
                throw std::runtime_error(std::format("profile: '{}' must be an object", fmu.path(key)));
            for (const auto& [port, value] : list->items()) {
                const std::string where = fmu.path(key + "." + port);
                InputSource from;
                if (value.is_string())
                    from.from = value.get<std::string>();
                else {
                    Object o(value, where);
                    from = { o.get<std::string>("from"), o.get<double>("scale", 1.0), o.get<double>("offset", 0.0) };
                    o.finish();
                }
                if (from.from.find(':') == std::string::npos) {
                    if (source.empty())
                        throw std::runtime_error(std::format("profile: '{}' must be written as \"instance:port\"", where));
                    from.from = source + ":" + from.from;
                }
                out[port] = from;
            }
            return out;
        }

        FmuSpec fmu(const Json& j, const std::string& where, const std::string& name, const std::string& source,
            bool sensor = false)
        {
            Object o(j, where);
            FmuSpec f;
            f.name = name.empty() ? o.get<std::string>("name") : name;
            f.file = o.get<std::string>("fmu");
            f.minVersion = o.get<std::string>("min_version", "");
            if (const Json* p = o.find("parameters")) f.parameters = parameters(*p, o.path("parameters"));
            f.inputs = inputs(o, "inputs", source);
            if (sensor) {
                f.initialInputs = inputs(o, "initial_inputs", source);
                f.every = o.get<int>("every", 1);
                if (f.every < 1) throw std::runtime_error(std::format("profile: '{}' must be at least 1", o.path("every")));
            }
            o.finish();
            return f;
        }

        std::array<int, 3> numbers(const std::string& version)
        {
            std::array<int, 3> n{};
            const char* at = version.data();
            const char* const end = at + version.size();
            if (at != end && (*at == 'v' || *at == 'V')) ++at;
            for (std::size_t i = 0; i < n.size(); ++i) {
                const auto [next, error] = std::from_chars(at, end, n[i]);
                if (error != std::errc{} || (i < 2 && (next == end || *next != '.')))
                    throw std::runtime_error(std::format("'{}' is not a version of the form x.y.z", version));
                at = i < 2 ? next + 1 : next;
            }
            return n;
        }

    } // namespace

    const std::vector<std::string>& truthNames()
    {
        static const std::vector<std::string> names{ "latitude_deg", "longitude_deg", "altitude_m", "yaw_rad", "pitch_rad",
            "roll_rad", "p_rad_s", "q_rad_s", "r_rad_s", "v_north_m_s", "v_east_m_s", "v_down_m_s", "f_x_m_s2",
            "f_y_m_s2", "f_z_m_s2", "static_pressure_Pa", "temperature_K", "dynamic_pressure_Pa", "true_airspeed_m_s" };
        return names;
    }

    bool versionAtLeast(const std::string& version, const std::string& floor)
    {
        return numbers(version) >= numbers(floor);
    }

    Profile parseProfile(const std::string& text)
    {
        Json root;
        try {
            root = Json::parse(text);
        } catch (const Json::exception& e) {
            throw std::runtime_error(std::format("profile: {}", e.what()));
        }
        Object o(root, "");
        if (const int schema = o.get<int>("schema"); schema != 1)
            throw std::runtime_error(std::format("profile: schema {} is not supported", schema));

        Profile p;
        p.name = o.get<std::string>("name");
        p.step_usec = o.get<std::uint32_t>("step_us");
        {
            Object px4(o.at("px4"), "px4");
            p.px4Airframe = px4.get<int>("airframe");
            p.px4Versions = px4.get<std::vector<std::string>>("versions");
            px4.finish();
        }
        p.plant = fmu(o.at("plant"), "plant", "plant", "");
        p.truth = o.get<std::map<std::string, std::string>>("truth");
        for (const auto& name : truthNames())
            if (!p.truth.contains(name)) throw std::runtime_error(std::format("profile: 'truth.{}' is missing", name));
        if (p.truth.size() != truthNames().size()) throw std::runtime_error("profile: 'truth' has an unknown name");
        p.hold = fmu(o.at("hold"), "hold", "hold", "plant");

        for (const Json& j : o.at("actuators")) {
            Object a(j, std::format("actuators[{}]", p.actuators.size()));
            p.actuators.push_back({ a.get<int>("channel"), a.get<std::string>("port"), a.get<double>("scale"),
                a.get<double>("offset", 0.0), a.get<bool>("from_trim", false), a.get<double>("min"),
                a.get<double>("max") });
            a.finish();
        }
        {
            Object s(o.at("sensors"), "sensors");
            p.channels = s.get<std::map<std::string, std::string>>("channels");
            p.date = s.get<double>("date");
            p.seed = s.get<std::uint32_t>("seed");
            if (const Json* list = s.find("fmus"))
                for (const Json& j : *list) p.sensors.push_back(fmu(j, std::format("sensors.fmus[{}]", p.sensors.size()), "", "", true));
            p.decoder = s.get<std::string>("decoder", "");
            s.finish();
        }
        bool needsDecoder = false;
        for (const auto& [channel, source] : p.channels) {
            constexpr std::array<const char*, 5> known{ "imu", "baro", "gnss", "mag", "diffp" };
            if (std::ranges::find(known, channel) == known.end())
                throw std::runtime_error(std::format("profile: unknown channel 'sensors.channels.{}'", channel));
            if (source != "ideal" && source != "fmu")
                throw std::runtime_error(
                    std::format("profile: 'sensors.channels.{}' must be \"ideal\" or \"fmu\"", channel));
            needsDecoder |= source == "fmu";
        }
        if (!p.channels.contains("imu")) throw std::runtime_error("profile: 'sensors.channels.imu' is required");
        const bool decoderListed = std::ranges::any_of(p.sensors, [&](const FmuSpec& f) { return f.name == p.decoder; });
        if (needsDecoder && !decoderListed)
            throw std::runtime_error("profile: a channel from \"fmu\" needs 'sensors.decoder' to name one of 'sensors.fmus'");

        for (const FmuSpec& f : p.sensors)
            if (f.name == p.decoder && f.every != 1)
                throw std::runtime_error("profile: the decoder must be stepped with the run, without 'every'");

        if (const Json* scenarios = o.find("scenarios"))
            for (const auto& [name, instances] : scenarios->items()) {
                auto& scenario = p.scenarios[name];
                for (const auto& [instance, values] : instances.items())
                    scenario[instance] = parameters(values, std::format("scenarios.{}.{}", name, instance));
            }
        o.finish();
        return p;
    }

    Profile loadProfile(const std::filesystem::path& file)
    {
        std::ifstream in(file);
        if (!in) throw std::runtime_error(std::format("cannot read the profile '{}'", file.string()));
        return parseProfile({ std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>() });
    }

    void applyScenario(Profile& profile, const std::string& scenario)
    {
        const auto it = profile.scenarios.find(scenario);
        if (it == profile.scenarios.end())
            throw std::runtime_error(std::format("profile '{}' has no scenario '{}'", profile.name, scenario));
        for (const auto& [instance, values] : it->second) {
            FmuSpec* target = nullptr;
            if (instance == "plant") target = &profile.plant;
            if (instance == "hold") target = &profile.hold;
            for (auto& s : profile.sensors)
                if (s.name == instance) target = &s;
            if (!target)
                throw std::runtime_error(std::format("scenario '{}' names an unknown FMU '{}'", scenario, instance));
            for (const auto& [name, value] : values) target->parameters[name] = value;
        }
    }

} // namespace Aetherion::Px4Bridge

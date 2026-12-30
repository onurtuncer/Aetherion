// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include "Vehicle.h"

#include <ecos/model_resolver.hpp>

#include <algorithm>
#include <unzipper.hpp>

#include <cmath>
#include <format>
#include <fstream>
#include <iterator>
#include <random>
#include <regex>
#include <stdexcept>
#include <system_error>

namespace Aetherion::Px4Bridge {

    namespace {

        /// ecos does not pass on the version attribute of an FMU, so it is read here.
        std::string fmuVersion(const std::filesystem::path& file)
        {
            namespace fs = std::filesystem;
            const fs::path dir = fs::temp_directory_path() / std::format("aetherion_px4_{:08x}", std::random_device{}());
            fs::create_directory(dir);
            const bool ok = ecos::unzip(file, dir);
            std::string xml;
            if (std::ifstream in(dir / "modelDescription.xml"); ok && in)
                xml.assign(std::istreambuf_iterator<char>(in), {});
            std::error_code ignored;
            fs::remove_all(dir, ignored);
            const auto root = xml.find("<fmiModelDescription");
            if (root == std::string::npos)
                throw std::runtime_error(std::format("'{}' has no readable modelDescription.xml", file.string()));
            const std::string tag = xml.substr(root, xml.find('>', root) - root);
            std::smatch match;
            return std::regex_search(tag, match, std::regex(R"re(\sversion="([^"]*)")re")) ? match[1].str() : "";
        }

    } // namespace

    struct Fmu::Impl
    {
        FmuSpec spec;
        std::string version;
        std::shared_ptr<ecos::model> model;
        std::unique_ptr<ecos::model_instance> instance;

        [[nodiscard]] ecos::properties& properties() const { return instance->get_properties(); }

        void set(const std::string& name, const ParameterValue& value) const
        {
            if (!trySet(name, value))
                throw std::runtime_error(std::format("FMU '{}' has no parameter '{}' of that type", spec.name, name));
        }

    private:
        [[nodiscard]] bool trySet(const std::string& name, const ParameterValue& value) const
        {
            auto& p = properties();
            if (const auto* number = std::get_if<double>(&value)) {
                if (auto* real = p.get_real_property(name)) {
                    real->set_value(*number);
                    return true;
                }
                auto* integer = p.get_int_property(name);
                if (!integer || *number != std::trunc(*number) || std::abs(*number) > 2147483647.0) return false;
                integer->set_value(static_cast<int>(*number));
                return true;
            }
            if (const auto* flag = std::get_if<bool>(&value)) {
                auto* boolean = p.get_bool_property(name);
                if (boolean) boolean->set_value(*flag);
                return boolean != nullptr;
            }
            auto* text = p.get_string_property(name);
            if (text) text->set_value(std::get<std::string>(value));
            return text != nullptr;
        }
    };

    Fmu::Fmu(const FmuSpec& spec, const std::filesystem::path& directory)
        : m(std::make_unique<Impl>())
    {
        const auto file = spec.file.is_absolute() ? spec.file : directory / spec.file;
        if (!exists(file)) throw std::runtime_error(std::format("FMU '{}': no file '{}'", spec.name, file.string()));
        m->spec = spec;
        m->version = fmuVersion(file);
        if (!spec.minVersion.empty() && (m->version.empty() || !versionAtLeast(m->version, spec.minVersion)))
            throw std::runtime_error(std::format("FMU '{}' has version '{}'; the profile needs at least {}", spec.name,
                m->version, spec.minVersion));
        m->model = ecos::default_model_resolver()->resolve(std::filesystem::absolute(file).string());
        if (!m->model) throw std::runtime_error(std::format("FMU '{}' cannot be loaded", file.string()));
        m->instance = m->model->instantiate(spec.name);

        m->instance->enter_initialization_mode(0.0);
        for (const auto& [name, value] : spec.parameters) m->set(name, value);
        m->properties().apply_sets();
        m->instance->exit_initialization_mode();
        m->properties().apply_gets();
    }

    Fmu::~Fmu()
    {
        try {
            m->instance->terminate();
        } catch (...) { // NOLINT(bugprone-empty-catch): the run is over and a destructor must not throw
        }
    }

    const std::string& Fmu::name() const noexcept { return m->spec.name; }
    const std::string& Fmu::version() const noexcept { return m->version; }
    bool Fmu::hasReal(const std::string& port) const { return m->properties().get_real_property(port) != nullptr; }
    bool Fmu::hasInteger(const std::string& port) const { return m->properties().get_int_property(port) != nullptr; }

    std::map<std::string, PortType> Fmu::ports() const
    {
        std::map<std::string, PortType> out;
        for (const auto& name : m->properties().get_property_names()) {
            if (hasReal(name)) out[name] = PortType::Real;
            if (hasInteger(name)) out[name] = PortType::Integer;
        }
        return out;
    }

    double Fmu::real(const std::string& port) const
    {
        const auto* p = m->properties().get_real_property(port);
        if (!p) throw std::runtime_error(std::format("FMU '{}' has no Real port '{}'", name(), port));
        return p->get_value();
    }

    int Fmu::integer(const std::string& port) const
    {
        const auto* p = m->properties().get_int_property(port);
        if (!p) throw std::runtime_error(std::format("FMU '{}' has no Integer port '{}'", name(), port));
        return p->get_value();
    }

    void Fmu::setReal(const std::string& port, double value)
    {
        auto* p = m->properties().get_real_property(port);
        if (!p) throw std::runtime_error(std::format("FMU '{}' has no Real port '{}'", name(), port));
        p->set_value(value);
    }

    int Fmu::every() const noexcept { return m->spec.every; }
    void Fmu::connect(const Sources& sources) { copy(m->spec.inputs, sources); }
    void Fmu::connectInitial(const Sources& sources) { copy(m->spec.initialInputs, sources); }

    void Fmu::copy(const Inputs& inputs, const Sources& sources)
    {
        auto& in = m->properties();
        for (const auto& [port, input] : inputs) {
            const std::string& from = input.from;
            const bool converted = input.scale != 1.0 || input.offset != 0.0;
            const auto colon = from.find(':');
            const std::string instance = from.substr(0, colon);
            const std::string out = from.substr(colon + 1);
            if (instance == "field") {
                const auto value = sources.field.find(out);
                auto* a = in.get_real_property(port);
                if (value == sources.field.end() || !a)
                    throw std::runtime_error(std::format("FMU '{}': '{}' must be a Real port and '{}' one of field:x_ut, "
                                                         "field:y_ut and field:z_ut",
                        name(), port, from));
                a->set_value(converted ? input.scale * value->second + input.offset : value->second);
                continue;
            }
            const auto it = sources.fmus.find(instance);
            if (it == sources.fmus.end())
                throw std::runtime_error(std::format("FMU '{}': input '{}' comes from '{}', which has not been stepped "
                                                     "before it",
                    name(), port, from));
            auto& source = it->second->m->properties();
            if (auto *a = in.get_real_property(port), *b = source.get_real_property(out); a && b)
                a->set_value(converted ? input.scale * b->get_value() + input.offset : b->get_value());
            else if (converted)
                throw std::runtime_error(std::format("FMU '{}': '{}' has a scale or an offset, so '{}' must be a Real port "
                                                     "on both sides",
                    name(), port, from));
            else if (auto* c = in.get_int_property(port), *d = source.get_int_property(out); c && d)
                c->set_value(d->get_value());
            else if (auto* e = in.get_bool_property(port), *f = source.get_bool_property(out); e && f)
                e->set_value(f->get_value());
            else if (auto* g = in.get_string_property(port), *h = source.get_string_property(out); g && h)
                g->set_value(h->get_value());
            else
                throw std::runtime_error(
                    std::format("FMU '{}': '{}' and '{}' are not two ports of one type", name(), port, from));
        }
    }

    void Fmu::step(double t_s, double h_s)
    {
        m->properties().apply_sets();
        m->instance->step(t_s, h_s);
        m->properties().apply_gets();
    }

    Vehicle::Vehicle(const Profile& profile, const std::filesystem::path& directory)
        : m_profile(profile)
        , m_clock(profile.step_usec)
        , m_plant(std::make_unique<Fmu>(profile.plant, directory))
        , m_hold(std::make_unique<Fmu>(profile.hold, directory))
    {
        for (const auto& [name, port] : profile.truth)
            if (!m_plant->hasReal(port))
                throw std::runtime_error(std::format("the plant has no Real output '{}' for 'truth.{}'", port, name));
        for (const auto& a : profile.actuators)
            if (!m_plant->hasReal(a.port) || !m_hold->hasReal(a.port))
                throw std::runtime_error(
                    std::format("the plant and the hold controller must both have the Real port '{}'", a.port));
        m_actuators.emplace(profile.actuators, [&](const std::string& port) { return m_plant->real(port); });

        for (const auto& spec : profile.sensors)
            for (const auto* list : { &spec.inputs, &spec.initialInputs })
                m_needsField |= std::ranges::any_of(*list, [](const auto& i) { return i.second.from.starts_with("field:"); });
        m_state.truth = readTruth();
        updateField();

        m_all.fmus["plant"] = m_plant.get();
        m_hold->connect(m_all); // checks the connections, as below
        for (const auto& spec : profile.sensors) {
            if (m_all.fmus.contains(spec.name) || spec.name == "field")
                throw std::runtime_error(std::format("the name '{}' of a sensor FMU is taken", spec.name));
            m_sensors.push_back(std::make_unique<Fmu>(spec, directory));
            // Checks the connections; the inputs are set again before the first step, the initial ones are not.
            auto& sensor = *m_sensors.back();
            sensor.connect(sensor.every() > 1 ? Sources{ { { "plant", m_plant.get() } }, m_all.field } : m_all);
            sensor.connectInitial(m_all);
            m_all.fmus[spec.name] = m_sensors.back().get();
        }
        if (!profile.decoder.empty()) {
            const Fmu* d = m_all.fmus.at(profile.decoder);
            m_decoder.emplace(MeasurementPorts::Source{ d->ports(), [d](const std::string& p) { return d->integer(p); },
                [d](const std::string& p) { return d->real(p); } });
            for (const auto& [channel, source] : profile.channels)
                if (source == "fmu" && !m_decoder->has(channel))
                    throw ContractError(std::format("the decoder '{}' has no channel '{}'", profile.decoder, channel));
        }
        if (std::ranges::any_of(profile.channels, [](const auto& c) { return c.second == "ideal"; }))
            m_ideal.emplace(profile.seed, profile.date, m_clock.period_s());
        m_state.measurements = combine();
        m_tracker.emplace(m_state.measurements);
    }

    void Vehicle::updateField()
    {
        if (!m_needsField) return;
        const auto b = magneticField_body_uT(m_state.truth, m_profile.date);
        m_all.field = { { "x_ut", b[0] }, { "y_ut", b[1] }, { "z_ut", b[2] } };
    }

    Truth Vehicle::readTruth() const
    {
        const auto v = [&](const char* name) { return m_plant->real(m_profile.truth.at(name)); };
        return { v("latitude_deg"), v("longitude_deg"), v("altitude_m"), v("yaw_rad"), v("pitch_rad"), v("roll_rad"),
            { v("p_rad_s"), v("q_rad_s"), v("r_rad_s") }, { v("v_north_m_s"), v("v_east_m_s"), v("v_down_m_s") },
            { v("f_x_m_s2"), v("f_y_m_s2"), v("f_z_m_s2") }, v("static_pressure_Pa"), v("temperature_K"),
            v("dynamic_pressure_Pa"), v("true_airspeed_m_s") };
    }

    Measurements Vehicle::combine() const
    {
        const Measurements decoded = m_decoder ? m_decoder->read() : Measurements{};
        const Measurements ideal = m_ideal ? m_ideal->current() : Measurements{};
        Measurements out;
        for (const auto& [channel, source] : m_profile.channels) {
            const Measurements& from = source == "fmu" ? decoded : ideal;
            if (channel == "imu") out.imu = from.imu;
            if (channel == "baro") out.baro = from.baro;
            if (channel == "gnss") out.gnss = from.gnss;
            if (channel == "mag") out.mag = from.mag;
            if (channel == "diffp") out.diffp = from.diffp;
        }
        return out;
    }

    const Vehicle::State& Vehicle::step(long k, const Controls* controls)
    {
        const double t0 = m_clock.seconds(k - 1);
        const double h = m_clock.period_s();
        if (controls)
            m_state.inputs = m_actuators->apply(*controls);
        else {
            m_hold->connect(m_all);
            m_hold->step(t0, h);
            m_state.inputs.clear();
            for (const auto& a : m_profile.actuators) m_state.inputs[a.port] = m_hold->real(a.port);
        }
        // Slow FMUs measure at the start of their interval.
        Sources stepped{ { { "plant", m_plant.get() } }, m_all.field };
        for (const auto& sensor : m_sensors)
            if (sensor->every() > 1 && (k - 1) % sensor->every() == 0) {
                sensor->connect(stepped);
                sensor->step(t0, sensor->every() * h);
            }

        for (const auto& [port, value] : m_state.inputs) m_plant->setReal(port, value);
        m_plant->step(t0, h);
        m_state.truth = readTruth();
        updateField();
        stepped.field = m_all.field;

        // Each may read what an earlier one of the list has just produced.
        for (const auto& sensor : m_sensors) {
            if (sensor->every() == 1) {
                sensor->connect(stepped);
                sensor->step(t0, h);
            }
            stepped.fmus[sensor->name()] = sensor.get();
        }
        if (m_ideal) m_ideal->sample(k, m_state.truth);
        m_state.measurements = combine();
        m_state.fresh = m_tracker->update(m_state.measurements);
        return m_state;
    }

    std::map<std::string, std::string> Vehicle::versions() const
    {
        std::map<std::string, std::string> out{ { "plant", m_plant->version() }, { "hold", m_hold->version() } };
        for (const auto& s : m_sensors) out[s->name()] = s->version();
        return out;
    }

} // namespace Aetherion::Px4Bridge

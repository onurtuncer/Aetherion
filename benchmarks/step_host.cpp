// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// Steps an unpacked FMI 2.0 co-simulation FMU and times every fmi2DoStep with a
// monotonic clock (ADR-0017). It knows nothing of the model and carries no
// instrumentation. Samples stay in memory until the run is over.
//
// benchmarks/bench.py calls it; the options are those of parse() below.
//
// Output, next to the prefix:
//   .steps.csv   step, wall time and CPU time of this thread [ns], FMI status
//   .outputs.f64 the requested Real outputs after every step, row by row
//   .run.json    initialisation time, context switches, CPU migrations

#include <fmi2Functions.h>

#include <chrono>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <format>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <dlfcn.h>
#include <sched.h>
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>
#endif

namespace {

    struct Options
    {
        std::string library, guid, resources, prefix;
        double step_s{ 0.01 };
        long steps{ 0 };
        std::vector<std::pair<fmi2ValueReference, double>> parameters;
        std::vector<fmi2ValueReference> outputs;
        long delayStep{ -1 }; ///< Tests the reporting of outliers.
        double delay_s{ 0.0 };
        double pause_s{ 0.0 };                ///< Between initialisation and the first step: time to connect a viewer.
        int perfControl{ -1 }, perfAck{ -1 }; ///< Of `perf stat --control`: counts the steps and nothing else.
    };

    Options parse(int argc, char** argv)
    {
        Options o;
        for (int i = 1; i + 1 < argc; i += 2) {
            const std::string name = argv[i], value = argv[i + 1];
            if (name == "--library")
                o.library = value;
            else if (name == "--guid")
                o.guid = value;
            else if (name == "--resources")
                o.resources = value;
            else if (name == "--prefix")
                o.prefix = value;
            else if (name == "--step")
                o.step_s = std::stod(value);
            else if (name == "--steps")
                o.steps = std::stol(value);
            else if (name == "--output")
                o.outputs.push_back(static_cast<fmi2ValueReference>(std::stoul(value)));
            else if (name == "--set") {
                const auto eq = value.find('=');
                o.parameters.emplace_back(static_cast<fmi2ValueReference>(std::stoul(value.substr(0, eq))),
                    std::stod(value.substr(eq + 1)));
            } else if (name == "--delay-step")
                o.delayStep = std::stol(value);
            else if (name == "--delay")
                o.delay_s = std::stod(value);
            else if (name == "--pause")
                o.pause_s = std::stod(value);
            else if (name == "--perf-control")
                o.perfControl = std::stoi(value);
            else if (name == "--perf-ack")
                o.perfAck = std::stoi(value);
            else
                throw std::invalid_argument("unknown option " + name);
        }
        if (o.library.empty() || o.prefix.empty() || o.steps < 1 || !(o.step_s > 0.0))
            throw std::invalid_argument("--library, --prefix, --step and --steps are required");
        return o;
    }

    class Library
    {
    public:
        explicit Library(const std::string& path)
        {
#ifdef _WIN32
            m_handle = LoadLibraryA(path.c_str());
#else
            m_handle = dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
#endif
            if (!m_handle) throw std::runtime_error("cannot load " + path);
            // Never unloaded: an FMU built for Tracy has threads of its own.
        }
        template <class F>
        F* get(const char* name) const
        {
#ifdef _WIN32
            auto* p = reinterpret_cast<F*>(GetProcAddress(m_handle, name));
#else
            auto* p = reinterpret_cast<F*>(dlsym(m_handle, name));
#endif
            if (!p) throw std::runtime_error(std::string("the FMU has no ") + name);
            return p;
        }

    private:
#ifdef _WIN32
        HMODULE m_handle;
#else
        void* m_handle;
#endif
    };

    std::int64_t wall_ns()
    {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    /// CPU time of this thread. A step that is slow only on the wall clock was
    /// waiting, not computing.
    std::int64_t cpu_ns()
    {
#ifdef _WIN32
        FILETIME a, b, kernel, user;
        GetThreadTimes(GetCurrentThread(), &a, &b, &kernel, &user);
        const auto ticks = [](const FILETIME& f) { return (static_cast<std::int64_t>(f.dwHighDateTime) << 32) | f.dwLowDateTime; };
        return 100 * (ticks(kernel) + ticks(user));
#else
        timespec t{};
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
        return static_cast<std::int64_t>(t.tv_sec) * 1'000'000'000 + t.tv_nsec;
#endif
    }

    int cpu()
    {
#ifdef __linux__
        return sched_getcpu();
#else
        return -1;
#endif
    }

    struct Switches
    {
        long voluntary{ -1 }, involuntary{ -1 }; ///< -1: not available here
    };
    Switches switches()
    {
#ifdef __linux__
        rusage u{};
        getrusage(RUSAGE_THREAD, &u);
        return { u.ru_nvcsw, u.ru_nivcsw };
#else
        return {};
#endif
    }

    void perf(const Options& o, const char* command)
    {
#ifndef _WIN32
        if (o.perfControl < 0) return;
        const std::string text = std::string(command) + "\n";
        char answer[8];
        if (write(o.perfControl, text.data(), text.size()) < 0 || (o.perfAck >= 0 && read(o.perfAck, answer, sizeof answer) <= 0))
            throw std::runtime_error("perf does not answer");
#else
        static_cast<void>(o);
        static_cast<void>(command);
#endif
    }

    void log(void*, fmi2String, fmi2Status status, fmi2String, fmi2String message, ...)
    {
        if (status == fmi2OK) return;
        va_list args;
        va_start(args, message);
        std::vfprintf(stderr, message, args);
        va_end(args);
        std::fputc('\n', stderr);
    }

    void ok(fmi2Status s, const char* what)
    {
        if (s != fmi2OK && s != fmi2Warning) throw std::runtime_error(std::format("{} failed (status {})", what, static_cast<int>(s)));
    }

    struct Sample
    {
        std::int64_t wall, cpu;
        int status;
    };

    int run(const Options& o)
    {
        const Library fmu(o.library);
        const auto instantiate = fmu.get<fmi2InstantiateTYPE>("fmi2Instantiate");
        const auto setReal = fmu.get<fmi2SetRealTYPE>("fmi2SetReal");
        const auto getReal = fmu.get<fmi2GetRealTYPE>("fmi2GetReal");
        const auto doStep = fmu.get<fmi2DoStepTYPE>("fmi2DoStep");

        const auto initStart = wall_ns();
        fmi2CallbackFunctions callbacks{ log, std::calloc, std::free, nullptr, nullptr };
        fmi2Component c = instantiate("bench", fmi2CoSimulation, o.guid.c_str(), o.resources.c_str(), &callbacks, fmi2False, fmi2False);
        if (!c) throw std::runtime_error("fmi2Instantiate failed");
        ok(fmu.get<fmi2SetupExperimentTYPE>("fmi2SetupExperiment")(c, fmi2False, 0.0, 0.0, fmi2False, 0.0), "fmi2SetupExperiment");
        ok(fmu.get<fmi2EnterInitializationModeTYPE>("fmi2EnterInitializationMode")(c), "fmi2EnterInitializationMode");
        for (const auto& [reference, value] : o.parameters) ok(setReal(c, &reference, 1, &value), "fmi2SetReal");
        ok(fmu.get<fmi2ExitInitializationModeTYPE>("fmi2ExitInitializationMode")(c), "fmi2ExitInitializationMode");
        const auto init = wall_ns() - initStart;

        std::vector<Sample> samples(static_cast<std::size_t>(o.steps));
        const std::size_t width = o.outputs.size();
        std::vector<double> outputs(samples.size() * width);
        std::this_thread::sleep_for(std::chrono::duration<double>(o.pause_s));

        const auto before = switches();
        long migrations = 0;
        int on = cpu();
        perf(o, "enable");
        long done = 0;
        for (long k = 0; k < o.steps; ++k) {
            const auto c0 = cpu_ns();
            const auto w0 = wall_ns();
            if (k == o.delayStep) std::this_thread::sleep_for(std::chrono::duration<double>(o.delay_s));
            const fmi2Status s = doStep(c, static_cast<double>(k) * o.step_s, o.step_s, fmi2True);
            const auto w1 = wall_ns();
            samples[static_cast<std::size_t>(k)] = { w1 - w0, cpu_ns() - c0, static_cast<int>(s) };
            if (const int now = cpu(); now != on) {
                ++migrations;
                on = now;
            }
            ++done;
            if (s != fmi2OK && s != fmi2Warning) break; // the rest of the run would mean nothing
            if (width) ok(getReal(c, o.outputs.data(), width, &outputs[static_cast<std::size_t>(k) * width]), "fmi2GetReal");
        }
        perf(o, "disable");
        const auto after = switches();
        fmu.get<fmi2TerminateTYPE>("fmi2Terminate")(c);

        std::ofstream steps(o.prefix + ".steps.csv");
        steps << "step,wall_ns,cpu_ns,status\n";
        for (long k = 0; k < done; ++k) {
            const auto& s = samples[static_cast<std::size_t>(k)];
            steps << k << ',' << s.wall << ',' << s.cpu << ',' << s.status << '\n';
        }
        std::ofstream(o.prefix + ".outputs.f64", std::ios::binary)
            .write(reinterpret_cast<const char*>(outputs.data()), static_cast<std::streamsize>(static_cast<std::size_t>(done) * width * sizeof(double)));
        std::ofstream(o.prefix + ".run.json") << std::format(
            "{{\"initialisation_ns\": {}, \"steps_requested\": {}, \"steps_done\": {}, \"voluntary_switches\": {}, "
            "\"involuntary_switches\": {}, \"cpu_migrations\": {}}}\n",
            init, o.steps, done, after.voluntary - before.voluntary, after.involuntary - before.involuntary, migrations);
        if (!steps) throw std::runtime_error("cannot write the samples");
        return EXIT_SUCCESS;
    }

} // namespace

int main(int argc, char** argv)
{
    try {
        return run(parse(argc, argv));
    } catch (const std::exception& e) {
        std::cerr << "aetherion_step_host: " << e.what() << '\n';
        return EXIT_FAILURE;
    }
}

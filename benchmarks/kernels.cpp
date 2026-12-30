// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// Kernels of an F-16 step, each on a fixed set of inputs prepared outside the
// timed loop (ADR-0017). Results are checked outside the timing too: a kernel
// that returns something else stops with an error instead of a time.
//
// Repetitions, warm-up and minimum time come from the command line; see
// benchmarks/bench.py for the values used.

// First: it brings Eigen's NumTraits for CppAD scalars, which must be known before anything uses them.
#include <Aetherion/Math/SE23.h>

#include <Aetherion/FlightDynamics/Policies/F16/F16Types.h>
#include <Aetherion/FlightDynamics/Trim/TrimBodyRates.h>
#include <Aetherion/FlightDynamics/Trim/TrimSolver.h>
#include <Aetherion/FlightDynamics/Trim/TrimWeight.h>
#include <Aetherion/Math/Lie/SE3.h>
#include <Aetherion/RigidBody/BuildInitialState.h>
#include <Aetherion/RigidBody/Config.h>
#include <Aetherion/RigidBody/StateLayout.h>
#include <Aetherion/Serialization/DAVEML/DAVEMLAeroModel.h>
#include <Aetherion/Serialization/DAVEML/LoadInertiaFromDAVEML.h>

#include <benchmark/benchmark.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <numbers>
#include <random>
#include <string>
#include <vector>

namespace {

    using namespace Aetherion;
    using SE3d = Math::Lie::SE3<double>;
    using Vec6 = Eigen::Matrix<double, 6, 1>;
    using VF = Examples::F16SteadyFlight::F16VF;
    using Stepper = Examples::F16SteadyFlight::F16Stepper;
    using Integrator = Stepper::Integrator;
    using Residual = Integrator::Residual;
    using KeptTape = ODE::RKMK::Core::ParametricCppADResidualJacobian<Residual>;
    using State = RigidBody::StateD;
    using Model = Serialization::DAVEMLAeroModel;

    constexpr double kStep_s = 0.01;
    constexpr std::size_t kCorpus = 64;
    const std::string kData = AETHERION_BENCH_DATA_DIR;

    // std::uniform_real_distribution differs between standard libraries; this does not.
    double uniform(std::mt19937& g, double lo, double hi)
    {
        return lo + (hi - lo) * (static_cast<double>(g()) / 4294967296.0);
    }

    /// F16Plant's case 11: trimmed at 10 013 ft, 565.685 ft/s, heading 45 deg.
    struct F16
    {
        std::shared_ptr<const Model> aero = std::make_shared<const Model>(kData + "/F16_aero.dml");
        std::unique_ptr<VF> field;
        State state{};
        double el_deg{ 0.0 };

        F16()
        {
            constexpr double kFt = 0.3048, kDeg = std::numbers::pi / 180.0;
            constexpr double kLat = 36.01917, kLon = -75.67444, kHeading = 45.0, kAlt_ft = 10013.0, kVt_fps = 565.685;
            constexpr double kXcg_ft = 1.132;
            const auto prop = std::make_shared<const Serialization::DAVEMLPropModel>(kData + "/F16_prop.dml");
            const auto ip = Serialization::LoadInertiaFromDAVEML(kData + "/F16_inertia.dml");
            const double vN = kVt_fps * kFt * std::cos(kHeading * kDeg), vE = kVt_fps * kFt * std::sin(kHeading * kDeg);
            FlightDynamics::TrimInputs in{};
            in.vt_fps = kVt_fps;
            in.alt_ft = kAlt_ft;
            in.weight_lbf = FlightDynamics::LevelFlightTrimWeight_lbf(ip.mass_kg, kLat, kAlt_ft * kFt, vN, vE);
            in.bodyRates = FlightDynamics::LevelFlightBodyRates(kLat, kAlt_ft * kFt, vN, vE, kHeading, 0.0, 0.0);
            const auto trim = FlightDynamics::TrimSolver(*aero, *prop, kXcg_ft).solve(in);

            RigidBody::Config c{};
            c.pose.lat_deg = kLat;
            c.pose.lon_deg = kLon;
            c.pose.alt_m = kAlt_ft * kFt;
            c.pose.azimuth_deg = kHeading;
            c.pose.zenith_deg = 90.0 - trim.alpha_deg;
            c.velocityNED.north_mps = vN;
            c.velocityNED.east_mps = vE;
            c.bodyRates = FlightDynamics::LevelFlightBodyRates(kLat, kAlt_ft * kFt, vN, vE, kHeading, trim.alpha_deg, 0.0);
            c.inertialParameters = ip;
            const auto x = RigidBody::BuildInitialStateVector(c, 0.0);
            using L = RigidBody::StateLayout;
            state.g.p << x[L::IDX_P], x[L::IDX_P + 1], x[L::IDX_P + 2];
            state.g.R = Eigen::Quaterniond(x[L::IDX_Q], x[L::IDX_Q + 1], x[L::IDX_Q + 2], x[L::IDX_Q + 3])
                            .normalized()
                            .toRotationMatrix();
            state.nu_B << x[L::IDX_W], x[L::IDX_W + 1], x[L::IDX_W + 2], x[L::IDX_V], x[L::IDX_V + 1], x[L::IDX_V + 2];
            state.m = x[L::IDX_M];
            el_deg = trim.el_deg;
            field = std::make_unique<VF>(ip, FlightDynamics::J2GravityPolicy{},
                FlightDynamics::F16AeroPolicy(aero, trim.el_deg, 0.0, 0.0, kXcg_ft * kFt),
                FlightDynamics::F16PropPolicy(prop, trim.pwr_pct));
        }

        /// The stage equations of one step from @ref state with the vertical
        /// speed changed by @p dw [m/s]: same tape, other parameters.
        [[nodiscard]] Residual residual(double dw) const
        {
            Eigen::VectorXd x0(7);
            x0 << state.nu_B, state.m;
            x0(5) += dw;
            return { Math::Lie::detail::extract_q_double(state.g), Math::Lie::detail::extract_p_double(state.g), x0, 0.0,
                kStep_s, Integrator::Tableau::radau_iia_3stage_order5(), RigidBody::KinematicsXiField{}, *field };
        }
        /// Explicit Euler from that state: where Newton starts.
        [[nodiscard]] Eigen::VectorXd guess(double dw) const
        {
            Eigen::Matrix<double, 7, 1> x0;
            x0 << state.nu_B, state.m;
            x0(5) += dw;
            const Eigen::Matrix<double, 7, 1> f = (*field)(0.0, state.g, x0);
            Eigen::VectorXd z(Integrator::NewtonDim);
            for (int i = 0; i < Integrator::Stages; ++i)
                z.segment(Integrator::BlockDim * i, Integrator::BlockDim) << kStep_s * x0.head<6>(), kStep_s * f;
            return z;
        }
    };

    const F16& f16()
    {
        static const F16 one;
        return one;
    }

    struct Point
    {
        Residual residual;
        Eigen::VectorXd z;
    };
    /// Stage equations around trim, close enough together to share one tape.
    const std::vector<Point>& points()
    {
        static const std::vector<Point> corpus = [] {
            std::mt19937 g(17);
            std::vector<Point> out;
            for (std::size_t i = 0; i < kCorpus; ++i) {
                const double dw = uniform(g, -0.05, 0.05);
                out.push_back({ f16().residual(dw), f16().guess(dw) });
            }
            return out;
        }();
        return corpus;
    }

    /// Everything a kernel needs beside its loop.
    void report(benchmark::State& state, bool ok, std::size_t operations = kCorpus)
    {
        if (!ok) state.SkipWithError("the results are not the reference values");
        state.SetItemsProcessed(state.iterations() * static_cast<std::int64_t>(operations));
    }

    void SE3Exp(benchmark::State& state)
    {
        std::mt19937 g(1);
        std::vector<Vec6> xi(kCorpus);
        for (auto& x : xi)
            for (int i = 0; i < 6; ++i) x(i) = uniform(g, -1.0, 1.0);
        for (std::size_t i = 0; i < kCorpus; i += 8) xi[i] *= 1e-6; // the small-angle branch
        std::vector<SE3d> out(kCorpus);
        for (auto _ : state) {
            for (std::size_t i = 0; i < kCorpus; ++i) out[i] = SE3d::Exp(xi[i]);
            benchmark::DoNotOptimize(out.data());
            benchmark::ClobberMemory();
        }
        bool ok = true;
        for (std::size_t i = 0; i < kCorpus; ++i) {
            const SE3d one = out[i] * SE3d::Exp(-xi[i]); // the inverse
            ok &= (one.R - Eigen::Matrix3d::Identity()).norm() < 1e-14 && one.p.norm() < 1e-14 && out[i].p.norm() > 0.0;
        }
        report(state, ok);
    }

    /// The library has no SE(3) logarithm. This is the one of SE_2(3), which the
    /// navigation filter takes at every update.
    void SE23Log(benchmark::State& state)
    {
        using SE23d = Math::Lie::SE23<double>;
        std::mt19937 g(2);
        std::vector<SE23d::Tangent> xi(kCorpus);
        std::vector<SE23d> in(kCorpus);
        for (std::size_t i = 0; i < kCorpus; ++i) {
            for (int k = 0; k < 9; ++k) xi[i](k) = uniform(g, -1.0, 1.0);
            if (i % 8 == 0) xi[i] *= 1e-6;
            in[i] = SE23d::Exp(xi[i]);
        }
        std::vector<SE23d::Tangent> out(kCorpus);
        for (auto _ : state) {
            for (std::size_t i = 0; i < kCorpus; ++i) out[i] = SE23d::Log(in[i]);
            benchmark::DoNotOptimize(out.data());
            benchmark::ClobberMemory();
        }
        bool ok = true;
        for (std::size_t i = 0; i < kCorpus; ++i) ok &= (out[i] - xi[i]).norm() < 1e-12;
        report(state, ok);
    }

    /// Parsing, strict checks and binding: what happens once, at start.
    void DaveMlLoad(benchmark::State& state)
    {
        for (auto _ : state) {
            const Model m(kData + "/F16_aero.dml");
            benchmark::DoNotOptimize(&m);
        }
        report(state, true, 1);
    }

    std::vector<Model::Inputs<double>> aeroInputs()
    {
        std::mt19937 g(3);
        std::vector<Model::Inputs<double>> in(kCorpus);
        for (auto& x : in) {
            x.vt_fps = uniform(g, 400.0, 700.0);
            x.alpha_deg = uniform(g, -5.0, 20.0);
            x.beta_deg = uniform(g, -10.0, 10.0);
            x.p_rps = uniform(g, -0.5, 0.5);
            x.q_rps = uniform(g, -0.2, 0.2);
            x.r_rps = uniform(g, -0.2, 0.2);
            x.el_deg = uniform(g, -10.0, 5.0);
            x.ail_deg = uniform(g, -10.0, 10.0);
            x.rdr_deg = uniform(g, -15.0, 15.0);
        }
        return in;
    }

    void DaveMlEvaluate(benchmark::State& state)
    {
        const Model& m = *f16().aero;
        const auto in = aeroInputs();
        std::vector<Model::Outputs<double>> out(kCorpus);
        for (auto _ : state) {
            for (std::size_t i = 0; i < kCorpus; ++i) out[i] = m.evaluate(in[i]);
            benchmark::DoNotOptimize(out.data());
            benchmark::ClobberMemory();
        }
        const Model fresh(kData + "/F16_aero.dml");
        bool ok = true;
        for (std::size_t i = 0; i < kCorpus; ++i) {
            const auto e = fresh.evaluate(in[i]);
            ok &= out[i].cz == e.cz && out[i].cm == e.cm && out[i].cn == e.cn && std::isfinite(e.cz) && e.cz != 0.0;
        }
        report(state, ok);
    }

    /// The stage equations in double, without a tape.
    void ResidualDouble(benchmark::State& state)
    {
        const auto& at = points();
        std::vector<Eigen::VectorXd> out(kCorpus);
        for (auto _ : state) {
            for (std::size_t i = 0; i < kCorpus; ++i) out[i] = at[i].residual(at[i].z);
            benchmark::DoNotOptimize(out.data());
            benchmark::ClobberMemory();
        }
        KeptTape tape(Integrator::NewtonDim);
        bool ok = true;
        for (std::size_t i = 0; i < kCorpus; ++i) {
            Eigen::VectorXd r;
            tape.bind(at[i].residual);
            tape.residual(at[i].z, r);
            ok &= (r - out[i]).norm() < 1e-12;
        }
        report(state, ok);
    }

    /// Recording the tape of the stage equations and evaluating it once.
    void TapeFresh(benchmark::State& state)
    {
        const auto& at = points();
        Eigen::VectorXd r;
        std::size_t i = 0;
        double worst = 0.0;
        for (auto _ : state) {
            KeptTape tape(Integrator::NewtonDim);
            tape.bind(at[i].residual);
            tape.residual(at[i].z, r);
            benchmark::DoNotOptimize(r.data());
            i = (i + 1) % kCorpus;
        }
        const std::size_t last = (i + kCorpus - 1) % kCorpus;
        worst = (at[last].residual(at[last].z) - r).norm();
        report(state, worst < 1e-12, 1);
    }

    /// The same evaluation on a tape that is already there: new parameters, one
    /// zero-order sweep.
    void TapeRetained(benchmark::State& state)
    {
        const auto& at = points();
        KeptTape tape(Integrator::NewtonDim);
        std::vector<Eigen::VectorXd> out(kCorpus);
        const auto all = [&] {
            for (std::size_t i = 0; i < kCorpus; ++i) {
                tape.bind(at[i].residual);
                tape.residual(at[i].z, out[i]);
            }
        };
        all();
        const int recorded = tape.tape_count();
        for (auto _ : state) {
            all();
            benchmark::DoNotOptimize(out.data());
            benchmark::ClobberMemory();
        }
        bool ok = tape.tape_count() == recorded;    // or this measured recordings
        for (std::size_t i = 0; i < kCorpus; ++i) { // bit for bit the fresh tape's values
            KeptTape fresh(Integrator::NewtonDim);
            Eigen::VectorXd r;
            fresh.bind(at[i].residual);
            fresh.residual(at[i].z, r);
            ok &= r == out[i];
        }
        report(state, ok);
    }

    /// The Newton matrix from a retained tape. Argument 1: one sweep for all
    /// columns (the FMU's setting); 0: one sweep per column.
    void Jacobian(benchmark::State& state)
    {
        const auto& at = points()[0];
        KeptTape tape(Integrator::NewtonDim);
        tape.set_jacobian_single_sweep(state.range(0) != 0);
        tape.bind(at.residual);
        Eigen::VectorXd r;
        tape.residual(at.z, r);
        Eigen::MatrixXd J;
        for (auto _ : state) {
            tape.jacobian(at.z, J);
            benchmark::DoNotOptimize(J.data());
        }
        // Against central differences of the stage equations.
        double worst = 0.0;
        for (Eigen::Index c = 0; c < J.cols(); ++c) {
            const double d = 1e-6 * std::max(1.0, std::abs(at.z(c)));
            Eigen::VectorXd a = at.z, b = at.z;
            a(c) += d;
            b(c) -= d;
            const Eigen::VectorXd slope = (at.residual(a) - at.residual(b)) / (a(c) - b(c));
            worst = std::max(worst, (slope - J.col(c)).cwiseAbs().maxCoeff());
        }
        report(state, worst < 1e-5, 1);
    }

    /// Whole steps from trim. Argument 1: the tape is kept from step to step.
    void Step(benchmark::State& state)
    {
        const bool kept = state.range(0) != 0;
        ODE::RKMK::Core::NewtonOptions o{};
        o.abs_tol = 1e-12;
        o.rel_tol = 1e-10;
        o.report_step_norm = false;
        o.jacobian_single_sweep = true;
        const Stepper prototype(*f16().field, o);
        Stepper stepper = prototype;
        auto r = stepper.step(0.0, f16().state, kStep_s);
        const auto expected = r;
        double iterations = 0.0, tapes = 0.0;
        for (auto _ : state) {
            if (!kept) stepper = prototype; // a copy starts without a tape
            r = stepper.step(0.0, f16().state, kStep_s);
            benchmark::DoNotOptimize(&r);
            iterations += r.iters;
            tapes += r.tapes_recorded;
        }
        const auto n = static_cast<double>(state.iterations());
        state.counters["newton_iterations"] = iterations / n;
        state.counters["tapes_recorded"] = tapes / n;
        report(state, r.converged && r.g1.p == expected.g1.p && r.x1 == expected.x1 && (tapes == (kept ? 0.0 : n)), 1);
    }

    /// A step with its derivative, off the knots the tables have at symmetric
    /// trim. Argument 0: the state only; 1: the controls and the gust as well.
    void Linearize(benchmark::State& state)
    {
        ODE::RKMK::Core::NewtonOptions o{};
        o.abs_tol = 1e-12;
        o.rel_tol = 1e-10;
        o.jacobian_single_sweep = true;
        Stepper stepper(*f16().field, o);
        auto& aero = stepper.vectorField().aero;
        const auto [el, ail, rdr] = std::array{ f16().el_deg, 1.0, -1.0 };
        aero.setControls(el, ail, rdr);
        State at = f16().state;
        at.nu_B(4) += 3.0;

        ODE::RKMK::Core::SensitivityRequest request;
        if (state.range(0) != 0)
            for (const auto& c : stepper.vectorField().tapeCoordinates())
                (c.name.starts_with("gust") ? request.parameters : request.controls).push_back(c);
        bool ok = true;
        for (auto _ : state) {
            const auto lin = stepper.linearize(0.0, at, kStep_s, request);
            ok &= lin->ok();
            benchmark::DoNotOptimize(&lin);
        }

        // The step is that of step(), and one column is that of differences.
        const auto lin = stepper.linearize(0.0, at, kStep_s, request);
        const auto r = stepper.step(0.0, at, kStep_s);
        ok &= lin->ok() && lin->step().g1.p == r.g1.p && lin->step().x1 == r.x1;
        if (ok) {
            constexpr double d = 1e-3; // m/s of forward speed: component 9 of the state, 3 of x1
            State a = at, b = at;
            a.nu_B(3) += d;
            b.nu_B(3) -= d;
            const Eigen::VectorXd slope = (stepper.step(0.0, a, kStep_s).x1 - stepper.step(0.0, b, kStep_s).x1) / (2.0 * d);
            ok = (slope - lin->A().col(9).tail(slope.size())).cwiseAbs().maxCoeff() < 1e-7;
            state.counters["columns"] = static_cast<double>(lin->A().cols() + lin->B().cols() + lin->P().cols());
        }
        report(state, ok, 1);
    }

} // namespace

BENCHMARK(SE3Exp)->Name("SE3/Exp");
BENCHMARK(SE23Log)->Name("SE23/Log");
BENCHMARK(DaveMlLoad)->Name("DAVEML/load");
BENCHMARK(DaveMlEvaluate)->Name("DAVEML/evaluate");
BENCHMARK(ResidualDouble)->Name("stage_residual/double");
BENCHMARK(TapeFresh)->Name("stage_residual/fresh_tape");
BENCHMARK(TapeRetained)->Name("stage_residual/retained_tape");
BENCHMARK(Jacobian)->Name("stage_jacobian/single_sweep")->Arg(0)->Arg(1);
BENCHMARK(Step)->Name("step/keep_tape")->Arg(0)->Arg(1);
BENCHMARK(Linearize)->Name("step/linearize")->Arg(0)->Arg(1);
BENCHMARK_MAIN();

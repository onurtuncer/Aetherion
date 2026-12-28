// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// The generated C of the configuration with a magnetometer
// (nav-baro-gnss-mag19, generated with the tool's defaults, left-invariant with reset): layout macros, the values of the
// functions the block changes against the maps they were taped from, and the
// golden vectors replayed by a filter made of the generated functions.
// test_EkfCodeGen.cpp checks the first configuration in more depth.
// ------------------------------------------------------------------------------

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "../golden/GoldenVectors.h"
#include "EkfMaps.h"
#include "aeth_ekf_mag.h"

namespace Est = Aetherion::Estimation;
namespace CG = Aetherion::Estimation::CodeGen;
namespace Golden = Aetherion::Estimation::Golden;

namespace {
    const Est::Configuration& kCfg = Est::kNavBaroGnssMag19;
    constexpr auto kConvention = Est::kErrorConvention;
    using RowMatrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

    std::vector<double> call(CG::Function f, const std::vector<double>& in)
    {
        using Fn = void (*)(const double*, double*);
        static const std::map<CG::Function, Fn> functions{ { CG::Function::Propagate, aeth_ekf_mag_propagate },
            { CG::Function::Transition, aeth_ekf_mag_transition },
            { CG::Function::GnssPosition, aeth_ekf_mag_gnss_position },
            { CG::Function::GnssVelocity, aeth_ekf_mag_gnss_velocity },
            { CG::Function::Barometer, aeth_ekf_mag_barometer },
            { CG::Function::Magnetometer, aeth_ekf_mag_magnetometer },
            { CG::Function::Retract, aeth_ekf_mag_retract },
            { CG::Function::CovarianceReset, aeth_ekf_mag_covariance_reset } };
        REQUIRE(static_cast<int>(in.size()) == CG::totalSize(CG::inputSegments(kCfg, f)));
        std::vector<double> out(static_cast<std::size_t>(CG::totalSize(CG::outputSegments(kCfg, f))));
        functions.at(f)(in.data(), out.data());

        // Every call is also held against the map the code was taped from.
        const std::vector<double> ref = CG::evaluate<double>(kCfg, kConvention, f, in);
        const Eigen::Map<const Eigen::VectorXd> a(out.data(), static_cast<Eigen::Index>(out.size()));
        const Eigen::Map<const Eigen::VectorXd> b(ref.data(), static_cast<Eigen::Index>(ref.size()));
        const Eigen::Map<const Eigen::VectorXd> i(in.data(), static_cast<Eigen::Index>(in.size()));
        INFO(CG::name(f));
        REQUIRE((a - b).norm() <= 1e-12 * std::max(b.norm(), i.norm()));
        return out;
    }

    Golden::File load()
    {
        std::ifstream in(std::string(AETHERION_GOLDEN_VECTORS_DIR) + "/nav-baro-gnss-mag19_left-invariant_reset_relinearised.txt");
        REQUIRE(in.good());
        return Golden::read(in);
    }

    CG::Function functionOf(const std::string& kind)
    {
        if (kind == "gnss_position") return CG::Function::GnssPosition;
        if (kind == "gnss_velocity") return CG::Function::GnssVelocity;
        return kind == "barometer" ? CG::Function::Barometer : CG::Function::Magnetometer;
    }

    Golden::File runGenerated(Golden::File file)
    {
        const int n = kCfg.dimension();
        std::vector<double> x = file.state0;
        Eigen::MatrixXd P = Golden::unpackUpper(file.covariance0, n);
        for (Golden::Record& r : file.records) {
            std::vector<double> in = x;
            in.insert(in.end(), r.input.begin(), r.input.end());
            if (r.kind == "predict") {
                in.insert(in.end(), file.frame.begin(), file.frame.end());
                x = call(CG::Function::Propagate, in);
                in.insert(in.end(), file.qcDiag.begin(), file.qcDiag.end());
                const std::vector<double> t = call(CG::Function::Transition, in);
                const Eigen::Map<const RowMatrix> Phi(t.data(), n, n);
                const Eigen::Map<const RowMatrix> Qd(t.data() + n * n, n, n);
                P = Phi * P * Phi.transpose() + Qd;
            } else {
                const CG::Function f = functionOf(r.kind);
                const int m = Golden::measurementDim(r.kind);
                if (f == CG::Function::Barometer) in.insert(in.end(), file.frame.begin(), file.frame.end());
                const std::vector<double> out = call(f, in);
                const Eigen::Map<const Eigen::VectorXd> z(out.data(), m);
                const Eigen::Map<const RowMatrix> H(out.data() + m, m, n);
                const Eigen::Map<const RowMatrix> R(out.data() + m + m * n, m, m);
                const Eigen::MatrixXd Sinv = (H * P * H.transpose() + R).inverse();
                r.nis = z.dot(Sinv * z);
                r.z.assign(z.data(), z.data() + m);
                Eigen::MatrixXd K = P * H.transpose() * Sinv;
                Eigen::VectorXd delta = K * z;
                Eigen::MatrixXd Hu = H, Ru = R;
                if (f == CG::Function::GnssPosition || f == CG::Function::GnssVelocity) { // the second pass (ADR-0010)
                    std::vector<double> first = x;
                    first.insert(first.end(), delta.data(), delta.data() + n);
                    std::vector<double> again = call(CG::Function::Retract, first);
                    again.insert(again.end(), r.input.begin(), r.input.end());
                    const std::vector<double> at = call(f, again);
                    const std::vector<double> jac =
                        call(CG::Function::CovarianceReset, std::vector<double>(delta.data(), delta.data() + n));
                    Hu = Eigen::Map<const RowMatrix>(at.data() + m, m, n) * Eigen::Map<const RowMatrix>(jac.data(), n, n);
                    Ru = Eigen::Map<const RowMatrix>(at.data() + m + m * n, m, m);
                    const Eigen::VectorXd zu = Eigen::Map<const Eigen::VectorXd>(at.data(), m) + Hu * delta;
                    K = P * Hu.transpose() * (Hu * P * Hu.transpose() + Ru).inverse();
                    delta = K * zu;
                }
                std::vector<double> rin = x;
                rin.insert(rin.end(), delta.data(), delta.data() + n);
                x = call(CG::Function::Retract, rin);
                const Eigen::MatrixXd IKH = Eigen::MatrixXd::Identity(n, n) - K * Hu;
                P = IKH * P * IKH.transpose() + K * Ru * K.transpose();
                const std::vector<double> j =
                    call(CG::Function::CovarianceReset, std::vector<double>(delta.data(), delta.data() + n));
                const Eigen::Map<const RowMatrix> J(j.data(), n, n);
                P = (J * P * J.transpose()).eval();
            }
            P = (0.5 * (P + P.transpose())).eval();
            r.state = x;
            r.covariance = Golden::packUpper(P);
        }
        return file;
    }
} // namespace

TEST_CASE("EkfCodeGen: the magnetometer configuration's header", "[estimation][codegen][mag]")
{
    STATIC_REQUIRE(AETH_EKF_MAG_ERROR_DIM == 19);
    STATIC_REQUIRE(AETH_EKF_MAG_NOISE_DIM == 16);
    STATIC_REQUIRE(AETH_EKF_MAG_STATE_DIM == 25);
    STATIC_REQUIRE(AETH_EKF_MAG_STATE_MAG_BIAS == CG::StateLayout::kMagBias);
    STATIC_REQUIRE(AETH_EKF_MAG_BLOCK_MAG_BIAS_OFFSET == Est::kNavBaroGnssMag19.offset(Est::BlockId::MagBias));
    CHECK(AETH_EKF_MAG_CONFIG_HASH == kCfg.hash());
    STATIC_REQUIRE(AETH_EKF_MAG_COVARIANCE_RESET == 1);
    STATIC_REQUIRE(AETH_EKF_MAG_GNSS_UPDATE_RELINEARISED == 1);
    CHECK(std::string(AETH_EKF_MAG_CONFIG_NAME) == "nav-baro-gnss-mag19");
    const auto in = CG::inputSegments(kCfg, CG::Function::Magnetometer);
    CHECK(AETH_EKF_MAG_MAGNETOMETER_N_IN == 32);
    CHECK(AETH_EKF_MAG_MAGNETOMETER_IN_REF_FIELD == CG::offsetOf(in, "ref_field"));
    CHECK(AETH_EKF_MAG_MAGNETOMETER_IN_MEAS_SIGMA == CG::offsetOf(in, "meas_sigma"));
    CHECK(AETH_EKF_MAG_MAGNETOMETER_N_OUT == 3 + 3 * 19 + 9);
}

TEST_CASE("EkfCodeGen: generated C with a magnetometer replays its golden vectors", "[estimation][codegen][golden][mag]")
{
    const Golden::File golden = load();
    REQUIRE(golden.hash == AETH_EKF_MAG_CONFIG_HASH);
    const Golden::Comparison c = Golden::compare(golden, runGenerated(golden));
    INFO(c.summary());
    CHECK(c.passed());
    CHECK(c.worst.count(std::string(Golden::kMagBiasQuantity)) == 1);

    Golden::File perturbed = golden;
    for (Golden::Record& r : perturbed.records)
        if (r.kind == "magnetometer") r.input[4] += 1e-5; // the reference field
    CHECK_FALSE(Golden::compare(golden, runGenerated(perturbed)).passed());
}

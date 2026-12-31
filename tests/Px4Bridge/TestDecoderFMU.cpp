// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// Test double of a decoder FMU: publishes the PX4 measurement contract from
// truth, without errors. The parameters make it break one rule each. It is not
// a sensor model (ADR-0008).

#include <fmu4cpp/fmu_base.hpp>
#include <fmu4cpp/model_info.hpp>

#include <map>
#include <string>

using namespace fmu4cpp;

class TestDecoder : public fmu_base
{
public:
    FMU4CPP_CTOR(TestDecoder)
    {
        for (const char* n : { "f_x", "f_y", "f_z", "p", "q", "r", "pressure", "temperature_K" })
            register_real(std::string("truth.") + n, &truth_[n]).setCausality(causality_t::INPUT).setVariability(variability_t::CONTINUOUS);
        parameter("version", &version_);
        parameter("skip_imu_at_step", &skip_);
        parameter("repeat_imu_at_step", &repeat_);

        output("meas_contract_version", &version_);
        output("imu_count", &imuCount_);
        output("imu_t_s", &imuTime_);
        output("imu_f_x_m_s2", &f_[0]);
        output("imu_f_y_m_s2", &f_[1]);
        output("imu_f_z_m_s2", &f_[2]);
        output("imu_p_rad_s", &w_[0]);
        output("imu_q_rad_s", &w_[1]);
        output("imu_r_rad_s", &w_[2]);
        output("baro_count", &baroCount_);
        output("baro_t_s", &baroTime_);
        output("baro_p_pa", &pressure_);
        output("baro_temp_c", &temperature_);
        TestDecoder::reset();
    }

    bool do_step(double dt) override
    {
        ++step_;
        time_ += dt;
        imuCount_ += step_ == skip_ ? 2 : step_ == repeat_ ? 0
                                                           : 1;
        imuTime_ = time_;
        const char* const axes[] = { "f_x", "f_y", "f_z" };
        const char* const rates[] = { "p", "q", "r" };
        for (int i = 0; i < 3; ++i) {
            f_[i] = truth_[axes[i]];
            w_[i] = truth_[rates[i]];
        }
        if (step_ % 5 == 0) {
            ++baroCount_;
            baroTime_ = time_;
            pressure_ = truth_["pressure"];
            temperature_ = truth_["temperature_K"] - 273.15;
        }
        return true;
    }

    void reset() override
    {
        step_ = imuCount_ = baroCount_ = 0;
        time_ = 0.0;
    }

private:
    void parameter(const std::string& name, int* value)
    {
        register_integer(name, value).setCausality(causality_t::PARAMETER).setVariability(variability_t::FIXED);
    }
    void output(const std::string& name, int* value)
    {
        register_integer(name, value).setCausality(causality_t::OUTPUT).setVariability(variability_t::DISCRETE);
    }
    void output(const std::string& name, double* value)
    {
        register_real(name, value).setCausality(causality_t::OUTPUT).setVariability(variability_t::DISCRETE);
    }

    std::map<std::string, double> truth_; // node based: the addresses given to register_real stay valid
    int version_{ 1 }, skip_{ -1 }, repeat_{ -1 };
    int step_{ 0 }, imuCount_{ 0 }, baroCount_{ 0 };
    double time_{ 0.0 }, imuTime_{ 0.0 }, baroTime_{ 0.0 }, pressure_{ 0.0 }, temperature_{ 0.0 };
    double f_[3]{}, w_[3]{};
};

model_info fmu4cpp::get_model_info()
{
    model_info info;
    info.modelName = "TestDecoder";
    info.description = "Test double of a decoder FMU for the PX4 measurement contract";
    return info;
}

FMU4CPP_INSTANTIATE(TestDecoder);

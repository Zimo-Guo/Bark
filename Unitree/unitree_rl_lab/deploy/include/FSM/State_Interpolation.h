// Copyright (c) 2025, Unitree Robotics Co., Ltd.
// All rights reserved.

#pragma once

#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "FSMState.h"
#include "LinearInterpolator.h"

class State_Interpolation : public FSMState
{
public:
    State_Interpolation(int state, std::string state_string = "Interpolation")
    : FSMState(state, state_string), state_string_(std::move(state_string))
    {
        const auto cfg = param::config["FSM"][state_string_];
        if (!cfg || !cfg["kp"] || !cfg["kd"] || !cfg["ts"] || !cfg["qs"])
        {
            throw std::runtime_error(
                "State_" + state_string_ + ": missing kp, kd, ts, or qs configuration");
        }

        kp_ = cfg["kp"].as<std::vector<float>>();
        kd_ = cfg["kd"].as<std::vector<float>>();
        ts_ = cfg["ts"].as<std::vector<float>>();
        qs_ = cfg["qs"].as<std::vector<std::vector<float>>>();

        validate_config();
    }

    void enter() override
    {
        for (std::size_t i = 0; i < kp_.size(); ++i)
        {
            auto & motor = lowcmd->msg_.motor_cmd()[i];
            motor.kp() = kp_[i];
            motor.kd() = kd_[i];
            motor.dq() = 0;
            motor.tau() = 0;
        }

        // Start from the measured pose so entering an action does not introduce
        // a discontinuous position command.
        for (std::size_t i = 0; i < kp_.size(); ++i)
        {
            qs_[0][i] = lowstate->msg_.motor_state()[i].q();
        }

        t0_ = static_cast<double>(
            unitree::common::GetCurrentTimeMillisecond()) * 1e-3;
    }

    void run() override
    {
        const float t = static_cast<double>(
            unitree::common::GetCurrentTimeMillisecond()) * 1e-3 - t0_;
        const auto q = linear_interpolate(t, ts_, qs_);

        for (std::size_t i = 0; i < q.size(); ++i)
        {
            lowcmd->msg_.motor_cmd()[i].q() = q[i];
        }
    }

private:
    void validate_config()
    {
        if (kp_.empty() || kp_.size() != kd_.size())
        {
            throw std::runtime_error(
                "State_" + state_string_ + ": kp and kd must have the same non-zero size");
        }
        if (kp_.size() > lowcmd->msg_.motor_cmd().size())
        {
            throw std::runtime_error(
                "State_" + state_string_ + ": gain count exceeds available motors");
        }
        if (ts_.size() < 2 || ts_.size() != qs_.size())
        {
            throw std::runtime_error(
                "State_" + state_string_ + ": ts and qs must contain the same number of waypoints");
        }
        for (std::size_t i = 1; i < ts_.size(); ++i)
        {
            if (ts_[i] <= ts_[i - 1])
            {
                throw std::runtime_error(
                    "State_" + state_string_ + ": waypoint times must be strictly increasing");
            }
        }

        // The first pose is intentionally empty in config and is populated
        // from the measured joint state each time the action is entered.
        qs_[0].resize(kp_.size());
        for (std::size_t i = 1; i < qs_.size(); ++i)
        {
            if (qs_[i].size() != kp_.size())
            {
                throw std::runtime_error(
                    "State_" + state_string_ + ": waypoint joint count does not match gains");
            }
        }
    }

    std::string state_string_;
    double t0_{0.0};
    std::vector<float> kp_;
    std::vector<float> kd_;
    std::vector<float> ts_;
    std::vector<std::vector<float>> qs_;
};

REGISTER_FSM(State_Interpolation)

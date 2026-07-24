// Copyright (c) 2025, Unitree Robotics Co., Ltd.
// All rights reserved.

#pragma once

#include <stdexcept>
#include <cmath>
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
        max_abs_pitch_deg_ = cfg["max_abs_pitch_deg"]
            ? cfg["max_abs_pitch_deg"].as<float>() : 0.0f;
        max_abs_roll_deg_ = cfg["max_abs_roll_deg"]
            ? cfg["max_abs_roll_deg"].as<float>() : 0.0f;
        max_angular_speed_ = cfg["max_angular_speed"]
            ? cfg["max_angular_speed"].as<float>() : 0.0f;

        validate_config();

        if (max_abs_pitch_deg_ > 0.0f || max_abs_roll_deg_ > 0.0f ||
            max_angular_speed_ > 0.0f)
        {
            registered_checks.insert(
                registered_checks.begin(),
                std::make_pair(
                    [this]()->bool{ return unsafe_orientation(); },
                    FSMStringMap.right.at("Passive")
                )
            );
        }
    }

    void enter() override
    {
        safety_warning_emitted_ = false;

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
    bool unsafe_orientation()
    {
        const auto & quat = lowstate->msg_.imu_state().quaternion();
        const float w = quat[0];
        const float x = quat[1];
        const float y = quat[2];
        const float z = quat[3];
        const float gx = 2.0f * (w * y - x * z);
        const float gy = -2.0f * (y * z + w * x);
        const float gz = -1.0f + 2.0f * (x * x + y * y);
        const float pitch = std::atan2(gx, -gz) * 180.0f / M_PI;
        const float roll = std::atan2(gy, -gz) * 180.0f / M_PI;

        const auto & gyro = lowstate->msg_.imu_state().gyroscope();
        const float angular_speed = std::sqrt(
            gyro[0] * gyro[0] + gyro[1] * gyro[1] + gyro[2] * gyro[2]);

        const bool unsafe =
            (max_abs_pitch_deg_ > 0.0f && std::abs(pitch) > max_abs_pitch_deg_) ||
            (max_abs_roll_deg_ > 0.0f && std::abs(roll) > max_abs_roll_deg_) ||
            (max_angular_speed_ > 0.0f && angular_speed > max_angular_speed_);
        if (unsafe && !safety_warning_emitted_)
        {
            safety_warning_emitted_ = true;
            spdlog::error(
                "State_{} safety stop: pitch={:.1f} deg, roll={:.1f} deg, "
                "angular_speed={:.2f} rad/s",
                state_string_, pitch, roll, angular_speed);
        }
        return unsafe;
    }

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
    float max_abs_pitch_deg_{0.0f};
    float max_abs_roll_deg_{0.0f};
    float max_angular_speed_{0.0f};
    bool safety_warning_emitted_{false};
};

REGISTER_FSM(State_Interpolation)

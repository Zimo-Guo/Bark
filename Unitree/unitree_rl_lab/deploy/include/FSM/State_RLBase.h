// Copyright (c) 2025, Unitree Robotics Co., Ltd.
// All rights reserved.

#pragma once

#include <fstream>
#include <chrono>
#include <sstream>
#include <iomanip>
#include "FSMState.h"
#include "isaaclab/envs/mdp/actions/joint_actions.h"
#include "isaaclab/envs/mdp/terminations.h"

class State_RLBase : public FSMState
{
public:
    State_RLBase(int state_mode, std::string state_string);
    
    void enter()
    {
        // set gain
        for (int i = 0; i < env->robot->data.joint_stiffness.size(); ++i)
        {
            lowcmd->msg_.motor_cmd()[i].kp() = env->robot->data.joint_stiffness[i];
            lowcmd->msg_.motor_cmd()[i].kd() = env->robot->data.joint_damping[i];
            lowcmd->msg_.motor_cmd()[i].dq() = 0;
            lowcmd->msg_.motor_cmd()[i].tau() = 0;
        }

        // Open CSV log files with timestamp suffix
        auto t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
        std::ostringstream ts;
        ts << std::put_time(std::localtime(&t), "%Y%m%d_%H%M%S");
        std::string suffix = ts.str();

        obs_csv_.open("rl_obs_" + suffix + ".csv");
        action_csv_.open("rl_action_" + suffix + ".csv");

        // Write CSV headers
        obs_csv_ << "ang_vel_x,ang_vel_y,ang_vel_z,grav_x,grav_y,grav_z,cmd_x,cmd_y,cmd_yaw,"
            "FL_hip_rel,FR_hip_rel,RL_hip_rel,RR_hip_rel,FL_thigh_rel,FR_thigh_rel,RL_thigh_rel,RR_thigh_rel,FL_calf_rel,FR_calf_rel,RL_calf_rel,RR_calf_rel,"
            "FL_hip_vel,FR_hip_vel,RL_hip_vel,RR_hip_vel,FL_thigh_vel,FR_thigh_vel,RL_thigh_vel,RR_thigh_vel,FL_calf_vel,FR_calf_vel,RL_calf_vel,RR_calf_vel,"
            "last_FL_hip,last_FR_hip,last_RL_hip,last_RR_hip,last_FL_thigh,last_FR_thigh,last_RL_thigh,last_RR_thigh,last_FL_calf,last_FR_calf,last_RL_calf,last_RR_calf\n";

        action_csv_ << "FL_hip,FR_hip,RL_hip,RR_hip,FL_thigh,FR_thigh,RL_thigh,RR_thigh,FL_calf,FR_calf,RL_calf,RR_calf\n";

        env->robot->update();
        // Start policy thread
        policy_thread_running = true;
        policy_thread = std::thread([this]{
            using clock = std::chrono::high_resolution_clock;
            const std::chrono::duration<double> desiredDuration(env->step_dt);
            const auto dt = std::chrono::duration_cast<clock::duration>(desiredDuration);

            // Initialize timing
            auto sleepTill = clock::now() + dt;
            env->reset();

            while (policy_thread_running)
            {
                env->step();

                // Log observation and action to CSV
                if (obs_csv_.is_open()) {
                    auto & o = env->last_obs;
                    for (size_t i = 0; i < o.size(); ++i) {
                        if (i) obs_csv_ << ",";
                        obs_csv_ << o[i];
                    }
                    obs_csv_ << "\n";
                }
                if (action_csv_.is_open()) {
                    auto & a = env->last_action;
                    for (size_t i = 0; i < a.size(); ++i) {
                        if (i) action_csv_ << ",";
                        action_csv_ << a[i];
                    }
                    action_csv_ << "\n";
                }

                // Sleep
                std::this_thread::sleep_until(sleepTill);
                sleepTill += dt;
            }
        });
    }

    void run();

    void exit()
    {
        policy_thread_running = false;
        if (policy_thread.joinable()) {
            policy_thread.join();
        }
        if (obs_csv_.is_open()) obs_csv_.close();
        if (action_csv_.is_open()) action_csv_.close();
        spdlog::info("[RL] CSV logs saved");
    }

private:
    std::unique_ptr<isaaclab::ManagerBasedRLEnv> env;

    std::thread policy_thread;
    bool policy_thread_running = false;
    std::ofstream obs_csv_;
    std::ofstream action_csv_;
};

REGISTER_FSM(State_RLBase)

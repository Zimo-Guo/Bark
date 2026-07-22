#pragma once

#include <cmath>
#include "Types.h"
#include "param.h"
#include "FSM/BaseState.h"
#include "isaaclab/devices/keyboard/keyboard.h"
#include "unitree_joystick_dsl.hpp"
#include "auto_circle.h"

class FSMState : public BaseState
{
public:
    FSMState(int state, std::string state_string) 
    : BaseState(state, state_string) 
    {
        spdlog::info("Initializing State_{} ...", state_string);

        auto transitions = param::config["FSM"][state_string]["transitions"];

        if(transitions)
        {
            auto transition_map = transitions.as<std::map<std::string, std::string>>();

            for(auto it = transition_map.begin(); it != transition_map.end(); ++it)
            {
                std::string target_fsm = it->first;
                if(!FSMStringMap.right.count(target_fsm))
                {
                    spdlog::warn("FSM State_'{}' not found in FSMStringMap!", target_fsm);
                    continue;
                }

                int fsm_id = FSMStringMap.right.at(target_fsm);

                std::string condition = it->second;
                unitree::common::dsl::Parser p(condition);
                auto ast = p.Parse();
                auto func = unitree::common::dsl::Compile(*ast);
                registered_checks.emplace_back(
                    std::make_pair(
                        [func]()->bool{ return func(FSMState::lowstate->joystick); },
                        fsm_id
                    )
                );
            }
        }

        // register for all states
        registered_checks.emplace_back(
            std::make_pair(
                []()->bool{ return lowstate->isTimeout(); },
                FSMStringMap.right.at("Passive")
            )
        );
    }

    void pre_run()
    {
        lowstate->update();
        auto_circle.apply_buttons(lowstate->joystick);
        if(keyboard) keyboard->update();

        static int imu_log_cycle = 0;
        if (++imu_log_cycle >= 2000) { // ~2 seconds
            imu_log_cycle = 0;
            auto & quat = lowstate->msg_.imu_state().quaternion();
            float w = quat[0], x = quat[1], y = quat[2], z = quat[3];
            float gx = 2.0f * (w*y - x*z);
            float gy = -2.0f * (y*z + w*x);
            float gz = -1.0f + 2.0f * (x*x + y*y);
            float pitch = std::atan2(gx, -gz) * 180.0f / M_PI;
            float roll  = std::atan2(gy, -gz) * 180.0f / M_PI;
            auto & gyro = lowstate->msg_.imu_state().gyroscope();
            auto & accel = lowstate->msg_.imu_state().accelerometer();
            spdlog::info("[IMU] gravity: [{:.3f},{:.3f},{:.3f}] pitch: {:.3f} deg  roll: {:.3f} deg  gyro: [{:.3f},{:.3f},{:.3f}] accel: [{:.3f},{:.3f},{:.3f}]",
                gx, gy, gz, pitch, roll, gyro[0], gyro[1], gyro[2], accel[0], accel[1], accel[2]);
        }
    }

    void post_run()
    {
        lowcmd->unlockAndPublish();
    }

    static std::unique_ptr<LowCmd_t> lowcmd;
    static std::shared_ptr<LowState_t> lowstate;
    static std::shared_ptr<Keyboard> keyboard;
};

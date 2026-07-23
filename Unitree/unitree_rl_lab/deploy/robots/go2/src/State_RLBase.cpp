#include "FSM/State_RLBase.h"
#include "unitree_articulation.h"
#include "isaaclab/envs/mdp/observations/observations.h"
#include "isaaclab/envs/mdp/actions/joint_actions.h"

State_RLBase::State_RLBase(int state_mode, std::string state_string)
: FSMState(state_mode, state_string) 
{
    auto cfg = param::config["FSM"][state_string];
    auto policy_dir = param::parser_policy_dir(cfg["policy_dir"].as<std::string>());

    auto env_cfg = YAML::LoadFile(policy_dir / "params" / "deploy.yaml");
    if (cfg["fixed_velocity_command"])
    {
        const auto command = cfg["fixed_velocity_command"].as<std::vector<float>>();
        if (command.size() != 3)
        {
            throw std::invalid_argument(
                "FSM state '" + state_string +
                "': fixed_velocity_command must contain [vx, vy, yaw_rate]");
        }
        env_cfg["fixed_velocity_command"] = command;
        spdlog::info(
            "FSM State_{} uses fixed velocity [{:.3f}, {:.3f}, {:.3f}]",
            state_string, command[0], command[1], command[2]);
    }

    env = std::make_unique<isaaclab::ManagerBasedRLEnv>(
        env_cfg,
        std::make_shared<unitree::BaseArticulation<LowState_t::SharedPtr>>(FSMState::lowstate)
    );
    env->alg = std::make_unique<isaaclab::OrtRunner>(policy_dir / "exported" / "policy.onnx");

    float limit_angle = cfg["bad_orientation_limit_angle"]
        ? cfg["bad_orientation_limit_angle"].as<float>() : 1.0f;
    this->registered_checks.emplace_back(
        std::make_pair(
            [this, limit_angle]()->bool{ return isaaclab::mdp::bad_orientation(env.get(), limit_angle); },
            FSMStringMap.right.at("Passive")
        )
    );
}

void State_RLBase::run()
{
    auto action = env->action_manager->processed_actions();
    for(int i(0); i < env->robot->data.joint_ids_map.size(); i++) {
        lowcmd->msg_.motor_cmd()[env->robot->data.joint_ids_map[i]].q() = action[i];
    }
}

#include "FSM/CtrlFSM.h"
#include "FSM/State_Passive.h"
#include "FSM/State_FixStand.h"
#include "FSM/State_RLBase.h"
#include "FSM/State_LieDown.h"
#if __has_include("FSM/State_Bow.h")
#include "FSM/State_Bow.h"
#endif
#if __has_include("FSM/State_Interpolation.h")
#include "FSM/State_Interpolation.h"
#endif

std::unique_ptr<LowCmd_t> FSMState::lowcmd = nullptr;
std::shared_ptr<LowState_t> FSMState::lowstate = nullptr;
std::shared_ptr<Keyboard> FSMState::keyboard = nullptr;

void init_fsm_state()
{
    auto lowcmd_sub = std::make_shared<unitree::robot::go2::subscription::LowCmd>();
    usleep(0.2 * 1e6);
    if(!lowcmd_sub->isTimeout())
    {
        spdlog::critical("The other process is using the lowcmd channel, please close it first.");
        unitree::robot::go2::shutdown();
        // exit(0);
    }
    FSMState::lowcmd = std::make_unique<LowCmd_t>();
    FSMState::lowstate = std::make_shared<LowState_t>();
    spdlog::info("Waiting for connection to robot...");
    FSMState::lowstate->wait_for_connection();
    spdlog::info("Connected to robot.");
}

int main(int argc, char** argv)
{
    // Load parameters
    auto vm = param::helper(argc, argv);

    if (vm["auto-circle"].as<bool>())
    {
        const float radius = vm["circle-radius"].as<float>();
        const float speed = vm["circle-speed"].as<float>();
        const float laps = vm["circle-laps"].as<float>();
        const std::string direction = vm["circle-direction"].as<std::string>();
        if (radius < 0.3f || speed <= 0.0f || speed > 1.0f || laps < 0.0f ||
            (direction != "left" && direction != "right") || speed / radius > 1.5f)
        {
            throw std::invalid_argument("Invalid automatic circle parameters");
        }
        auto_circle.configure(radius, speed, laps, direction);
        spdlog::info("Automatic circle: radius={} m, speed={} m/s, laps={}, direction={}",
                     radius, speed, laps, direction);
    }

    std::cout << " --- Unitree Robotics --- \n";
    std::cout << "     Go2 Controller \n";

    // Unitree DDS Config
    unitree::robot::ChannelFactory::Instance()->Init(0, vm["network"].as<std::string>());

    init_fsm_state();

    // Keep locally configured optional states from preventing the core
    // controller from starting when their implementation is not installed.
    auto fsm_cfg = YAML::Clone(param::config["FSM"]);
    std::vector<std::string> unavailable_states;
    for (auto it = fsm_cfg["_"].begin(); it != fsm_cfg["_"].end(); ++it)
    {
        const auto state_name = it->first.as<std::string>();
        const auto state_type = it->second["type"]
            ? it->second["type"].as<std::string>() : state_name;
        if (!getFsmMap().count("State_" + state_type))
        {
            unavailable_states.push_back(state_name);
        }
    }
    for (const auto & state_name : unavailable_states)
    {
        spdlog::warn("Skipping unavailable optional FSM state {}", state_name);
        fsm_cfg["_"].remove(state_name);
    }

    // Initialize FSM
    auto fsm = std::make_unique<CtrlFSM>(fsm_cfg,
        &FSMState::lowstate->rx_count,
        &FSMState::lowcmd->tx_count);
    fsm->start();

    std::cout << "Press [L2 + A] to enter FixStand mode.\n";
    std::cout << "And then press [Start] to start controlling the robot.\n";
    std::cout << "Bow force tests from FixStand: [LB+X] Soft, [LB+Y] Medium, "
                 "[LB+B] Firm, [RB+B] Strong.\n";
    std::cout << "Test in that order. [LT+B] immediately enters Passive.\n";
    std::cout << "In Velocity, press [RB + Y] to start automatic circle.\n";
    std::cout << "In AutoCircle, press [RB + X] to return to joystick control.\n";

    while (true)
    {
        sleep(1);
    }
    
    return 0;
}

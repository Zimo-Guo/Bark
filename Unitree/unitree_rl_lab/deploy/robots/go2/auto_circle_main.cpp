#include "FSM/CtrlFSM.h"
#include "FSM/State_Passive.h"
#include "FSM/State_FixStand.h"
#include "FSM/State_RLBase.h"
#include "FSM/State_LieDown.h"

std::unique_ptr<LowCmd_t> FSMState::lowcmd = nullptr;
std::shared_ptr<LowState_t> FSMState::lowstate = nullptr;
std::shared_ptr<Keyboard> FSMState::keyboard = nullptr;

namespace
{
void InitFsmState()
{
    auto lowcmd_sub = std::make_shared<unitree::robot::go2::subscription::LowCmd>();
    usleep(0.2 * 1e6);
    if (!lowcmd_sub->isTimeout())
    {
        spdlog::critical("Another process is using the lowcmd channel.");
        unitree::robot::go2::shutdown();
    }

    FSMState::lowcmd = std::make_unique<LowCmd_t>();
    FSMState::lowstate = std::make_shared<LowState_t>();
    spdlog::info("Waiting for connection to simulator...");
    FSMState::lowstate->wait_for_connection();
    spdlog::info("Connected to simulator.");
}
} // namespace

int main(int argc, char **argv)
{
    auto vm = param::helper(argc, argv);
    const float radius = vm["circle-radius"].as<float>();
    const float speed = vm["circle-speed"].as<float>();
    const float laps = vm["circle-laps"].as<float>();
    const std::string direction = vm["circle-direction"].as<std::string>();

    if (radius < 0.3f || speed <= 0.0f || speed > 1.0f || laps < 0.0f ||
        (direction != "left" && direction != "right") || speed / radius > 1.5f)
    {
        std::cerr << "Invalid circle parameters.\n";
        return 1;
    }

    auto_circle.configure(radius, speed, laps, direction);
    spdlog::info("Automatic circle: radius={} m, speed={} m/s, laps={}, direction={}",
                 radius, speed, laps, direction);

    unitree::robot::ChannelFactory::Instance()->Init(
        0, vm["network"].as<std::string>());
    InitFsmState();

    // Only load the states required for the automatic circle. This keeps the
    // demo independent of optional gesture states.
    auto cfg = YAML::Clone(param::config["FSM"]);
    cfg["_"].remove("BowSoft");
    cfg["_"].remove("BowMedium");
    cfg["_"].remove("BowFirm");
    cfg["_"].remove("BowStrong");
    cfg["_"].remove("Jumping");
    spdlog::info("Creating automatic-circle FSM...");

    auto fsm = std::make_unique<CtrlFSM>(
        cfg, &FSMState::lowstate->rx_count, &FSMState::lowcmd->tx_count);
    spdlog::info("Starting automatic-circle FSM with {} states...", fsm->states.size());
    fsm->start();

    if (auto_circle.continuous)
    {
        spdlog::info("Continuous circle active; stop the process to finish.");
        while (true) sleep(1);
    }

    const double total_time = AutoCircleControl::velocity_press_end +
                              auto_circle.motion_duration + 1.0;
    while (auto_circle.elapsed() < total_time)
    {
        usleep(100000);
    }

    spdlog::info("Automatic circle complete; holding FixStand.");
    while (true) sleep(1);
}

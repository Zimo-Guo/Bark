#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

#include <unitree/robot/go2/sport/sport_client.hpp>

namespace
{
std::atomic<bool> running{true};

void SignalHandler(int)
{
  running = false;
}

void PrintUsage(const char *program)
{
  std::cout << "Usage: " << program
            << " networkInterface [radius_m] [speed_mps] [laps] [left|right]\n"
            << "Example: " << program << " eth0 1.0 0.3 1 left\n";
}
} // namespace

int main(int argc, char **argv)
{
  if (argc < 2 || argc > 6)
  {
    PrintUsage(argv[0]);
    return 1;
  }

  const std::string network_interface = argv[1];
  const double radius = argc > 2 ? std::strtod(argv[2], nullptr) : 1.0;
  const double speed = argc > 3 ? std::strtod(argv[3], nullptr) : 0.3;
  const double laps = argc > 4 ? std::strtod(argv[4], nullptr) : 1.0;
  const std::string direction = argc > 5 ? argv[5] : "left";

  if (!std::isfinite(radius) || !std::isfinite(speed) ||
      !std::isfinite(laps) || radius < 0.3 || speed <= 0.0 ||
      speed > 1.0 || laps <= 0.0 || laps > 100.0 ||
      (direction != "left" && direction != "right"))
  {
    std::cerr << "Invalid arguments. Required: radius >= 0.3 m, "
              << "0 < speed <= 1.0 m/s, 0 < laps <= 100, and direction "
              << "left or right.\n";
    PrintUsage(argv[0]);
    return 1;
  }

  const double direction_sign = direction == "left" ? 1.0 : -1.0;
  const double yaw_speed = direction_sign * speed / radius;
  if (std::abs(yaw_speed) > 1.5)
  {
    std::cerr << "Requested yaw speed " << yaw_speed
              << " rad/s exceeds the safety limit of 1.5 rad/s.\n";
    return 1;
  }

  constexpr double kPi = 3.14159265358979323846;
  const double duration_seconds = laps * 2.0 * kPi * radius / speed;

  std::signal(SIGINT, SignalHandler);
  std::signal(SIGTERM, SignalHandler);

  unitree::robot::ChannelFactory::Instance()->Init(0, network_interface);
  unitree::robot::go2::SportClient sport_client;
  sport_client.SetTimeout(10.0f);
  sport_client.Init();

  std::cout << "Circle command: radius=" << radius << " m, speed=" << speed
            << " m/s, yaw_speed=" << yaw_speed << " rad/s, laps=" << laps
            << ", duration=" << duration_seconds << " s.\n"
            << "Press Ctrl+C to stop.\n";

  using Clock = std::chrono::steady_clock;
  constexpr auto command_period = std::chrono::milliseconds(50);
  const auto start = Clock::now();
  auto next_command = start;
  int32_t result = 0;

  while (running &&
         std::chrono::duration<double>(Clock::now() - start).count() <
             duration_seconds)
  {
    result = sport_client.Move(speed, 0.0, yaw_speed);
    if (result != 0)
    {
      std::cerr << "Move command failed with code " << result << ".\n";
      running = false;
      break;
    }

    next_command += command_period;
    std::this_thread::sleep_until(next_command);
  }

  // Send the stop command more than once so a transient packet loss does not
  // leave the last velocity command active.
  for (int i = 0; i < 3; ++i)
  {
    sport_client.StopMove();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  std::cout << (result == 0 ? "Circle finished; robot stopped.\n"
                            : "Circle aborted; stop command sent.\n");
  return result == 0 ? 0 : 2;
}

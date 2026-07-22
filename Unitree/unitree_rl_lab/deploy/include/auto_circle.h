#pragma once

#include <chrono>
#include <cmath>
#include <string>

#include "unitree/dds_wrapper/common/unitree_joystick.hpp"

struct AutoCircleControl
{
    bool enabled = false;
    float speed = 0.3f;
    float yaw_speed = 0.3f;
    double motion_duration = 0.0;
    bool continuous = false;
    std::chrono::steady_clock::time_point start;

    static constexpr double stand_press_start = 0.5;
    static constexpr double stand_press_end = 2.0;
    static constexpr double velocity_press_start = 5.0;
    static constexpr double velocity_press_end = 5.5;

    void configure(float radius, float linear_speed, float laps,
                   const std::string &direction)
    {
        constexpr double pi = 3.14159265358979323846;
        enabled = true;
        continuous = laps == 0.0f;
        speed = linear_speed;
        yaw_speed = (direction == "left" ? 1.0f : -1.0f) * speed / radius;
        motion_duration = laps * 2.0 * pi * radius / speed;
        start = std::chrono::steady_clock::now();
    }

    double elapsed() const
    {
        return std::chrono::duration<double>(
            std::chrono::steady_clock::now() - start).count();
    }

    bool moving() const
    {
        const double t = elapsed();
        return enabled && t >= velocity_press_end &&
               (continuous || t < velocity_press_end + motion_duration);
    }

    void apply_buttons(unitree::common::UnitreeJoystick &joystick) const
    {
        if (!enabled) return;

        const double t = elapsed();
        if (t >= stand_press_start && t < stand_press_end)
        {
            joystick.LT(1.0f);
            joystick.A(1);
        }
        else if (t >= velocity_press_start && t < velocity_press_end)
        {
            joystick.start(1);
        }
        else if (!continuous && t >= velocity_press_end + motion_duration &&
                 t < velocity_press_end + motion_duration + 0.3)
        {
            // Return from Velocity to FixStand after completing the circle.
            joystick.LT(1.0f);
            joystick.A(1);
        }
    }
};

inline AutoCircleControl auto_circle;

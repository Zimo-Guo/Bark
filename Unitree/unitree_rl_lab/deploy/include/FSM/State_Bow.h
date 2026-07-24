// Copyright (c) 2025, Unitree Robotics Co., Ltd.
// All rights reserved.

#pragma once

#include "State_Interpolation.h"

class State_Bow : public State_Interpolation
{
public:
    State_Bow(int state, std::string state_string = "Bow")
    : State_Interpolation(state, std::move(state_string))
    {
    }
};

REGISTER_FSM(State_Bow)

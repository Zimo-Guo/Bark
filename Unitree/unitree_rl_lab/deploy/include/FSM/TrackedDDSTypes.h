// Copyright (c) 2025, Unitree Robotics Co., Ltd.
// All rights reserved.

#pragma once

#include <atomic>
#include "unitree/dds_wrapper/robots/go2/go2.h"

struct TrackedLowState : public unitree::robot::go2::subscription::LowState {
    std::atomic<uint64_t> rx_count{0};

    using SharedPtr = std::shared_ptr<TrackedLowState>;

    TrackedLowState(const std::string& topic = "rt/lowstate")
        : LowState(topic) {}

protected:
    void post_communication() override {
        rx_count.fetch_add(1, std::memory_order_relaxed);
    }
};

struct TrackedLowCmd : public unitree::robot::go2::publisher::LowCmd {
    std::atomic<uint64_t> tx_count{0};

    TrackedLowCmd(const std::string& topic = "rt/lowcmd")
        : LowCmd(topic) {}

protected:
    void post_communication() override {
        tx_count.fetch_add(1, std::memory_order_relaxed);
    }
};

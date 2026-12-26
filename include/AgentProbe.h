#pragma once
#include <stdint.h>

// 仅在 ROS 任务内使用。收到指令证明下行链路仍在工作，不必同步等待 pong。
class AgentProbe {
    uint32_t lastActivity = 0;
    unsigned misses = 0;
public:
    void received(uint32_t now) {
        lastActivity = now;
        misses = 0;
    }
    bool due(uint32_t now) const { return now - lastActivity >= 1000; }
    bool failed(uint32_t now) {
        lastActivity = now;
        return ++misses >= 2;
    }
};

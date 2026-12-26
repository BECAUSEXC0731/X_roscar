#pragma once

#include "Kinematics.h"
struct ConfigData;

enum class DriveMode { Fault, Auto, Manual, Locked, Maintenance };

struct MotionState {
    DriveMode mode = DriveMode::Fault;
    uint32_t epoch = 0, owner = 0, stamp = 0, intervalUs = 0, overruns = 0;
    uint32_t leaseStops = 0;
    float wheels[4] = {}, target[4] = {}, pwm[4] = {};
    odom_t odom = {};
};

bool motionStart(const ConfigData &cfg);
void motionTune(const ConfigData &cfg);
MotionState motionState();
void motionStop(bool maintenance = false);
void motionEndMaintenance();
bool motionSwitch(DriveMode next, uint32_t epoch);
bool motionWeb(float x, float y, float z, uint32_t epoch, uint32_t owner, uint32_t seq);
void motionRos(float x, float y, float z);
void motionRosLost();

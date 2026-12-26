#include "Motion.h"
#include "ConfigManager.h"
#include "Motor_control.h"
#include "Pid_control.h"
#include "newencoder.h"
#include "PinConfig.h"
#include <mutex>

extern float Velocity[4];

namespace {
std::mutex gate;
using Guard = std::lock_guard<std::mutex>;
WheelControl wheels[4];
MotionState state;
bool active = false;
uint32_t received = 0, sequence = 0;
constexpr uint32_t leaseMs = 800;

// 锁只覆盖内存和本地 GPIO/LEDC，不包含网络、I2C 或闪存操作。
void brake(DriveMode next, bool invalidate = true)
{
    active = false;
    state.mode = next;
    if (invalidate) ++state.epoch;
    state.owner = sequence = 0;
    for (int i = 0; i < 4; ++i) {
        wheels[i].reset();
        state.pwm[i] = state.target[i] = 0;
        my_motor[i].Motor_Brake(i + 1);
    }
    digitalWrite(STUTS, LOW);
}

bool valid(float x, float y, float z)
{
    return isfinite(x) && isfinite(y) && isfinite(z) &&
           fabsf(x) <= 1.5f && fabsf(y) <= 1.5f && fabsf(z) <= 6.f;
}

void command(float x, float y, float z)
{
    Kinematics_inverse(1000*x, 1000*y, z, state.target);
    float peak = 1500.f;  // 与原 Web 单轴上限一致，组合指令等比缩放。
    for (float v : state.target) peak = fmaxf(peak, fabsf(v));
    for (float &v : state.target) v *= 1500.f / peak;
    received = millis();
    active = true;
    digitalWrite(STUTS, HIGH);
}

void cycle()
{
    float delta[4];
    if (!Velocity_Check(delta)) return;
    Guard guard(gate);
    uint32_t now = millis();
    state.stamp = now;
    memcpy(state.wheels, Velocity, sizeof(state.wheels));
    odom_update(state.odom, delta, state.wheels);
    if (!active) return;
    if (now - received >= leaseMs) {
        // 租约超时只制动、不使 epoch 失效：短暂网络抖动时网页端的旧 epoch 不会全部 409，
        // 从而避免前端把“指令未确认”误判成急停锁定。
        ++state.leaseStops;
        brake(state.mode, false);
        return;
    }
    if (now - received >= 150) digitalWrite(STUTS, LOW);
    for (int i = 0; i < 4; ++i) {
        state.pwm[i] = wheels[i].step(state.target[i], state.wheels[i]);
        my_motor[i].Motor_Run(i + 1, state.pwm[i]);
    }
}

void task(void *)
{
    const TickType_t period = pdMS_TO_TICKS(20);
    TickType_t wake = xTaskGetTickCount();
    uint32_t last = micros();
    cycle();
    for (;;) {
        vTaskDelayUntil(&wake, period);
        uint32_t now = micros();
        {
            Guard guard(gate);
            state.intervalUs = now - last;
            if (state.intervalUs > 30000) ++state.overruns;
        }
        last = now;
        cycle();
        if (xTaskGetTickCount() - wake >= period) wake = xTaskGetTickCount();
    }
}
}

MotionState motionState()
{
    Guard guard(gate);
    return state;
}

void motionTune(const ConfigData &cfg)
{
    Guard guard(gate);
    for (int i = 0; i < 4; ++i)
        wheels[i].tune(cfg.pid_kp[i], cfg.pid_ki[i], cfg.pid_kd[i]);
}

bool motionStart(const ConfigData &cfg)
{
    motionTune(cfg);
    if (xTaskCreate(task, "drive", 4096, nullptr, 3, nullptr) != pdPASS) return false;
    Guard guard(gate);
    state.epoch = esp_random();
    brake(DriveMode::Auto);
    return true;
}

void motionStop(bool maintenance)
{
    Guard guard(gate);
    if (state.mode == DriveMode::Fault || state.mode == DriveMode::Maintenance) return;
    brake(maintenance ? DriveMode::Maintenance : DriveMode::Locked);
}

void motionEndMaintenance()
{
    Guard guard(gate);
    if (state.mode == DriveMode::Maintenance) brake(DriveMode::Locked);
}

bool motionSwitch(DriveMode next, uint32_t epoch)
{
    Guard guard(gate);
    if (epoch != state.epoch || state.owner) return false;
    if (!((state.mode == DriveMode::Locked && next == DriveMode::Manual) ||
          (state.mode == DriveMode::Manual && next == DriveMode::Auto))) return false;
    brake(next);
    return true;
}

bool motionWeb(float x, float y, float z, uint32_t epoch, uint32_t owner, uint32_t seq)
{
    Guard guard(gate);
    if (!valid(x,y,z) || epoch != state.epoch || !owner || !seq ||
        (state.mode != DriveMode::Auto && state.mode != DriveMode::Manual) ||
        (state.owner && state.owner != owner) || seq <= sequence) return false;
    // 松手使旧请求立即失效；即便松手比首条速度先到，也不允许迟到的速度启动。
    if (x == 0 && y == 0 && z == 0) {
        if (state.owner) command(0,0,0);
        state.owner = sequence = 0;
        ++state.epoch;
        return true;
    }
    if (state.mode == DriveMode::Auto) {
        brake(DriveMode::Manual, false);
    }
    sequence = seq;
    state.owner = owner;
    command(x,y,z);
    return true;
}

void motionRos(float x, float y, float z)
{
    Guard guard(gate);
    if (state.mode == DriveMode::Auto && valid(x,y,z)) command(x,y,z);
}

void motionRosLost()
{
    Guard guard(gate);
    if (state.mode == DriveMode::Auto && active) brake(DriveMode::Auto);
}

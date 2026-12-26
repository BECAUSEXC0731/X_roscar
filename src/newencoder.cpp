/*
 * Copyright 2026 徐畅
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <Arduino.h>
#include <ESP32Encoder.h>
#include "PinConfig.h"
#include "newencoder.h"

ESP32Encoder encoders[4];

// 启动时由配置覆盖，半正交计数按 2 倍频标定。
static float mm_per_tick = 0.60f;
// 一阶低通系数。
static const float VELOCITY_ALPHA = 0.5f;

void Encoder_SetMmPerTick(float mm)
{
    if (mm >= 0.001f && mm <= 20.0f) mm_per_tick = mm;
}

float Encoder_GetMmPerTick()
{
    return mm_per_tick;
}

bool Encoder_Init()
{
    ESP32Encoder::useInternalWeakPullResistors = puType::up;

    encoders[3].attachHalfQuad(ENCODER3_A, ENCODER3_B);
    encoders[1].attachHalfQuad(ENCODER1_A, ENCODER1_B);

    encoders[0].attachHalfQuad(ENCODER0_A, ENCODER0_B);
    encoders[2].attachHalfQuad(ENCODER2_A, ENCODER2_B);

    for (int i = 0; i < 4; i++) {
        if (!encoders[i].isAttached()) return false;
        encoders[i].setFilter(100);
    }
    return true;
}

void Encoder_Check()
{
    for (int i = 0; i < 4; i++) {
        (void)encoders[i].getCount();
    }
}

int64_t last_encoder[4] = {0};   // 上一次结算时的编码器值
float   Velocity[4]     = {0};   // 四个轮子的速度（mm/s，滤波后）

static bool     velocity_started = false;
static uint32_t last_sample_us   = 0;

bool Velocity_Check(float displacement[4])
{
    uint32_t now = micros();

    // 首帧只建立基准。
    if (!velocity_started) {
        for (int i = 0; i < 4; i++) {
            last_encoder[i] = encoders[i].getCount();
        }
        last_sample_us = now;
        velocity_started = true;
        return false;
    }

    // 无符号差值兼容 micros() 回绕。
    uint32_t elapsed = now - last_sample_us;
    if (!elapsed) return false;

    float dt = elapsed / 1000000.0f;   // 秒

    for (int i = 0; i < 4; i++) {
        int64_t current = encoders[i].getCount();
        displacement[i] = (current - last_encoder[i]) * mm_per_tick;
        float raw = displacement[i] / dt;
        last_encoder[i] = current;

        Velocity[i] += VELOCITY_ALPHA * (raw - Velocity[i]);
    }

    last_sample_us = now;
    return true;
}

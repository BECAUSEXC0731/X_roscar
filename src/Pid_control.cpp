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

#include "Pid_control.h"
#include <cmath>

void WheelControl::tune(float kp, float ki, float kd)
{
    pid_.Out_limit(100, -100);
    pid_.Set_Pid(kp, ki, kd);
}

void WheelControl::reset()
{
    pid_.Reset();
    output_ = 0;
}

float WheelControl::step(float target, float measured)
{
    if (!std::isfinite(target) || !std::isfinite(measured)) {
        reset();
        return 0;
    }
    pid_.Set_Target(target);
    float raw = pid_.update(measured);
    if (fabsf(target) < 150 && target * raw < 0 && fabsf(raw) < 10) raw = 0;
    // 正常零速沿本轮历史减速；保护停车直接 reset，不经过斜率限制。
    float delta = raw - output_;
    output_ += fmaxf(-12, fminf(12, delta));
    return output_;
}

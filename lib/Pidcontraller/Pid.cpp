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
#include "Pid.h"

PIDController::PIDController(float Kp, float Ki, float Kd)
{
    Kp_ = Kp;
    Ki_ = Ki;
    Kd_ = Kd;
}

void PIDController::Set_Target(float target)
{
    target_ = target;
}

// 位置式 PID，积分和差分按调用次数计算。
float PIDController::update(float current)
{
    if (target_ == 0 || !isfinite(current)) {
        Reset();
        return 0;
    }
    error_ = target_ - current;
    error_sum_ += error_;
    if (error_sum_ > intergral_up_) error_sum_ = intergral_up_;
    if (error_sum_ < -intergral_up_) error_sum_ = -intergral_up_;
    derror_ = error_ - error_last_;
    error_last_ = error_;
    float output = Kp_ * error_ + Ki_ * error_sum_ + Kd_ * derror_;
    return output > output_up ? output_up : output < output_down ? output_down : output;
}

void PIDController::Set_Pid(float Kp, float Ki, float Kd)
{
    Kp_ = Kp;
    Ki_ = Ki;
    Kd_ = Kd;
}

void PIDController::Reset()
{
    target_ = error_ = error_last_ = error_sum_ = derror_ = 0;
}

void PIDController::Out_limit(float max, float min)
{
    output_down = min;
    output_up = max;
}
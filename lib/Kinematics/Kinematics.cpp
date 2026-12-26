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

#include "Kinematics.h"
#include "Arduino.h"

static KinematicsConfig cfg_ = {KIN_DIFF, 165.0f, 0.0f, 1.0f};

// 正逆解使用同一有效旋转半径。
static float rotation_radius()
{
    float base = (cfg_.type == KIN_MECANUM)
                     ? (cfg_.track + cfg_.wheel_base) / 2.0f
                     : cfg_.track / 2.0f;
    if (base < 1.0f) base = 1.0f;   // 参数填 0 时兜底，避免除零
    return base * cfg_.omega_scale;
}

void Kinematics_SetConfig(const KinematicsConfig &cfg)
{
    cfg_ = cfg;
    if (cfg_.type != KIN_MECANUM) cfg_.type = KIN_DIFF;
    if (cfg_.track < 1.0f) cfg_.track = 165.0f;
    if (cfg_.wheel_base < 0.0f) cfg_.wheel_base = 0.0f;
    if (cfg_.omega_scale <= 0.0f) cfg_.omega_scale = 1.0f;

    if (cfg_.type == KIN_MECANUM && cfg_.wheel_base <= 0.0f)
        Serial.println("[运动学] ⚠️ 麦轮模式轴距为 0，原地旋转速度会错，请在配网页填写轴距");
}

const KinematicsConfig &Kinematics_GetConfig()
{
    return cfg_;
}

void Kinematics_inverse(float linear_x, float linear_y, float angular_z, float out[WHEEL_NUM])
{
    // 前进方向由电机接线配置决定。
    float rot = angular_z * rotation_radius();

    if (cfg_.type == KIN_MECANUM)
    {
        out[WHEEL_FL] = linear_x - linear_y - rot;
        out[WHEEL_RL] = linear_x + linear_y - rot;
        out[WHEEL_RR] = linear_x - linear_y + rot;
        out[WHEEL_FR] = linear_x + linear_y + rot;
    }
    else
    {
        out[WHEEL_FL] = linear_x - rot;
        out[WHEEL_RL] = linear_x - rot;
        out[WHEEL_RR] = linear_x + rot;
        out[WHEEL_FR] = linear_x + rot;
    }
}

void Kinematics_forward(const float wheel[WHEEL_NUM],
                        float *out_linear_x, float *out_linear_y, float *out_angular_z)
{
    float radius = rotation_radius();

    if (cfg_.type == KIN_MECANUM)
    {
        *out_linear_x = (wheel[WHEEL_FL] + wheel[WHEEL_RL] + wheel[WHEEL_RR] + wheel[WHEEL_FR]) / 4.0f;
        *out_linear_y = (-wheel[WHEEL_FL] + wheel[WHEEL_RL] - wheel[WHEEL_RR] + wheel[WHEEL_FR]) / 4.0f;
        *out_angular_z = (-wheel[WHEEL_FL] - wheel[WHEEL_RL] + wheel[WHEEL_RR] + wheel[WHEEL_FR]) / (4.0f * radius);
    }
    else
    {
        float left_avg = (wheel[WHEEL_FL] + wheel[WHEEL_RL]) / 2.0f;
        float right_avg = (wheel[WHEEL_RR] + wheel[WHEEL_FR]) / 2.0f;

        *out_linear_x = (left_avg + right_avg) / 2.0f;
        *out_linear_y = 0.0f;
        *out_angular_z = (right_avg - left_avg) / (2.0f * radius);
    }
}

float angle_normalize(float angle)
{
    while (angle > PI) angle -= 2.0f * PI;
    while (angle <= -PI) angle += 2.0f * PI;
    return angle;
}

void odom_update(odom_t &odom, const float displacement[4], const float velocity[4])
{
    float dx, dy, da;
    Kinematics_forward(displacement, &dx, &dy, &da);
    Kinematics_forward(velocity, &odom.linear_speed, &odom.lateral_speed, &odom.angular_speed);
    // 位姿使用原始轮增量和中点航向，避免滤波与网络发布延迟影响积分。
    float mid = odom.angle + da * 0.5f;
    odom.x += (dx * cosf(mid) - dy * sinf(mid)) * 0.001f;
    odom.y += (dx * sinf(mid) + dy * cosf(mid)) * 0.001f;
    odom.angle = angle_normalize(odom.angle + da);
}

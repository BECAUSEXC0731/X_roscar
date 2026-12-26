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

#ifndef Kinematics_h
#define Kinematics_h
#include "Arduino.h"

// 轮序：左前、左后、右后、右前。电机编号为下标 + 1。
#define WHEEL_FL   0
#define WHEEL_RL   1
#define WHEEL_RR   2
#define WHEEL_FR   3
#define WHEEL_NUM  4

// 底盘运动学模型
enum KinType : uint8_t
{
    KIN_DIFF    = 0,   // 四轮差速：左右两侧各两轮同速
    KIN_MECANUM = 1,   // 四轮麦克纳姆：可全向平移
};

// 运动学参数（存 NVS，可由配网页修改）
typedef struct
{
    uint8_t type;        // KinType
    float   track;       // 轮距 mm，左右轮中心距
    float   wheel_base;  // 轴距 mm，前后轮中心距（差速模型不参与计算）
    float   omega_scale; // 角速度校准系数，1.0 = 不校准
} KinematicsConfig;

// 设置 / 读取当前运动学参数（开机时从 NVS 载入一次）
void Kinematics_SetConfig(const KinematicsConfig &cfg);
const KinematicsConfig &Kinematics_GetConfig();

// 逆解：底盘速度 → 四个轮速
//   linear_x   mm/s   前进为正
//   linear_y   mm/s   左移为正（差速模型忽略）
//   angular_z  rad/s  逆时针为正
//   out[4]     轮速 mm/s，下标见 WHEEL_xxx
void Kinematics_inverse(float linear_x, float linear_y, float angular_z, float out[WHEEL_NUM]);

// 正解：四个轮速 → 底盘速度
void Kinematics_forward(const float wheel[WHEEL_NUM],
                        float *out_linear_x, float *out_linear_y, float *out_angular_z);

// 里程计结构体
typedef struct
{
    float x;              // m
    float y;              // m
    float angle;          // rad，-PI ~ PI
    float linear_speed;   // mm/s，前进方向
    float lateral_speed;  // mm/s，左移方向（差速模型恒为 0）
    float angular_speed;  // rad/s
} odom_t;

void odom_update(odom_t &odom, const float displacement[4], const float velocity[4]);

// 把角度归一化到 -PI ~ PI
float angle_normalize(float angle);

#endif

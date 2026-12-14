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

#ifndef MPU6050_h
#define MPU6050_h

#include <stdint.h>

void MPU6050_Init();

// MPU6050 是否初始化成功（失败时不应把它的航向用于里程计修正）
bool MPU6050_IsReady();

void MPU6050_check();

// 更新 MPU 数据（必须在读取任何角度/加速度之前调用）
void updateMPU();

// 最近一次 updateMPU() 的采样时刻（millis），用于 /imu 按采样时刻打戳
uint32_t MPU6050_LastSampleMs();

// 获取偏航角（Z 轴旋转角度，单位：度）
float getMPUYaw();

// 获取俯仰角（X 轴）
float getMPUPitch();

// 获取翻滚角（Y 轴）
float getMPURoll();

// ── 陀螺仪数据（单位：度/秒）──────────────────────────
float getMPUGyroX();
float getMPUGyroY();
float getMPUGyroZ();

// ── 加速度计数据（单位：g，1g = 9.81 m/s²）────────────
float getMPUAccelX();
float getMPUAccelY();
float getMPUAccelZ();

#endif

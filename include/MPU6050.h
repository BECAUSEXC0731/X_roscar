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

// 初始化是否成功。
bool MPU6050_IsReady();

struct ImuSample {
    uint32_t stamp;
    float roll, pitch, yaw;
    float gyro[3], accel[3];
};

void updateMPU();
float getMPUYaw();
bool imuFresh();
uint32_t imuMaxGapMs();
bool imuSample(ImuSample &out);
#endif

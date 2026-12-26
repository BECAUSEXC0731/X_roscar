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

/* Get all possible data from MPU6050
 * Accelerometer values are given as multiple of the gravity [1g = 9.81 m/s²]
 * Gyro values are given in deg/s
 * Angles are given in degrees
 * Note that X and Y are tilt angles and not pitch/roll.
 *
 * License: MIT
 */

#include "Wire.h"
#include <MPU6050_light.h>
#include "PinConfig.h"
#include "SelfCheck.h"
MPU6050 mpu(Wire);

// 初始化探测结果，不代表每次读取都成功。
static bool mpu_ready = false;

#include "MPU6050.h"
#include <mutex>
static std::mutex sampleLock;
static ImuSample sample{};
static uint32_t maxGapMs = 0;

void MPU6050_Init() {
  
  Wire.begin(MPU_SDA, MPU_SCL);
  
  // 探测失败后允许降级启动。
  byte status = 0xFF;
  for (uint8_t i = 1; i <= 3; i++) {
    status = mpu.begin();
    if (status == 0) break;
    delay(100);
  }

  mpu_ready = (status == 0);

  if (status != 0) {
    Serial.println("❌ MPU6050 未检测到！继续启动（姿态数据无效，OLED 也可能不亮）");
    beepBuzzer(600);
  }

  // 设置 MPU6050 的 BYPASS_EN，让主总线可访问 OLED。
  if (mpu_ready) mpu.writeData(0x37, 0x02);

  // 只在初始化成功后校准，期间保持静止。
  if (status == 0) {
    Serial.print("Calculating offsets, do not move MPU6050");
    delay(1000);
    mpu_ready = mpu.calcOffsets(true,true);
    Serial.println(mpu_ready ? "Done!" : "IMU calibration failed");
  }
}

void updateMPU()
{
    if (!mpu_ready || !mpu.update()) return;
    ImuSample next{millis(), mpu.getAngleX(), mpu.getAngleY(), mpu.getAngleZ(),
        {mpu.getGyroX(),mpu.getGyroY(),mpu.getGyroZ()},
        {mpu.getAccX(),mpu.getAccY(),mpu.getAccZ()}};
    std::lock_guard<std::mutex> guard(sampleLock);
    const uint32_t gap = next.stamp - sample.stamp;
    if (sample.stamp && gap > maxGapMs) maxGapMs = gap;
    sample = next;
}

bool imuSample(ImuSample &out)
{
    std::lock_guard<std::mutex> guard(sampleLock);
    out = sample;
    return out.stamp && millis() - out.stamp < 250;
}

uint32_t imuMaxGapMs()
{
    std::lock_guard<std::mutex> guard(sampleLock);
    return maxGapMs;
}

bool imuFresh() { ImuSample s; return imuSample(s); }
bool MPU6050_IsReady() { return mpu_ready; }
float getMPUYaw() { return mpu.getAngleZ(); }

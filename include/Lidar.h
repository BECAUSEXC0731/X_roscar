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

#ifndef LIDAR__H
#define LIDAR__H

#include <Arduino.h>

// 调整点数前核对客户端和 Agent 的 MTU，见 doc/MICROROS_MTU_REBUILD.md。
#define LIDAR_SCAN_SIZE 224

#define LIDAR_RANGE_MIN_M   0.10f
#define LIDAR_RANGE_MAX_M   8.00f

#define LIDAR_FILTER_ENABLE         1
#define LIDAR_FILTER_RADIUS_M       0.10f
#define LIDAR_FILTER_MIN_NEIGHBORS  2

// 滤波后的最低有效格数。
#define LIDAR_MIN_VALID_POINTS      10

// 初始化 UART1 并启动解析任务。
void Lidar_Init();

bool lidarFresh();
bool Lidar_getScan(float *ranges, uint32_t &timestamp, uint32_t &period);

#endif // LIDAR__H

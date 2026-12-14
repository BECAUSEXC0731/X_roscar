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

#ifndef MICROROS__H
#define MICROROS__H


void micro_ros_task(void *arg);

// 下发底盘速度指令（Web 控制页 / ROS cmd_vel 共用）
//   linear_x  m/s     前进为正
//   linear_y  m/s     左移为正（差速模型忽略）
//   angular_z rad/s   逆时针为正
void Robot_ApplyVelocity(float linear_x, float linear_y, float angular_z);
void Robot_Stop();


#endif

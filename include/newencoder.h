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

#ifndef NEWENCODER_H
#define NEWENCODER_H 

// 设置每个编码器计数对应的轮子位移（mm/tick）。
// 允许范围 0.001 ~ 20.0；超出范围忽略，保持原值。
void Encoder_SetMmPerTick(float mm);
float Encoder_GetMmPerTick();

void Encoder_Check();

// 固定 20ms 窗口测速；返回 true 表示产生了新速度（主循环据此跑 50Hz PID）
bool Velocity_Check();

void Encoder_Init();
#endif



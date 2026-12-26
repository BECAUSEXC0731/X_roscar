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

void Encoder_SetMmPerTick(float mm);
float Encoder_GetMmPerTick();

void Encoder_Check();

// 周期任务调用；同时返回本周期各轮位移（mm）。
bool Velocity_Check(float displacement[4]);

bool Encoder_Init();
#endif


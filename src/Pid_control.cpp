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

 
//df
#include "Pid.h"
#include "Motor_control.h"
#include "newencoder.h"
#include "Arduino.h"
#include "Pid_control.h"
#include "ConfigManager.h"

// PID 默认值现已由 ConfigManager 统一管理（可网页修改、存 NVS）：
//   电机1 FL: Kp=0.28  Ki=0.10  Kd=0.01
//   电机2 RL: Kp=0.254 Ki=0.08  Kd=0.05
//   电机3 RR: Kp=0.255 Ki=0.08  Kd=0.01
//   电机4 FR: Kp=0.255 Ki=0.09  Kd=0.01


#define LIMIT 100

PIDController pid_controller[4];
extern My_motor my_motor[4];
extern float Velocity[4];

// 从配置读取 PID 参数并应用到四个控制器（网页修改后可热更新，无需重启）
void Pid_ApplyParams()
{
    ConfigData cfg = configManager.getConfig();
    for (int i = 0; i < 4; i++) {
        pid_controller[i].Set_Pid(cfg.pid_kp[i], cfg.pid_ki[i], cfg.pid_kd[i]);
    }
}

// 初始化PID三个参数-------------------------------------------------------------
void Pid_controller_init()
{
    Pid_ApplyParams();

    pid_controller[0].Out_limit(LIMIT, -LIMIT);
    pid_controller[1].Out_limit(LIMIT, -LIMIT);
    pid_controller[2].Out_limit(LIMIT, -LIMIT);
    pid_controller[3].Out_limit(LIMIT, -LIMIT);
}

// PID测试，一次控制所有电机运动-----------------------------------------------------
void Pid_controller_run(float TARGET)
{
    pid_controller[0].Set_Target(TARGET);
    pid_controller[1].Set_Target(TARGET);
    pid_controller[2].Set_Target(TARGET);
    pid_controller[3].Set_Target(TARGET);
   
   
    my_motor[0].Motor_Run(1, pid_controller[0].update(Velocity[0]));
    my_motor[1].Motor_Run(2, pid_controller[1].update(Velocity[1]));
    my_motor[2].Motor_Run(3, pid_controller[2].update(Velocity[2]));
    my_motor[3].Motor_Run(4, pid_controller[3].update(Velocity[3]));
}

// ── 每周期最大输出变化量（缓动限幅，防止抽搐）────────
#define SLEW_RATE  12.0f

// ── 低速防反转死区 ───────────────────────────────────
// 低速时编码器量化仍然存在，P 输出会来回反号。目标速度较低时，
// 反向输出幅度很小时视为测量噪声，直接归零（刹车），不主动反转。
#define LOW_SPEED_TARGET   150.0f   // mm/s，低于此目标启用防反转
#define REVERSE_DEADBAND    10.0f   // PWM（0~100）

//--------------------------------------------------PID运行------------------
void PID_run::Pid_run_()
{
    float raw = pid_controller[ID_].update(Velocity[ID_]);

    // 低速防反转：输出与目标方向相反且幅度很小 → 清零
    if (fabs(TARGET_) < LOW_SPEED_TARGET) {
        if (TARGET_ > 0.0f && raw < 0.0f && raw > -REVERSE_DEADBAND) raw = 0.0f;
        if (TARGET_ < 0.0f && raw > 0.0f && raw <  REVERSE_DEADBAND) raw = 0.0f;
    }

    // 缓动限幅：本次输出不能比上次突变超过 SLEW_RATE
    float delta = raw - lastOutput_;
    if (delta >  SLEW_RATE) delta =  SLEW_RATE;
    if (delta < -SLEW_RATE) delta = -SLEW_RATE;
    float smoothed = lastOutput_ + delta;
    lastOutput_ = smoothed;

    my_motor[ID_].Motor_Run((ID_ + 1), smoothed);
}

void PID_run::Pid_setgoal(int ID, float TARGET)//给PID控制器设置目标值
{
    ID_ = ID - 1;
    TARGET_ = TARGET;
    pid_controller[ID_].Set_Target(TARGET_);
}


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

#ifndef CONFIG_MANAGER_H
#define CONFIG_MANAGER_H

#include <Arduino.h>
#include <WebServer.h>

// 配网数据结构：存到 NVS 闪存，掉电不丢
struct ConfigData {
    char ssid[33];       // 手机热点名称
    char password[64];   // 热点密码
    char agent_ip[64];   // 运行 micro_ros_agent 的电脑 IP 或 mDNS 主机名（如 laptop.local）
    uint16_t agent_port; // micro-ROS Agent UDP 端口：8888 / 8889
    char robot_ns[16];   // 机器人 ROS 命名空间：diff / mecanum，空=根命名空间
    // 运动学参数（单位与 KinematicsConfig 一致）
    uint8_t kin_type;      // 0=四轮差速 1=麦克纳姆
    float   track;         // 轮距 mm，左右轮中心距
    float   wheel_base;    // 轴距 mm，前后轮中心距
    float   omega_scale;   // 角速度校准系数，1.0 = 不校准
    // 编码器标定
    float   mm_per_tick;   // 每个编码器计数对应的轮子位移 mm/tick
    // PID 参数（下标 0~3 对应电机 / 轮子 FL、RL、RR、FR）
    float   pid_kp[4];
    float   pid_ki[4];
    float   pid_kd[4];
};

// 常用配置预设：存 NVS，最多保留 kPresetSlots 条，最近使用的排在最前。
static constexpr uint8_t kPresetSlots = 6;
struct ConfigPreset {
    char name[56];
    ConfigData config;   // 含密码，仅在设备端保存，API 不回传
};
struct PidPreset {
    char name[56];
    float kp[4];
    float ki[4];
    float kd[4];
};

class ConfigManager {
public:
    ConfigManager();

    void begin();           // 初始化 NVS，读取已有配置
    bool isConfigured();    // 是否有有效配置
    ConfigData getConfig(); // 获取配置

    void startAP();         // 开启 AP 热点 + Web 配置页面
    void startWeb();        // 正常运行时在 STA 模式下启动 Web 控制台
    void handleClient();    // 处理 Web 请求（放 loop 里）
    bool isConfigMode() const { return configMode_; }
    void clearConfig();     // 清除 NVS 中的配置
    void setDefaults(const char *ssid, const char *pass, const char *ip); // NVS 为空时设置默认值

private:
    ConfigData config_;
    WebServer *server_;
    bool configMode_;

    void registerRoutes();
    void handleRoot();      // Web: 控制页（配网模式下直接显示配置页）
    void handleConfigPage();
    void handleMode();
    void handleSave();      // Web: 保存配置
    void handleApiCmd();    // Web: 下发底盘速度指令
    void handleApiStop();
    void handleApiStatus(); // Web: 实时状态 JSON
    void handleApiPid();    // Web: 保存并应用 PID 参数
    void handleApiPresets(); // Web: 列出 / 删除常用预设
    void handleNotFound();  // Web: 404
    bool saveToNVS(const ConfigData &candidate);       // 写 NVS，返回是否成功
    bool loadFromNVS();
    void loadKinematicsDefaults(); // 运动学参数默认值（老固件升级时 NVS 里没有这些 key）

    // 常用预设（独立 NVS 命名空间 presets，不影响现有双槽配置）
    void ensurePresetsLoaded();
    void loadPresets();
    bool saveConfigPresets();
    bool savePidPresets();
    void rememberConfigPreset(const ConfigData &cfg);
    void rememberPidPreset(const ConfigData &cfg);

    ConfigPreset configPresets_[kPresetSlots];
    PidPreset pidPresets_[kPresetSlots];
    uint8_t configPresetCount_;
    uint8_t pidPresetCount_;
    bool presetsLoaded_;
};

extern ConfigManager configManager;

#endif

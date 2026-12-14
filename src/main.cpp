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

#include <Arduino.h>

#include "Distance_check.h" //测量距离

#include "MPU6050.h" //测量姿态

#include "Motor_control.h" //电机初始化

#include "Pid_control.h" //使用PID

#include "Kinematics.h" //运动学正逆解

#include "newencoder.h" //编码器测速

#include "Microros.h" //发布ros话题

#include "ConfigManager.h" //配网管理

#include "OledDisplay.h" // OLED 屏幕

#include "PinConfig.h" // 引脚集中配置

#include "SelfCheck.h" // 上电自检

#include "Lidar.h" //雷达驱动 (UART1)

#include "WiFi.h"

#include <ArduinoOTA.h>    // WiFi OTA 无线升级
#include <ESPmDNS.h>       // mDNS：x_roscar.local 访问网页 / OTA

#include <Wire.h>          // 配网模式下直接点亮 OLED 需要

My_motor my_motor[4];                   // 电机实例化
PID_run run[4];                         // 使用PID控制电机
extern float Velocity[4];               // 拿到测量后的速度
extern PIDController pid_controller[4]; // PID控制器实例化

// 记录最后收到 cmd_vel 的时间戳
volatile unsigned long lastCmdReceivedMs = 0;

// ════════════════════════════════════════════════════════════
//  默认 WiFi 配置（仅当 NVS 为空时生效）
// ════════════════════════════════════════════════════════════
static const char DEFAULT_SSID[] = "doomsday";
static const char DEFAULT_PASS[] = "123123123";
static const char DEFAULT_AGENT_IP[] = "10.136.202.51";

// 正常启动等待 WiFi 的最长时间；超时自动进入配网模式（绝不无限死等）
static const uint32_t WIFI_CONNECT_TIMEOUT_MS = 20000;

// ════════════════════════════════════════════════════════════
//  OTA 无线升级（UDP 3232）
//  密码必须与 platformio.ini 中 [env:xc_ota] 的 upload_flags --auth= 一致
// ════════════════════════════════════════════════════════════
static const char OTA_HOSTNAME[] = "x_roscar";       // 局域网名：x_roscar.local
static const char OTA_PASSWORD[] = "xroscar_ota";

// ── 配网键 ──────────────────────────────────────────────────
// 按下/松开对应的电平（极性在 PinConfig.h 里用 CFG_BUTTON_ACTIVE_LOW 切换）
#if CFG_BUTTON_ACTIVE_LOW
  #define CFG_BTN_PRESSED  LOW
#else
  #define CFG_BTN_PRESSED  HIGH
#endif

// 连续按住多久才算一次有效按键（防抖）
static const uint32_t CFG_BUTTON_HOLD_MS = 300;

static void cfgButtonInit()
{
#if CFG_BUTTON_ACTIVE_LOW
    pinMode(CFG_BUTTON, INPUT_PULLUP);
#else
    pinMode(CFG_BUTTON, INPUT_PULLDOWN);
#endif
}

// 当前是否正被按住（连续 holdMs 都是"按下"电平）
static bool isCfgButtonHeld(uint32_t holdMs)
{
    uint32_t start = millis();
    while (millis() - start < holdMs) {
        if (digitalRead(CFG_BUTTON) != CFG_BTN_PRESSED) return false;
        delay(1);
    }
    return true;
}

// ── 电源指示灯 ──────────────────────────────────────────────
// 上电后先保持熄灭，自检通过（初始化成功）后再点亮
static void powerLedInit()
{
    pinMode(POWER_LED, OUTPUT);
    digitalWrite(POWER_LED, !POWER_LED_ON);   // 先熄灭
}

static void powerLedOn()
{
    digitalWrite(POWER_LED, POWER_LED_ON);
}

// ── 进配网前刹住四个轮子 ────────────────────────────────────
// enterConfigMode() 不会返回，loop()/PID 停了但 PWM 会保持最后一个值，车会一直跑
static void stopAllMotors()
{
    for (int id = 1; id <= 4; id++) my_motor[0].Motor_Brake(id);
}

// ── OTA 前/失败后停车：先把 PID 目标清零，再刹车 ─────────────
// 只刹车不够：PID 目标还停在上次的 /cmd_vel 上，主循环一恢复就会重新加速
static void otaStopAllMotion()
{
    for (int i = 0; i < 4; i++) run[i].Pid_setgoal(i + 1, 0);
    stopAllMotors();
}

// ── OTA 初始化（必须 WiFi 连上之后、电机初始化之后调用）──────
static void otaInit()
{
    ArduinoOTA.setHostname(OTA_HOSTNAME);
    ArduinoOTA.setPassword(OTA_PASSWORD);
    // mDNS 已在 setup() 中统一启动，避免 ArduinoOTA 再次调用 MDNS.begin
    ArduinoOTA.setMdnsEnabled(false);

    ArduinoOTA.onStart([]() {
        otaStopAllMotion();
        Serial.println("\n[OTA] 开始接收固件，四轮已刹车（此时车不会再响应 /cmd_vel）");
    });

    ArduinoOTA.onProgress([](unsigned int done, unsigned int total) {
        // Serial.printf("[OTA] %3u%%\r", total ? (unsigned)(done * 100u / total) : 0u);
    });

    ArduinoOTA.onEnd([]() {
        Serial.println("\n[OTA] 写入完成，即将自动重启");
    });

    ArduinoOTA.onError([](ota_error_t err) {
        otaStopAllMotion();
        // Serial.printf("\n[OTA] 升级失败 code=%u，已刹车，继续运行旧固件\n", (unsigned)err);
        if (err == OTA_AUTH_ERROR)
            Serial.println("[OTA] → 密码错误：核对 platformio.ini 的 --auth 与 OTA_PASSWORD");
        else if (err == OTA_BEGIN_ERROR || err == OTA_CONNECT_ERROR)
            Serial.println("[OTA] → 连接失败：核对小车 IP、电脑与小车是否同一 WiFi/网段");
        else if (err == OTA_RECEIVE_ERROR)
            Serial.println("[OTA] → 传输中断：信号弱或固件过大");
        else if (err == OTA_END_ERROR)
            Serial.println("[OTA] → 校验失败：重新上传一次");
    });

    ArduinoOTA.begin();
    // Serial.printf("[OTA] 已就绪：%s.local:3232（IP %s）\n",
                  // OTA_HOSTNAME, WiFi.localIP().toString().c_str());
}

// ── 独立点亮 OLED ───────────────────────────────────────────
static void oledBeginViaBypass()
{
    Wire.begin(MPU_SDA, MPU_SCL);
    Wire.beginTransmission(0x68);   // MPU6050
    Wire.write(0x37);               // INT_PIN_CFG
    Wire.write(0x02);               // BYPASS_EN
    Wire.endTransmission();
    delay(10);

    oledDisplay.begin();            // 失败自己会打印日志，不影响后续
}

// ── 进入配网模式（永不返回）────────────────────────────────
static void enterConfigMode(const char *reason)
{
    // Serial.printf("\n[配网] 进入配网模式（原因：%s）\n", reason);

    // 蜂鸣器 3 短鸣 + OLED 提示，没有串口也能确认状态
    for (int i = 0; i < 3; i++) {
        beepBuzzer(100);
        delay(150);
    }
    oledBeginViaBypass();
    oledDisplay.showInitMessage("== CONFIG MODE ==\nAP: CAR_CONFIG\n192.168.4.1");

    // 保留上次的配置作为网页默认值：不用重打一遍，
    // 也能一眼看出"刚才连不上的到底是哪个 SSID、密码长度对不对"
    configManager.startAP();

    while (true) {
        configManager.handleClient();
        delay(2);   // 让出 CPU，避免独占 core1 饿死 idle 任务 / 影响 USB-CDC
    }
}

static void checkCfgButton()
{
    static bool seenIdle = false;    // 先见到过"松开"状态，才认可后面的按下

    if (digitalRead(CFG_BUTTON) != CFG_BTN_PRESSED) {
        seenIdle = true;
        return;
    }
    if (!seenIdle) return;           // 一直是"按下"电平 → 判定为接线/极性不对，不动作
    if (!isCfgButtonHeld(CFG_BUTTON_HOLD_MS)) return;

    seenIdle = false;
    stopAllMotors();
    enterConfigMode("按下配网键");
}

void setup()
{
    Serial.begin(115200);  // 原生 USB-CDC → 插板子的 USB 口（稳定不掉线）
    delay(500);

    // 电源指示灯：初始化完成前保持熄灭（避免启动过程中误亮）
    powerLedInit();

    // 配网键：打印当前电平，用来核对极性（按下时应为 CFG_BTN_PRESSED）
    cfgButtonInit();
    delay(50);
    // Serial.printf("配网键 GPIO%d 当前电平=%d，按下时应为 %d\n",
                  // CFG_BUTTON, digitalRead(CFG_BUTTON), (int)CFG_BTN_PRESSED);

    //初始化配置管理器（NVS 读写，必须在 configManager 其他调用之前）
    configManager.begin();

    // NVS 为空时用编译时的默认配置
    configManager.setDefaults(DEFAULT_SSID, DEFAULT_PASS, DEFAULT_AGENT_IP);

    //已有配置就正常启动
    ConfigData cfg = configManager.getConfig();
    // Serial.printf("使用配置: SSID=%s, 密码长度=%u, Agent IP=%s\n",
                  // cfg.ssid, (unsigned)strlen(cfg.password), cfg.agent_ip);

    // ── 把 NVS 里的运动学参数交给运动学模块（差速 / 麦克纳姆）──
    KinematicsConfig kin_cfg;
    kin_cfg.type        = cfg.kin_type;
    kin_cfg.track       = cfg.track;
    kin_cfg.wheel_base  = cfg.wheel_base;
    kin_cfg.omega_scale = cfg.omega_scale;
    Kinematics_SetConfig(kin_cfg);

    // ── 连接 WiFi：带超时，连不上就自动进配网，绝不无限死等 ──
    WiFi.mode(WIFI_STA);
    WiFi.begin(cfg.ssid, cfg.password);
    // Serial.printf("正在连接热点 %s ", cfg.ssid);

    uint32_t wifiStart = millis();
    while (WiFi.status() != WL_CONNECTED)
    {
        if (millis() - wifiStart > WIFI_CONNECT_TIMEOUT_MS) {
            // Serial.printf("\n❌ 热点 %s 连接超时(%us)\n",
                          // cfg.ssid, (unsigned)(WIFI_CONNECT_TIMEOUT_MS / 1000));
            enterConfigMode("WiFi 连接超时");
        }
        delay(500);
        Serial.print("."); // wifi初始化
    }
    // Serial.printf("\nWiFi connected! ESP32 IP: %s\n", WiFi.localIP().toString().c_str());

    // ── 启动 mDNS：固定域名 x_roscar.local，无需再查 IP ──────
    bool mdnsOk = MDNS.begin(OTA_HOSTNAME);
    if (mdnsOk) {
        MDNS.setInstanceName("X_ROSCAR");
        MDNS.addService("http", "tcp", 80);       // Web 控制台
        MDNS.enableArduino(3232, true);           // OTA 服务（与 ArduinoOTA 端口一致）
        Serial.printf("🔗 mDNS: http://%s.local/\n", OTA_HOSTNAME);
    } else {
        Serial.println("⚠️ mDNS 启动失败，请使用 IP 访问");
    }

    // ── 启动 Web 控制台（http://x_roscar.local/ 或小车 IP）──
    configManager.startWeb();
    if (mdnsOk) {
        Serial.printf("🌐 Web 控制台: http://%s.local/\n", OTA_HOSTNAME);
    } else {
        Serial.printf("🌐 Web 控制台: http://%s/\n", WiFi.localIP().toString().c_str());
    }

    // ── micro-ROS 任务：等 WiFi / mDNS 就绪后再启动 ─────────
    xTaskCreate(micro_ros_task, "uros_task", 32768, NULL, 1, NULL);

    // ── MPU6050 初始化（同时初始化 I2C 总线 & 启用 Bypass 模式）─
    MPU6050_Init(); // 初始化MPU6050

    // ── OLED 初始化（通过 MPU XDA/XCL 旁路）────────────────
    oledDisplay.begin();
    oledDisplay.showInitMessage("Initializing...");
    delay(500);
    oledDisplay.setIP(WiFi.localIP().toString().c_str());

    // Distance_chect_Init();//初始化测距模块

    Encoder_SetMmPerTick(cfg.mm_per_tick); // 编码器脉冲当量（网页可调）
    Encoder_Init();                        // 编码器初始化

    my_motor[0].Motor_Setup(); // 初始化电机引脚和PWM

    Pid_controller_init(); // PID控制器初始化

    Lidar_Init();          // 雷达初始化 (UART1, 150000 波特)

    // ── 上电自检 ──────────────────────────────────────────
    bool selfCheckPass = runSelfCheck();

    if (selfCheckPass) {
        Serial.println("初始化成功");
        // 自检通过 → 蜂鸣器短鸣一声（200ms）
        oledDisplay.showInitMessage("SelfCheck OK");
        beepBuzzer(200);
        // 自检通过 → 点亮电源指示灯（GPIO45 置低）
        powerLedOn();
    } else {
        Serial.println("初始化异常！");
        oledDisplay.showInitMessage("SelfCheck FAIL");
        // 自检失败 → 蜂鸣器长鸣 1 秒报警
        beepBuzzer(1000);
    }

    // 初始化 STATUS 指示灯
    pinMode(STUTS, OUTPUT);
    digitalWrite(STUTS, LOW);

    // ── OTA 无线升级：放在各外设初始化之后，保证升级时能正确刹车 ──
    otaInit();
}

void loop()
{
    // ── OTA：必须高频调用，升级期间会在此处阻塞，PID 停摆（已刹车）──
    ArduinoOTA.handle();

    // ── 配网键：运行中按下就进配网（刹车后不返回）──────────
    checkCfgButton();

    // ── Web 控制台：处理 HTTP 请求（控制 / 状态 / PID 配置）──
    configManager.handleClient();

    // ── 指令看门狗：Web/ROS 超过 500ms 没有新指令就停车 ──
    //    （micro-ROS 定时器里的看门狗在未连上 Agent 时不运行，这里兜底）
    if (lastCmdReceivedMs != 0 && millis() - lastCmdReceivedMs > 500) {
        for (int i = 0; i < 4; i++) run[i].Pid_setgoal(i + 1, 0);
    }

    // ── STATUS 指示灯：收到 cmd_vel 后亮 150ms 后熄灭 ────
    if (millis() - lastCmdReceivedMs > 150) {
        digitalWrite(STUTS, LOW);
    }

    // ── 更新 MPU 姿态数据（每次 loop 都需要调用）───────────
    updateMPU();
    //MPU6050_check();

    // ── 测速 + 四轮 PID 闭环：固定 20ms 周期（50Hz）──────
    // Velocity_Check() 内部用固定窗口结算速度，只有产生了新速度才跑 PID，
    // 避免 PID 频率跟随 loop 抖动，也避免对量化跳变的测量值做高频响应。
    if (Velocity_Check()) {
        run[0].Pid_run_();
        run[1].Pid_run_();
        run[2].Pid_run_();
        run[3].Pid_run_();
    }

    // ── OLED 刷新（4 路轮速 + 航向角）──────────────────────
    oledDisplay.updateDisplay(Velocity, getMPUYaw());
}

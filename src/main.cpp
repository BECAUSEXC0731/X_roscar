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

#include "MPU6050.h"
#include "Motor_control.h"
#include "Motion.h"
#include "newencoder.h"
#include "Microros.h"
#include "ConfigManager.h"
#include "OledDisplay.h"
#include "PinConfig.h"
#include "SelfCheck.h"
#include "Lidar.h"
#include "WiFi.h"

#include <ArduinoOTA.h>
#include <ESPmDNS.h>

#include <Wire.h>

My_motor my_motor[4];
// NVS 未保存 SSID 时使用的默认配置。
static const char DEFAULT_SSID[] = "doomsday";
static const char DEFAULT_PASS[] = "123123123";
static const char DEFAULT_AGENT_IP[] = "10.136.202.51";

static const uint32_t WIFI_CONNECT_TIMEOUT_MS = 20000;

// OTA 密码需与 xc_ota 的 --auth 一致。
static const char OTA_HOSTNAME[] = "xroscar";
static const char OTA_PASSWORD[] = "xroscar_ota";

// 按键极性由 PinConfig.h 配置。
#if CFG_BUTTON_ACTIVE_LOW
  #define CFG_BTN_PRESSED  LOW
#else
  #define CFG_BTN_PRESSED  HIGH
#endif

static const uint32_t CFG_BUTTON_HOLD_MS = 300;

static void cfgButtonInit()
{
#if CFG_BUTTON_ACTIVE_LOW
    pinMode(CFG_BUTTON, INPUT_PULLUP);
#else
    pinMode(CFG_BUTTON, INPUT_PULLDOWN);
#endif
}

static void powerLedInit()
{
    pinMode(POWER_LED, OUTPUT);
    digitalWrite(POWER_LED, !POWER_LED_ON);   // 先熄灭
}

static void powerLedOn()
{
    digitalWrite(POWER_LED, POWER_LED_ON);
}

static void otaInit()
{
    ArduinoOTA.setHostname(OTA_HOSTNAME);
    ArduinoOTA.setPassword(OTA_PASSWORD);
    // mDNS 由 setup() 统一启动。
    ArduinoOTA.setMdnsEnabled(false);

    ArduinoOTA.onStart([]() {
        motionStop(true);
        Serial.println("\n[OTA] 开始接收固件，四轮已刹车（此时车不会再响应 /cmd_vel）");
    });

    ArduinoOTA.onEnd([]() {
        Serial.println("\n[OTA] 写入完成，即将自动重启");
    });

    ArduinoOTA.onError([](ota_error_t err) {
        motionStop();
        motionEndMaintenance();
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
}

// 启动超时进入配网时，常规 IMU 初始化尚未执行。
static void oledBeginViaBypass()
{
    Wire.begin(MPU_SDA, MPU_SCL);
    Wire.beginTransmission(0x68);   // MPU6050
    Wire.write(0x37);               // INT_PIN_CFG
    Wire.write(0x02);               // BYPASS_EN
    Wire.endTransmission();
    delay(10);

    oledDisplay.begin();
}

static TaskHandle_t sensorHandle = nullptr;
static const char CONFIG_SCREEN[] = "== CONFIG MODE ==\nAP: CAR_CONFIG\n192.168.4.1";

static void sensorCycle()
{
    updateMPU();
    const auto snapshot = motionState();
    oledDisplay.updateDisplay(snapshot.wheels, getMPUYaw());
}

// 初始化后只由此任务访问共享 I2C；Web/OTA 不参与采样时序。
static void sensorTask(void *)
{
    const TickType_t period = pdMS_TO_TICKS(10);
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        if (ulTaskNotifyTake(pdTRUE, 0)) {
            oledDisplay.showInitMessage(CONFIG_SCREEN);
            vTaskDelete(nullptr);  // 配网完成后整机重启
        }
        sensorCycle();
        if (xTaskGetTickCount() - wake >= period) wake = xTaskGetTickCount();
        vTaskDelayUntil(&wake, period);
    }
}

// 配网模式只处理 HTTP，保存成功后重启。
static void enterConfigMode(const char *reason)
{

    motionStop(true);
    Serial.println(reason);
    for (int i = 0; i < 3; i++) {
        beepBuzzer(100);
        delay(150);
    }
    if (sensorHandle) {
        xTaskNotifyGive(sensorHandle);
    } else {
        oledBeginViaBypass();
        oledDisplay.showInitMessage(CONFIG_SCREEN);
    }

    configManager.startAP();

    while (true) {
        configManager.handleClient();
        delay(2);  // 让出 CPU
    }
}

static void checkCfgButton()
{
    static bool seenIdle = false;  // 先松开再按下才有效

    static uint32_t pressedAt = 0;
    static bool pressing = false;
    if (digitalRead(CFG_BUTTON) != CFG_BTN_PRESSED) {
        seenIdle = true;
        pressing = false;
        return;
    }
    if (!seenIdle) return;
    if (!pressing) { pressedAt = millis(); pressing = true; }
    if (millis() - pressedAt < CFG_BUTTON_HOLD_MS) return;

    seenIdle = false;
    enterConfigMode("按下配网键");
}

void setup()
{
    const bool motorOk = my_motor[0].Motor_Setup();
    pinMode(STUTS, OUTPUT);
    digitalWrite(STUTS, LOW);
    Serial.begin(115200);
    delay(500);

    powerLedInit();

    cfgButtonInit();
    delay(50);

    configManager.begin();

    configManager.setDefaults(DEFAULT_SSID, DEFAULT_PASS, DEFAULT_AGENT_IP);

    static ConfigData cfg = configManager.getConfig();

    KinematicsConfig kin_cfg;
    kin_cfg.type        = cfg.kin_type;
    kin_cfg.track       = cfg.track;
    kin_cfg.wheel_base  = cfg.wheel_base;
    kin_cfg.omega_scale = cfg.omega_scale;
    Kinematics_SetConfig(kin_cfg);

    // 连接超时转入 AP 配网。
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(cfg.ssid, cfg.password);

    uint32_t wifiStart = millis();
    while (WiFi.status() != WL_CONNECTED)
    {
        if (millis() - wifiStart > WIFI_CONNECT_TIMEOUT_MS) {
            enterConfigMode("WiFi 连接超时");
        }
        delay(500);
        Serial.print(".");
    }

    // 关闭 WiFi 省电：省电模式的收发延迟会间歇性拖慢 Web 轮询，导致控制台“断线-重连”。
    WiFi.setSleep(false);

    bool mdnsOk = MDNS.begin(OTA_HOSTNAME);
    if (mdnsOk) {
        MDNS.setInstanceName("X_ROSCAR");
        MDNS.addService("http", "tcp", 80);
        MDNS.enableArduino(3232, true);
        Serial.printf("🔗 mDNS: http://%s.local/\n", OTA_HOSTNAME);
    } else {
        Serial.println("⚠️ mDNS 启动失败，请使用 IP 访问");
    }

    configManager.startWeb();
    if (mdnsOk) {
        Serial.printf("🌐 Web 控制台: http://%s.local/\n", OTA_HOSTNAME);
    } else {
        Serial.printf("🌐 Web 控制台: http://%s/\n", WiFi.localIP().toString().c_str());
    }

    MPU6050_Init();

    oledDisplay.begin();
    oledDisplay.showInitMessage("Initializing...");
    delay(500);
    oledDisplay.setIP(WiFi.localIP().toString().c_str());

    Encoder_SetMmPerTick(cfg.mm_per_tick);
    const bool encoderOk = Encoder_Init();
    Lidar_Init();
    const bool driveReady = motorOk && encoderOk && motionStart(cfg);
    bool selfCheckPass = runSelfCheck(driveReady);
    if (xTaskCreate(micro_ros_task, "uros_task", 32768, &cfg, 1, nullptr) != pdPASS)
        Serial.println("[ROS] 任务创建失败");

    if (selfCheckPass) {
        Serial.println("初始化成功");
        oledDisplay.showInitMessage(MPU6050_IsReady() ? "Drive ready" : "Drive ready / IMU offline");
        beepBuzzer(200);
        powerLedOn();
    } else {
        Serial.println("初始化异常！");
        oledDisplay.showInitMessage("SelfCheck FAIL");
        beepBuzzer(1000);
    }

    // 电机初始化后再注册 OTA 刹车回调。
    otaInit();

    Wire.setTimeOut(10);
    if (xTaskCreate(sensorTask, "sensors", 4096, nullptr, 2, &sensorHandle) != pdPASS) {
        sensorHandle = nullptr;
        Serial.println("[I2C] 任务创建失败，回退到主循环采样");
    }
}

void loop()
{
    ArduinoOTA.handle();

    checkCfgButton();

    configManager.handleClient();

    if (!sensorHandle) sensorCycle();
    delay(1);
}

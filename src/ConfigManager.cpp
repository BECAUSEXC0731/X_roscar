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

#include "ConfigManager.h"
#include "Microros.h"
#include "Motion.h"
#include "MPU6050.h"
#include "Lidar.h"
#include <nvs_flash.h>
#include <nvs.h>
#include <errno.h>
#include <math.h>

ConfigManager configManager;

ConfigManager::ConfigManager()
    : server_(nullptr), configMode_(false),
      configPresetCount_(0), pidPresetCount_(0), presetsLoaded_(false)
{
    memset(&config_, 0, sizeof(config_));
    memset(configPresets_, 0, sizeof(configPresets_));
    memset(pidPresets_, 0, sizeof(pidPresets_));
    loadKinematicsDefaults();
}

void ConfigManager::loadKinematicsDefaults()
{
    config_.agent_port  = 8888;
    config_.robot_ns[0] = '\0';

    config_.kin_type    = 0;        // 四轮差速
    config_.track       = 165.0f;   // 轮距 mm
    config_.wheel_base  = 0.0f;     // 轴距 mm（差速不用）
    config_.omega_scale = 1.0f;     // 不校准
    config_.mm_per_tick = 0.28f;    // 每计数 0.28 mm（原标定值）

    // PID 默认值（电机 1~4 / 轮子 FL、RL、RR、FR）
    static const float kp[4] = { 0.28f, 0.254f, 0.255f, 0.255f };
    static const float ki[4] = { 0.10f, 0.08f,  0.08f,  0.09f  };
    static const float kd[4] = { 0.01f, 0.05f,  0.01f,  0.01f  };
    for (int i = 0; i < 4; i++) {
        config_.pid_kp[i] = kp[i];
        config_.pid_ki[i] = ki[i];
        config_.pid_kd[i] = kd[i];
    }
}

void ConfigManager::begin()
{
    if (nvs_flash_init() != ESP_OK) {
        Serial.println("[NVS] 初始化失败，保留分区");
        presetsLoaded_ = true;
        return;
    }
    loadFromNVS();
    loadPresets();
    // 老固件升级后预设为空：把当前有效配置作为第一条，避免设置页下拉是空的。
    if (isConfigured()) {
        if (configPresetCount_ == 0) rememberConfigPreset(config_);
        if (pidPresetCount_ == 0) rememberPidPreset(config_);
    }
}

bool ConfigManager::isConfigured()
{
    return strlen(config_.ssid) > 0 && strlen(config_.agent_ip) > 0;
}

ConfigData ConfigManager::getConfig()
{
    return config_;
}

// AP 和 STA 共用路由。
void ConfigManager::registerRoutes()
{
    server_->on("/", std::bind(&ConfigManager::handleRoot, this));
    server_->on("/config", HTTP_GET, std::bind(&ConfigManager::handleRoot, this));
    server_->on("/api/config", HTTP_GET, std::bind(&ConfigManager::handleConfigPage, this));
    server_->on("/api/mode", HTTP_POST, std::bind(&ConfigManager::handleMode, this));
    server_->on("/save", HTTP_POST, std::bind(&ConfigManager::handleSave, this));
    server_->on("/api/cmd", HTTP_POST, std::bind(&ConfigManager::handleApiCmd, this));
    server_->on("/api/stop", HTTP_POST, std::bind(&ConfigManager::handleApiStop, this));
    server_->on("/api/status", HTTP_GET, std::bind(&ConfigManager::handleApiStatus, this));
    server_->on("/api/pid", HTTP_POST, std::bind(&ConfigManager::handleApiPid, this));
    server_->on("/api/presets", HTTP_GET, std::bind(&ConfigManager::handleApiPresets, this));
    server_->on("/api/presets", HTTP_POST, std::bind(&ConfigManager::handleApiPresets, this));
    server_->onNotFound(std::bind(&ConfigManager::handleNotFound, this));
}

void ConfigManager::startWeb()
{
    configMode_ = false;
    if (server_) {
        server_->stop();
        delete server_;
        server_ = nullptr;
    }
    server_ = new WebServer(80);
    registerRoutes();
    server_->begin();
}

void ConfigManager::startAP()
{
    configMode_ = true;

    if (server_) {
        server_->stop();
        delete server_;
        server_ = nullptr;
    }

    WiFi.mode(WIFI_AP);
    delay(100);

    bool ok = WiFi.softAP("CAR_CONFIG");
    if (!ok) {
        // 切换模式失败后重新启动 AP。
        Serial.println("⚠️ softAP 启动失败，重试...");
        WiFi.softAPdisconnect(true);
        delay(200);
        WiFi.mode(WIFI_AP);
        delay(100);
        ok = WiFi.softAP("CAR_CONFIG");
    }

    IPAddress apIP = WiFi.softAPIP();
    Serial.println("\n========================================");
    Serial.println("手机连接热点: CAR_CONFIG（无密码）");
    Serial.printf("  打开浏览器访问: http://%s/\n", apIP.toString().c_str());
    Serial.println("========================================\n");

    server_ = new WebServer(80);
    registerRoutes();
    server_->begin();
}

void ConfigManager::handleClient()
{
    if (server_) server_->handleClient();
}

namespace {
void reply(WebServer *server, int code = 200, const char *error = "")
{
    server->send(code, "application/json", code == 200 ? String("{\"ok\":true}") :
        String("{\"ok\":false,\"error\":\"") + error + "\"}");
}

String quoted(const char *s)
{
    String result = "\"";
    for (; *s; ++s) {
        if (*s == '"' || *s == '\\') result += '\\';
        if ((uint8_t)*s >= 32) result += *s;
    }
    return result + "\"";
}

bool number(const String &s, float &value)
{
    char *end;
    errno = 0;
    value = strtof(s.c_str(), &end);
    return end != s.c_str() && !*end && !errno && isfinite(value);
}

bool integer(const String &s, uint32_t &value)
{
    if (!s.length()) return false;
    value = 0;
    for (size_t i = 0; i < s.length(); ++i) {
        if (!isdigit((unsigned char)s[i])) return false;
        unsigned digit = s[i] - '0';
        if (value > (UINT32_MAX - digit) / 10) return false;
        value = value * 10 + digit;
    }
    return true;
}

bool validConfig(const ConfigData &c)
{
    if (!c.ssid[0] || !c.agent_ip[0] || c.agent_port < 1024 || isdigit((unsigned char)c.robot_ns[0])) return false;
    for (const char *s = c.agent_ip; *s; ++s)
        if (!isalnum((unsigned char)*s) && *s != '.' && *s != '-' && *s != '_') return false;
    for (const char *s = c.robot_ns; *s; ++s)
        if (!isalnum((unsigned char)*s) && *s != '_') return false;
    for (int i = 0; i < 4; ++i)
        for (float v : {c.pid_kp[i], c.pid_ki[i], c.pid_kd[i]})
            if (!(v >= 0 && v <= 100)) return false;
    return c.kin_type <= 1 && c.track >= 50 && c.track <= 1000 &&
           c.wheel_base >= 0 && c.wheel_base <= 1000 && (!c.kin_type || c.wheel_base > 0) &&
           c.omega_scale >= 0.5f && c.omega_scale <= 2 &&
           c.mm_per_tick >= 0.001f && c.mm_per_tick <= 20;
}
}

extern const char ui[] asm("_binary_web_index_html_start");
void ConfigManager::handleRoot()
{
    server_->sendHeader("Cache-Control", "no-store");
    server_->send_P(200, "text/html; charset=utf-8", ui);
}

void ConfigManager::handleConfigPage()
{
    const auto &c = config_;
    String json;
    json.reserve(600);
    json = "{\"ssid\":" + quoted(c.ssid) + ",\"ip\":" + quoted(c.agent_ip) +
           ",\"port\":" + String(c.agent_port) + ",\"ns\":" + quoted(c.robot_ns) +
           ",\"kin_type\":" + String(c.kin_type) + ",\"track\":" + String(c.track, 1) +
           ",\"wheel_base\":" + String(c.wheel_base, 1) + ",\"omega_scale\":" + String(c.omega_scale, 3) +
           ",\"mm_per_tick\":" + String(c.mm_per_tick, 4);
    for (int i = 0; i < 4; ++i) {
        json += ",\"kp" + String(i+1) + "\":" + String(c.pid_kp[i], 4);
        json += ",\"ki" + String(i+1) + "\":" + String(c.pid_ki[i], 4);
        json += ",\"kd" + String(i+1) + "\":" + String(c.pid_kd[i], 4);
    }
    server_->sendHeader("Cache-Control", "no-store");
    server_->send(200, "application/json", json + "}");
}

void ConfigManager::handleApiCmd()
{
    uint32_t epoch, owner, seq;
    float x, y, z;
    if (!integer(server_->arg("epoch"), epoch) || !integer(server_->arg("owner"), owner) ||
        !integer(server_->arg("seq"), seq) || !number(server_->arg("vx"), x) ||
        !number(server_->arg("vy"), y) || !number(server_->arg("wz"), z))
        return reply(server_, 400, "指令格式错误");
    if (configMode_ || !motionWeb(x,y,z,epoch,owner,seq))
        return reply(server_, 409, "控制权或指令已失效，请松开重试");
    handleApiStatus();
}

void ConfigManager::handleApiStop()
{
    motionStop();
    handleApiStatus();
}

void ConfigManager::handleMode()
{
    uint32_t epoch;
    String action = server_->arg("action");
    if (configMode_ || !integer(server_->arg("epoch"), epoch) ||
        (action != "unlock" && action != "auto") ||
        !motionSwitch(action == "unlock" ? DriveMode::Manual : DriveMode::Auto, epoch))
        return reply(server_, 409, "状态已变化，请刷新后重试");
    handleApiStatus();
}

void ConfigManager::handleApiStatus()
{
    static const char *modes[] = {"fault","auto","manual","locked","maintenance"};
    const auto s = motionState();
    const auto stats = rosStats();
    const auto ip = configMode_ ? WiFi.softAPIP() : WiFi.localIP();
    // 遥控应答也走这个接口，避免每个字段单独构造临时 String。
    char json[640];
    int len = snprintf(json, sizeof(json),
        R"({"ok":true,"mode":"%s","ip":"%s","drive":"%s","epoch":%u,"owner":%u,"kin":%d,)"
        R"("ros":%d,"imu":%d,"lidar":%d,"period":%u,"uptimeMs":%lu,"rssi":%d,)"
        R"("rosSessions":%u,"pingMisses":%u,"publishErrors":%u,"rosMaxGapMs":%u,)"
        R"("udpErrors":%u,"rosLastLoss":"%s","imuMaxGapMs":%u,"leaseStops":%u,"overruns":%u,)"
        R"("wheels":[%.2f,%.2f,%.2f,%.2f]})",
        configMode_ ? "AP" : "STA", ip.toString().c_str(), modes[(int)s.mode],
        s.epoch, s.owner, config_.kin_type, rosConnected(), imuFresh(), lidarFresh(),
        s.intervalUs, millis(), configMode_ ? 0 : (int)WiFi.RSSI(),
        stats.sessions, stats.pingMisses, stats.publishErrors, stats.maxGapMs,
        stats.udpErrors, stats.lastLoss, imuMaxGapMs(), s.leaseStops, s.overruns,
        s.wheels[0], s.wheels[1], s.wheels[2], s.wheels[3]);
    if (len < 0 || (size_t)len >= sizeof(json)) return reply(server_, 500, "状态生成失败");
    server_->sendHeader("Cache-Control", "no-store");
    server_->send(200, "application/json", json);
}

void ConfigManager::handleApiPid()
{
    ConfigData next = config_;
    for (int i = 0; i < 4; ++i) {
        String index(i+1);
        if (!number(server_->arg("kp" + index), next.pid_kp[i]) ||
            !number(server_->arg("ki" + index), next.pid_ki[i]) ||
            !number(server_->arg("kd" + index), next.pid_kd[i]))
            return reply(server_, 400, "请填写完整的 PID 参数");
    }
    if (!validConfig(next)) return reply(server_, 400, "请检查参数范围和网络配置");
    if (!saveToNVS(next)) return reply(server_, 500, "参数写入失败");
    motionTune(next);
    rememberPidPreset(next);
    reply(server_);
}

void ConfigManager::handleApiPresets()
{
    ensurePresetsLoaded();
    if (server_->method() == HTTP_GET) {
        String json;
        json.reserve(5200);
        json = "{\"ok\":true,\"config\":[";
        for (uint8_t i = 0; i < configPresetCount_; ++i) {
            const auto &p = configPresets_[i].config;
            if (i) json += ',';
            json += "{\"id\":" + String(i) + ",\"name\":" + quoted(configPresets_[i].name) +
                    ",\"ssid\":" + quoted(p.ssid) + ",\"ip\":" + quoted(p.agent_ip) +
                    ",\"port\":" + String(p.agent_port) + ",\"ns\":" + quoted(p.robot_ns) +
                    ",\"kin_type\":" + String(p.kin_type) + ",\"track\":" + String(p.track, 1) +
                    ",\"wheel_base\":" + String(p.wheel_base, 1) +
                    ",\"omega_scale\":" + String(p.omega_scale, 3) +
                    ",\"mm_per_tick\":" + String(p.mm_per_tick, 4) +
                    ",\"has_pass\":";
            json += p.password[0] ? "true" : "false";
            json += "}";
        }
        json += "],\"pid\":[";
        for (uint8_t i = 0; i < pidPresetCount_; ++i) {
            const auto &p = pidPresets_[i];
            if (i) json += ',';
            json += "{\"id\":" + String(i) + ",\"name\":" + quoted(p.name);
            for (int w = 0; w < 4; ++w) {
                String index(w + 1);
                json += ",\"kp" + index + "\":" + String(p.kp[w], 4);
                json += ",\"ki" + index + "\":" + String(p.ki[w], 4);
                json += ",\"kd" + index + "\":" + String(p.kd[w], 4);
            }
            json += "}";
        }
        json += "]}";
        server_->sendHeader("Cache-Control", "no-store");
        server_->send(200, "application/json", json);
        return;
    }

    String action = server_->arg("action"), kind = server_->arg("kind");
    uint32_t id;
    if (action != "delete" || !integer(server_->arg("id"), id))
        return reply(server_, 400, "预设参数错误");
    if (kind == "config") {
        if (id >= configPresetCount_) return reply(server_, 404, "预设不存在");
        for (uint8_t i = (uint8_t)id; i + 1 < configPresetCount_; ++i)
            configPresets_[i] = configPresets_[i + 1];
        --configPresetCount_;
        memset(&configPresets_[configPresetCount_], 0, sizeof(ConfigPreset));
        if (!saveConfigPresets()) return reply(server_, 500, "预设写入失败");
    } else if (kind == "pid") {
        if (id >= pidPresetCount_) return reply(server_, 404, "预设不存在");
        for (uint8_t i = (uint8_t)id; i + 1 < pidPresetCount_; ++i)
            pidPresets_[i] = pidPresets_[i + 1];
        --pidPresetCount_;
        memset(&pidPresets_[pidPresetCount_], 0, sizeof(PidPreset));
        if (!savePidPresets()) return reply(server_, 500, "预设写入失败");
    } else {
        return reply(server_, 400, "预设类型错误");
    }
    reply(server_);
}

void ConfigManager::handleSave()
{
    ConfigData next = config_;
    String ssid = server_->arg("ssid"), pass = server_->arg("pass");
    String ip = server_->arg("ip"), ns = server_->arg("ns");
    uint32_t port, type;
    if (ssid.length() >= sizeof(next.ssid) || pass.length() >= sizeof(next.password) ||
        ip.length() >= sizeof(next.agent_ip) || ns.length() >= sizeof(next.robot_ns))
        return reply(server_, 400, "字段过长，WiFi 名称最多 32 字节");
    if (!integer(server_->arg("port"), port) || port > 65535 ||
        !integer(server_->arg("kin_type"), type) || type > 1 ||
        !number(server_->arg("track"), next.track) ||
        !number(server_->arg("wheel_base"), next.wheel_base) ||
        !number(server_->arg("omega_scale"), next.omega_scale) ||
        !number(server_->arg("mm_per_tick"), next.mm_per_tick))
        return reply(server_, 400, "请检查端口和底盘参数");
    next.agent_port = port;
    next.kin_type = type;
    ssid.toCharArray(next.ssid, sizeof(next.ssid));
    ip.toCharArray(next.agent_ip, sizeof(next.agent_ip));
    ns.toCharArray(next.robot_ns, sizeof(next.robot_ns));

    ensurePresetsLoaded();
    uint32_t presetId = 0;
    bool hasPreset = false;
    String presetArg = server_->arg("preset");
    if (presetArg.length()) {
        if (!integer(presetArg, presetId) || presetId >= configPresetCount_)
            return reply(server_, 400, "所选预设已失效，请重新选择");
        hasPreset = true;
    }

    if (server_->hasArg("clear_pass")) memset(next.password, 0, sizeof(next.password));
    else if (pass.length()) {
        memset(next.password, 0, sizeof(next.password));
        pass.toCharArray(next.password, sizeof(next.password));
    } else if (hasPreset && strcmp(configPresets_[presetId].config.ssid, next.ssid) == 0) {
        // 选中预设且 SSID 未改：留空密码表示沿用该预设保存的密码（含无密码网络）。
        memcpy(next.password, configPresets_[presetId].config.password, sizeof(next.password));
    }
    if (!validConfig(next)) return reply(server_, 400, "网络或底盘参数不合法");
    motionStop(true);
    if (!saveToNVS(next)) {
        motionEndMaintenance();
        return reply(server_, 500, "配置写入失败，未重启");
    }
    rememberConfigPreset(next);
    reply(server_);
    delay(500);
    ESP.restart();
}

void ConfigManager::handleNotFound()
{
    server_->send(404, "text/plain", "404 Not Found");
}

void ConfigManager::setDefaults(const char *ssid, const char *pass, const char *ip)
{
    if (strlen(config_.ssid) == 0) {
        strncpy(config_.ssid,     ssid, sizeof(config_.ssid) - 1);
        strncpy(config_.password, pass, sizeof(config_.password) - 1);
        strncpy(config_.agent_ip, ip,   sizeof(config_.agent_ip) - 1);
        ensurePresetsLoaded();
        if (configPresetCount_ == 0) rememberConfigPreset(config_);
        if (pidPresetCount_ == 0) rememberPidPreset(config_);
    } else {
        Serial.println("📂 使用 NVS 中保存的配置");
    }
}

// 先完整写入非活动槽并读回验证，最后切换活动版本；保留旧键用于首次迁移。
bool ConfigManager::saveToNVS(const ConfigData &candidate)
{
    nvs_handle_t handle;
    if (nvs_open("config", NVS_READWRITE, &handle) != ESP_OK) return false;
    uint8_t slot = 0;
    esp_err_t found = nvs_get_u8(handle, "active_v1", &slot);
    const char *key = slot ? "cfg_v1_a" : "cfg_v1_b";
    ConfigData check{};
    size_t size = sizeof(check);
    bool ok = (found == ESP_OK || found == ESP_ERR_NVS_NOT_FOUND) &&
              nvs_set_blob(handle, key, &candidate, sizeof(candidate)) == ESP_OK &&
              nvs_commit(handle) == ESP_OK &&
              nvs_get_blob(handle, key, &check, &size) == ESP_OK &&
              size == sizeof(check) && memcmp(&candidate, &check, size) == 0 &&
              nvs_set_u8(handle, "active_v1", !slot) == ESP_OK && nvs_commit(handle) == ESP_OK;
    nvs_close(handle);
    if (ok) config_ = candidate;
    return ok;
}

bool ConfigManager::loadFromNVS()
{
    nvs_handle_t nvs;
    if (nvs_open("config", NVS_READONLY, &nvs) != ESP_OK) return false;

    uint8_t slot;
    if (nvs_get_u8(nvs, "active_v1", &slot) == ESP_OK) {
        for (int i = 0; i < 2; ++i, slot = !slot) {
            ConfigData saved{};
            size_t size = sizeof(saved);
            if (nvs_get_blob(nvs, slot ? "cfg_v1_b" : "cfg_v1_a", &saved, &size) == ESP_OK &&
                size == sizeof(saved) && !saved.ssid[32] && !saved.password[63] &&
                !saved.agent_ip[63] && !saved.robot_ns[15] && validConfig(saved)) {
                config_ = saved;
                nvs_close(nvs);
                return true;
            }
        }
    }
    size_t len;
    len = sizeof(config_.ssid);
    nvs_get_str(nvs, "ssid", config_.ssid, &len);
    len = sizeof(config_.password);
    nvs_get_str(nvs, "pass", config_.password, &len);
    len = sizeof(config_.agent_ip);
    nvs_get_str(nvs, "ip",   config_.agent_ip, &len);

    // 兼容旧配置：缺失的新字段保留默认值。
    uint16_t port = 8888;
    if (nvs_get_u16(nvs, "port", &port) == ESP_OK && port >= 1024)
        config_.agent_port = port;
    size_t ns_len = sizeof(config_.robot_ns);
    if (nvs_get_str(nvs, "ns", config_.robot_ns, &ns_len) != ESP_OK)
        config_.robot_ns[0] = '\0';

    uint8_t kin_type = 0;
    if (nvs_get_u8(nvs, "kin_type", &kin_type) == ESP_OK && kin_type <= 1)
        config_.kin_type = kin_type;

    int32_t iv = 0;
    if (nvs_get_i32(nvs, "track", &iv) == ESP_OK && iv >= 50 && iv <= 1000)
        config_.track = (float)iv;
    if (nvs_get_i32(nvs, "wheelbase", &iv) == ESP_OK && iv >= 0 && iv <= 1000)
        config_.wheel_base = (float)iv;
    if (nvs_get_i32(nvs, "omega_scale", &iv) == ESP_OK && iv >= 500 && iv <= 2000)
        config_.omega_scale = (float)iv / 1000.0f;
    if (nvs_get_i32(nvs, "mmpt", &iv) == ESP_OK && iv >= 10 && iv <= 200000)
        config_.mm_per_tick = (float)iv / 10000.0f;

    for (int i = 0; i < 4; i++) {
        char key[8];
        snprintf(key, sizeof(key), "kp%d", i);
        if (nvs_get_i32(nvs, key, &iv) == ESP_OK && iv >= 0 && iv <= 1000000)
            config_.pid_kp[i] = (float)iv / 10000.0f;
        snprintf(key, sizeof(key), "ki%d", i);
        if (nvs_get_i32(nvs, key, &iv) == ESP_OK && iv >= 0 && iv <= 1000000)
            config_.pid_ki[i] = (float)iv / 10000.0f;
        snprintf(key, sizeof(key), "kd%d", i);
        if (nvs_get_i32(nvs, key, &iv) == ESP_OK && iv >= 0 && iv <= 1000000)
            config_.pid_kd[i] = (float)iv / 10000.0f;
    }

    nvs_close(nvs);

    config_.ssid[sizeof(config_.ssid) - 1]         = '\0';
    config_.password[sizeof(config_.password) - 1] = '\0';
    config_.agent_ip[sizeof(config_.agent_ip) - 1] = '\0';
    config_.robot_ns[sizeof(config_.robot_ns) - 1] = '\0';

    return strlen(config_.ssid) > 0;
}

namespace {
constexpr uint32_t kConfigPresetMagic = 0x43505253; // 'CPRS'
constexpr uint32_t kPidPresetMagic    = 0x50505253; // 'PPRS'
constexpr uint8_t  kPresetVersion     = 1;

struct ConfigPresetBlob {
    uint32_t magic;
    uint8_t version;
    uint8_t count;
    uint8_t reserved[2];
    ConfigPreset items[kPresetSlots];
};

struct PidPresetBlob {
    uint32_t magic;
    uint8_t version;
    uint8_t count;
    uint8_t reserved[2];
    PidPreset items[kPresetSlots];
};

bool storedConfigUsable(const ConfigData &c)
{
    return !c.ssid[sizeof(c.ssid) - 1] && !c.password[sizeof(c.password) - 1] &&
           !c.agent_ip[sizeof(c.agent_ip) - 1] && !c.robot_ns[sizeof(c.robot_ns) - 1] &&
           validConfig(c);
}

bool storedPidUsable(const PidPreset &p)
{
    for (int i = 0; i < 4; ++i)
        for (float v : {p.kp[i], p.ki[i], p.kd[i]})
            if (!(v >= 0 && v <= 100)) return false;
    return true;
}

// 预设身份由网络与底盘参数决定，密码修改视为同一预设而不是新增一条。
bool sameConfigProfile(const ConfigData &a, const ConfigData &b)
{
    return strcmp(a.ssid, b.ssid) == 0 && strcmp(a.agent_ip, b.agent_ip) == 0 &&
           a.agent_port == b.agent_port && strcmp(a.robot_ns, b.robot_ns) == 0 &&
           a.kin_type == b.kin_type && a.track == b.track &&
           a.wheel_base == b.wheel_base && a.omega_scale == b.omega_scale &&
           a.mm_per_tick == b.mm_per_tick;
}

bool samePidValues(const PidPreset &p, const ConfigData &c)
{
    for (int i = 0; i < 4; ++i)
        if (fabsf(p.kp[i] - c.pid_kp[i]) > 1e-6f ||
            fabsf(p.ki[i] - c.pid_ki[i]) > 1e-6f ||
            fabsf(p.kd[i] - c.pid_kd[i]) > 1e-6f) return false;
    return true;
}

void makeConfigPresetName(const ConfigData &c, char *out, size_t size)
{
    snprintf(out, size, "%s · %s", c.ssid,
             c.robot_ns[0] ? c.robot_ns : (c.kin_type ? "麦轮" : "差速"));
}

void makePidPresetName(const ConfigData &c, char *out, size_t size)
{
    snprintf(out, size, "%s · PID",
             c.robot_ns[0] ? c.robot_ns : (c.kin_type ? "麦轮" : "差速"));
}
}

void ConfigManager::ensurePresetsLoaded()
{
    if (!presetsLoaded_) loadPresets();
}

void ConfigManager::loadPresets()
{
    presetsLoaded_ = true;
    configPresetCount_ = 0;
    pidPresetCount_ = 0;
    memset(configPresets_, 0, sizeof(configPresets_));
    memset(pidPresets_, 0, sizeof(pidPresets_));

    nvs_handle_t handle;
    if (nvs_open("presets", NVS_READONLY, &handle) != ESP_OK) return;

    static ConfigPresetBlob configBlob;
    memset(&configBlob, 0, sizeof(configBlob));
    size_t size = sizeof(configBlob);
    if (nvs_get_blob(handle, "cfg_v1", &configBlob, &size) == ESP_OK &&
        size == sizeof(configBlob) && configBlob.magic == kConfigPresetMagic &&
        configBlob.version == kPresetVersion && configBlob.count <= kPresetSlots) {
        for (uint8_t i = 0; i < configBlob.count; ++i) {
            if (!storedConfigUsable(configBlob.items[i].config)) break;
            configBlob.items[i].name[sizeof(configBlob.items[i].name) - 1] = '\0';
            configPresets_[configPresetCount_++] = configBlob.items[i];
        }
    }

    static PidPresetBlob pidBlob;
    memset(&pidBlob, 0, sizeof(pidBlob));
    size = sizeof(pidBlob);
    if (nvs_get_blob(handle, "pid_v1", &pidBlob, &size) == ESP_OK &&
        size == sizeof(pidBlob) && pidBlob.magic == kPidPresetMagic &&
        pidBlob.version == kPresetVersion && pidBlob.count <= kPresetSlots) {
        for (uint8_t i = 0; i < pidBlob.count; ++i) {
            if (!storedPidUsable(pidBlob.items[i])) break;
            pidBlob.items[i].name[sizeof(pidBlob.items[i].name) - 1] = '\0';
            pidPresets_[pidPresetCount_++] = pidBlob.items[i];
        }
    }
    nvs_close(handle);
}

bool ConfigManager::saveConfigPresets()
{
    static ConfigPresetBlob blob;
    memset(&blob, 0, sizeof(blob));
    blob.magic = kConfigPresetMagic;
    blob.version = kPresetVersion;
    blob.count = configPresetCount_;
    for (uint8_t i = 0; i < configPresetCount_ && i < kPresetSlots; ++i)
        blob.items[i] = configPresets_[i];

    nvs_handle_t handle;
    if (nvs_open("presets", NVS_READWRITE, &handle) != ESP_OK) return false;
    static ConfigPresetBlob check;
    size_t size = sizeof(check);
    bool ok = nvs_set_blob(handle, "cfg_v1", &blob, sizeof(blob)) == ESP_OK &&
              nvs_commit(handle) == ESP_OK &&
              nvs_get_blob(handle, "cfg_v1", &check, &size) == ESP_OK &&
              size == sizeof(check) && memcmp(&blob, &check, sizeof(blob)) == 0;
    nvs_close(handle);
    return ok;
}

bool ConfigManager::savePidPresets()
{
    static PidPresetBlob blob;
    memset(&blob, 0, sizeof(blob));
    blob.magic = kPidPresetMagic;
    blob.version = kPresetVersion;
    blob.count = pidPresetCount_;
    for (uint8_t i = 0; i < pidPresetCount_ && i < kPresetSlots; ++i)
        blob.items[i] = pidPresets_[i];

    nvs_handle_t handle;
    if (nvs_open("presets", NVS_READWRITE, &handle) != ESP_OK) return false;
    static PidPresetBlob check;
    size_t size = sizeof(check);
    bool ok = nvs_set_blob(handle, "pid_v1", &blob, sizeof(blob)) == ESP_OK &&
              nvs_commit(handle) == ESP_OK &&
              nvs_get_blob(handle, "pid_v1", &check, &size) == ESP_OK &&
              size == sizeof(check) && memcmp(&blob, &check, sizeof(blob)) == 0;
    nvs_close(handle);
    return ok;
}

void ConfigManager::rememberConfigPreset(const ConfigData &cfg)
{
    ensurePresetsLoaded();
    int found = -1;
    for (uint8_t i = 0; i < configPresetCount_; ++i)
        if (sameConfigProfile(configPresets_[i].config, cfg)) { found = i; break; }

    ConfigPreset entry{};
    if (found >= 0) entry = configPresets_[found];
    entry.config = cfg;
    if (!entry.name[0]) makeConfigPresetName(cfg, entry.name, sizeof(entry.name));

    if (found >= 0) {
        for (uint8_t i = (uint8_t)found; i + 1 < configPresetCount_; ++i)
            configPresets_[i] = configPresets_[i + 1];
        --configPresetCount_;
    }
    uint8_t limit = configPresetCount_ < kPresetSlots ? configPresetCount_ : (uint8_t)(kPresetSlots - 1);
    for (uint8_t i = limit; i > 0; --i) configPresets_[i] = configPresets_[i - 1];
    if (configPresetCount_ < kPresetSlots) ++configPresetCount_;
    configPresets_[0] = entry;
    if (!saveConfigPresets()) Serial.println("[预设] 配置预设写入失败");
}

void ConfigManager::rememberPidPreset(const ConfigData &cfg)
{
    ensurePresetsLoaded();
    int found = -1;
    for (uint8_t i = 0; i < pidPresetCount_; ++i)
        if (samePidValues(pidPresets_[i], cfg)) { found = i; break; }

    PidPreset entry{};
    for (int i = 0; i < 4; ++i) {
        entry.kp[i] = cfg.pid_kp[i];
        entry.ki[i] = cfg.pid_ki[i];
        entry.kd[i] = cfg.pid_kd[i];
    }
    if (found >= 0) memcpy(entry.name, pidPresets_[found].name, sizeof(entry.name));
    if (!entry.name[0]) makePidPresetName(cfg, entry.name, sizeof(entry.name));

    if (found >= 0) {
        for (uint8_t i = (uint8_t)found; i + 1 < pidPresetCount_; ++i)
            pidPresets_[i] = pidPresets_[i + 1];
        --pidPresetCount_;
    }
    uint8_t limit = pidPresetCount_ < kPresetSlots ? pidPresetCount_ : (uint8_t)(kPresetSlots - 1);
    for (uint8_t i = limit; i > 0; --i) pidPresets_[i] = pidPresets_[i - 1];
    if (pidPresetCount_ < kPresetSlots) ++pidPresetCount_;
    pidPresets_[0] = entry;
    if (!savePidPresets()) Serial.println("[预设] PID 预设写入失败");
}

void ConfigManager::clearConfig()
{
    nvs_handle_t nvs;
    if (nvs_open("config", NVS_READWRITE, &nvs) == ESP_OK) {
        nvs_erase_all(nvs);
        nvs_commit(nvs);
        nvs_close(nvs);
    }
    memset(&config_, 0, sizeof(config_));
    loadKinematicsDefaults();
    Serial.println("🗑️ 配置已清除");
}

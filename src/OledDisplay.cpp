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

#include "OledDisplay.h"
#include "PinConfig.h"

OledDisplay oledDisplay;
static constexpr uint8_t oledAddress = 0x3C;

OledDisplay::OledDisplay()
    : display_(OLED_SCREEN_W, OLED_SCREEN_H, &Wire, OLED_RESET_PIN, 400000, 400000)
    , initialized_(false)
    , lastUpdateMs_(0)
{
    ip_[0] = '\0';
}

// 调用方负责初始化 Wire 和 MPU 旁路。
bool OledDisplay::begin()
{
    Wire.setClock(400000);
    delay(50);

    if (!display_.begin(SSD1306_SWITCHCAPVCC, oledAddress)) {
        Serial.println("[OLED] SSD1306 初始化失败！检查接线");
        return false;
    }

    initialized_ = true;
    display_.clearDisplay();
    display_.setTextSize(1);
    display_.setTextColor(SSD1306_WHITE);
    display_.cp437(true);
    display_.display();

    Serial.println("[OLED] SSD1306 初始化成功");
    return true;
}

void OledDisplay::showInitMessage(const char *msg)
{
    if (!initialized_) return;

    nextPage_ = pageCount;
    display_.clearDisplay();
    display_.setCursor(0, 0);
    display_.setTextSize(1);
    display_.println(msg);
    display_.display();
}

void OledDisplay::setIP(const char *ip)
{
    strncpy(ip_, ip, sizeof(ip_) - 1);
    ip_[sizeof(ip_) - 1] = '\0';
}

void OledDisplay::clear()
{
    if (!initialized_) return;
    nextPage_ = pageCount;
    display_.clearDisplay();
    display_.display();
}

void OledDisplay::updateDisplay(const float speeds[4], float yawDeg)
{
    if (!initialized_) return;

    unsigned long now = millis();
    if (nextPage_ == pageCount) {
        if (now - lastUpdateMs_ < 500) return;
        lastUpdateMs_ = now;
        drawFrame(speeds, yawDeg);
        nextPage_ = 0;
    }
    // 每次 IMU 采样后最多发送 128 字节像素；传输失败则放弃本帧。
    if (sendPage(nextPage_)) ++nextPage_;
    else nextPage_ = pageCount;
}

bool OledDisplay::sendPage(uint8_t page)
{
    // Adafruit 初始化为水平寻址。控制字节 0x00 为命令，0x40 为像素。
    const uint8_t cmd[] = {0x00, SSD1306_PAGEADDR, page, page,
                           SSD1306_COLUMNADDR, 0, OLED_SCREEN_W - 1};
    Wire.beginTransmission(oledAddress);
    Wire.write(cmd, sizeof(cmd));
    if (Wire.endTransmission() != 0) return false;

    const uint8_t *pixels = display_.getBuffer() + page * OLED_SCREEN_W;
    for (int x = 0; x < OLED_SCREEN_W; x += 64) {
        Wire.beginTransmission(oledAddress);
        Wire.write((uint8_t)0x40);
        size_t written = Wire.write(pixels + x, 64);
        if (Wire.endTransmission() != 0 || written != 64) return false;
    }
    return true;
}

void OledDisplay::drawFrame(const float speeds[4], float yawDeg)
{
    display_.clearDisplay();
    char buf[22];

    display_.setCursor(0, 0);
    display_.setTextSize(1);
    display_.print("IP: ");
    display_.println(ip_);

    display_.setCursor(0, 14);
    snprintf(buf, sizeof(buf), "M1:%+5.0f  M2:%+5.0f", speeds[0], speeds[1]);
    display_.println(buf);

    int barY1 = 22;
    drawMiniBar(0, barY1, 60, 4, speeds[0], 300.0f);
    drawMiniBar(66, barY1, 60, 4, speeds[1], 300.0f);

    display_.setCursor(0, 30);
    snprintf(buf, sizeof(buf), "M3:%+5.0f  M4:%+5.0f", speeds[2], speeds[3]);
    display_.println(buf);

    int barY2 = 38;
    drawMiniBar(0, barY2, 60, 4, speeds[2], 300.0f);
    drawMiniBar(66, barY2, 60, 4, speeds[3], 300.0f);

    snprintf(buf, sizeof(buf), "YAW:%+6.1f", yawDeg);
    display_.setCursor(0, 44);
    display_.print(buf);

    unsigned long upSec = millis() / 1000;
    snprintf(buf, sizeof(buf), "UP: %02lu:%02lu:%02lu",
             upSec / 3600, (upSec / 60) % 60, upSec % 60);
    display_.setCursor(0, 54);
    display_.print(buf);
}

void OledDisplay::drawMiniBar(int x, int y, int w, int h, float speed, float maxSpeed)
{
    float ratio = fabs(speed) / maxSpeed;
    if (ratio > 1.0f) ratio = 1.0f;
    int fillW = (int)(ratio * (w - 2));
    display_.drawRect(x, y, w, h, SSD1306_WHITE);
    if (fillW > 0) {
        display_.fillRect(x + 1, y + 1, fillW, h - 2, SSD1306_WHITE);
    }
}

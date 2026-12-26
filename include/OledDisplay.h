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

#ifndef OLED_DISPLAY_H
#define OLED_DISPLAY_H

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define OLED_SCREEN_W  128
#define OLED_SCREEN_H  64
#define OLED_RESET_PIN -1   // I2C 模式无需复位引脚

class OledDisplay {
public:
    OledDisplay();

    // 调用前初始化共享 I2C 总线。
    bool begin();

    void showInitMessage(const char *msg);

    void setIP(const char *ip);

    // 显示 IP、轮速、航向和运行时间，最高 2 Hz。
    void updateDisplay(const float speeds[4], float yawDeg);

    void clear();

private:
    Adafruit_SSD1306 display_;
    bool initialized_;
    char ip_[16];
    unsigned long lastUpdateMs_;
    static constexpr uint8_t pageCount = OLED_SCREEN_H / 8;
    uint8_t nextPage_ = pageCount;
    bool sendPage(uint8_t page);
    void drawFrame(const float speeds[4], float yawDeg);
    void drawMiniBar(int x, int y, int w, int h, float speed, float maxSpeed);
};

extern OledDisplay oledDisplay;

#endif

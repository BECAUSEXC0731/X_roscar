#pragma once
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
using std::isfinite;
constexpr double PI = 3.14159265358979323846;
constexpr int SERIAL_8N1 = 0, OUTPUT = 1, HIGH = 1, LOW = 0, pdPASS = 1;
using TickType_t = uint32_t;
uint32_t nowMs = 0;
uint32_t millis() { return nowMs; }
uint32_t micros() { return nowMs * 1000; }
uint32_t esp_random() { return 42; }
TickType_t xTaskGetTickCount() { return nowMs; }
TickType_t pdMS_TO_TICKS(int n) { return n; }
void delay(int) {}
void vTaskDelay(int) {}
void vTaskDelayUntil(TickType_t*, TickType_t) {}
int xTaskCreate(void(*)(void*), const char*, int, void*, int, void*) { return pdPASS; }
struct HardwareSerial {
    explicit HardwareSerial(int) {}
    void begin(int,int,int,int) {}
    int available() { return 0; }
    int read() { return 0; }
    void write(uint8_t*,int) {}
    void flush() {}
    void setRxBufferSize(int) {}
    void println(const char* = "") {}
    void printf(const char*, ...) {}
} Serial(0);
int duty[4] = {}, writes[4] = {};
void ledcWrite(int c, int d) { assert(c >= 0 && c < 4); duty[c] = d; ++writes[c]; }
int ledcSetup(int,int,int) { return 1; }
void ledcAttachPin(int,int) {}
void digitalWrite(int,int) {}
void pinMode(int,int) {}

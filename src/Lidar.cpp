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

// UART1 雷达解析：按帧头选择角度和距离解码方式。

#include "Lidar.h"
#include "PinConfig.h"

#include <string.h>
#include <mutex>

// 自动识别波特率和帧头顺序。
#define LIDAR_AUTODETECT   1

static HardwareSerial LidarSerial(1);

// 按单包最大样点数预留接收缓冲。
#define LIDAR_MAX_LSN           128
#define LIDAR_PACKET_BUF_SIZE   (8 + 3 * LIDAR_MAX_LSN + 16)

enum LidarState {
    WAIT_HEADER1,
    WAIT_HEADER2,
    READ_META,
    READ_PAYLOAD
};
static LidarState state_ = WAIT_HEADER1;
static uint8_t packet_buffer_[LIDAR_PACKET_BUF_SIZE];
static uint16_t packet_len_ = 0;
static uint8_t current_lsn_ = 0;
static uint16_t target_payload_size_ = 0;

// 默认 AA 55；自动识别可切换为 55 AA。
static uint8_t  hdr_first_  = 0xAA;
static uint8_t  hdr_second_ = 0x55;

// 55 AA：用相邻包起始角之差估计跨度，-1 表示首包。
static int32_t last_raw_angle_ = -1;
#define LIDAR_B_ANGLE_UNITS_PER_DEG   64.0f
#define LIDAR_B_ANGLE_MODULES         23040

// 55 AA：距离按 mm 解码，达到哨兵阈值视为无效。
#define LIDAR_B_DIST_MM_PER_UNIT      1.0f
#define LIDAR_B_DIST_SENTINEL         0x4000

static float scan_ranges_[LIDAR_SCAN_SIZE];        // 正在填充
static float scan_ready_ranges_[LIDAR_SCAN_SIZE];  // 就绪待发布
static std::mutex scanLock;
static bool scan_ready_ = false;
static uint32_t scan_period_ms_ = 0;
static uint32_t last_scan_ms_ = 0;
static uint32_t scan_timestamp_ms_ = 0;

static float last_point_angle_ = 0.0f;
static uint32_t scan_start_ms_ = 0;

static int scan_count_ = 0;

static bool receivedPacket = false;

// AA 55 模式未收到非空包时，交替重发扫描命令。
#define LIDAR_START_RETRY_MAX   5
static uint8_t  start_retry_n  = 0;
static uint32_t start_retry_ms = 0;

static const float ANGLE_INCREMENT = (2.0f * PI) / LIDAR_SCAN_SIZE;

static inline uint16_t bytesToUint16(const uint8_t *data, size_t index)
{
    return (uint16_t)((uint16_t)(data[index + 1]) << 8) | data[index];
}

#if LIDAR_FILTER_ENABLE
// 按格中心计算平面距离，邻居数包含自身。
static void removeOutliers()
{
    // 先把有效格转成笛卡尔坐标，避免 N² 循环里反复算 sin/cos
    static float   xs[LIDAR_SCAN_SIZE];
    static float   ys[LIDAR_SCAN_SIZE];
    static int16_t bin[LIDAR_SCAN_SIZE];

    int n = 0;
    for (int i = 0; i < LIDAR_SCAN_SIZE; i++) {
        float d = scan_ranges_[i];
        if (!isfinite(d)) continue;
        float a = (float)i * ANGLE_INCREMENT;
        xs[n] = d * cosf(a);
        ys[n] = d * sinf(a);
        bin[n] = (int16_t)i;
        n++;
    }

    const float chord = 2.f * sinf(ANGLE_INCREMENT / 2.f);

    for (int i = 0; i < n; i++) {
        // 固定半径在远处小于相邻格的弦长，额外允许一格角分辨率。
        float spacing = scan_ranges_[bin[i]] * chord;
        float r2 = LIDAR_FILTER_RADIUS_M * LIDAR_FILTER_RADIUS_M + spacing * spacing;
        int neighbors = 1;                     // 自己算一个
        for (int j = 0; j < n; j++) {
            if (j == i) continue;
            float dx = xs[i] - xs[j];
            float dy = ys[i] - ys[j];
            if (dx * dx + dy * dy < r2 && ++neighbors >= LIDAR_FILTER_MIN_NEIGHBORS) break;
        }
        if (neighbors < LIDAR_FILTER_MIN_NEIGHBORS) {
            scan_ranges_[bin[i]] = INFINITY;   // 孤立点 → 丢弃
        }
    }
}
#endif // LIDAR_FILTER_ENABLE


static void finishScan()
{
#if LIDAR_FILTER_ENABLE
    removeOutliers();
#endif
    int valid = 0;
    for (int i = 0; i < LIDAR_SCAN_SIZE; i++) {
        if (isfinite(scan_ranges_[i])) valid++;
    }

    if (valid < LIDAR_MIN_VALID_POINTS) {
        return;
    }

    std::lock_guard<std::mutex> guard(scanLock);
    last_scan_ms_ = millis();
    scan_period_ms_ = last_scan_ms_ - scan_start_ms_;
    memcpy(scan_ready_ranges_, scan_ranges_, sizeof(scan_ready_ranges_));
    scan_timestamp_ms_ = scan_start_ms_;
    scan_ready_ = true;
}

static void parsePacket(const uint8_t *packet_data)
{
    uint8_t lsn = packet_data[3];
    if (lsn == 0) return;
    receivedPacket = true;

    // AA 55 使用首尾角；55 AA 只取偏移 6 处的起始角。
    const bool ydlidar = (hdr_first_ == 0xAA);

    float angle_start_deg = 0.0f;
    float diff_angle_deg  = 0.0f;

    if (ydlidar) {
        uint16_t fsangle_raw = bytesToUint16(packet_data, 4);
        uint16_t lsangle_raw = bytesToUint16(packet_data, 6);
        angle_start_deg = (float)(fsangle_raw >> 1) / 64.0f;
        float angle_end_deg = (float)(lsangle_raw >> 1) / 64.0f;
        if (lsn > 1) {
            diff_angle_deg = angle_end_deg - angle_start_deg;
            if (diff_angle_deg < 0.0f) diff_angle_deg += 360.0f;
        }
    } else {
        int32_t ang_raw = (int32_t)bytesToUint16(packet_data, 6);
        angle_start_deg = fmodf((float)ang_raw / LIDAR_B_ANGLE_UNITS_PER_DEG, 360.0f);
        if (last_raw_angle_ >= 0) {
            int32_t d = ang_raw - last_raw_angle_;
            if (d < 0) d += LIDAR_B_ANGLE_MODULES;          // 回绕
            if (d > 0 && d < LIDAR_B_ANGLE_MODULES / 10) {  // 只采纳合理跨度 (< 36°)
                diff_angle_deg = (float)d / LIDAR_B_ANGLE_UNITS_PER_DEG;
            }
        }
        last_raw_angle_ = ang_raw;
        if (diff_angle_deg <= 0.0f) {
            diff_angle_deg = 456.0f / LIDAR_B_ANGLE_UNITS_PER_DEG;   // 兜底 7.125°
        }
    }

    for (int i = 0; i < lsn; ++i) {
        size_t offset = 8 + (size_t)i * 3;
        if (offset + 1 >= 8 + (size_t)lsn * 3) break;   // 越界保护

        uint16_t dist_raw = bytesToUint16(packet_data, offset);

        // AA 55 距离单位为 0.25 mm。
        bool  dist_invalid = false;
        float distance_mm;
        if (ydlidar) {
            distance_mm = (float)dist_raw / 4.0f;
        } else if (dist_raw >= LIDAR_B_DIST_SENTINEL) {
            dist_invalid = true;
            distance_mm  = 0.0f;
        } else {
            distance_mm = (float)dist_raw * LIDAR_B_DIST_MM_PER_UNIT;
        }
        float distance_m = distance_mm / 1000.0f;

        float angle_deg = angle_start_deg;
        if (lsn > 1) {
            angle_deg = (diff_angle_deg / (float)(lsn - 1)) * i + angle_start_deg;
        }

        // 仅对 AA 55 应用距离相关的角度修正。
        float angle_correct_deg = 0.0f;
        if (ydlidar && distance_mm != 0.0f) {
            float numerator   = 21.8f * (155.3f - distance_mm);
            float denominator = 155.3f * distance_mm;
            float angle_correct_rad = atanf(numerator / denominator);
            angle_correct_deg = angle_correct_rad * 180.0f / PI;
        }

        float final_angle_deg = fmodf(angle_deg + angle_correct_deg, 360.0f);
        if (final_angle_deg < 0.0f) final_angle_deg += 360.0f;
        float angle_rad = final_angle_deg * PI / 180.0f;

        // 先检测过零再过滤量程，避免无回波时丢失圈边界。
        if (angle_rad < last_point_angle_ - PI) {
            if (scan_count_ > 0) {
                finishScan();   // 结算上一圈（滤波后拷到就绪缓冲）
            }
            scan_count_++;
            for (int k = 0; k < LIDAR_SCAN_SIZE; k++) scan_ranges_[k] = INFINITY;
            scan_start_ms_ = millis();
        }
        last_point_angle_ = angle_rad;

        if (dist_invalid ||
            distance_m < LIDAR_RANGE_MIN_M || distance_m > LIDAR_RANGE_MAX_M) continue;

        // 反向映射到角度格，同格保留最近点。
        float index_angle = 2.0f * PI - angle_rad;
        if (index_angle >= 2.0f * PI) index_angle -= 2.0f * PI;
        if (index_angle < 0.0f)       index_angle += 2.0f * PI;

        int index = (int)roundf(index_angle / ANGLE_INCREMENT);
        if (index >= LIDAR_SCAN_SIZE) index = 0;
        if (index >= 0 && index < LIDAR_SCAN_SIZE) {
            if (scan_ranges_[index] == INFINITY || distance_m < scan_ranges_[index]) {
                scan_ranges_[index] = distance_m;
            }
        }
    }
}

static void processByte(uint8_t byte)
{
    switch (state_) {
    case WAIT_HEADER1:
        if (byte == hdr_first_) {
            state_ = WAIT_HEADER2;
            packet_len_ = 0;
            packet_buffer_[packet_len_++] = byte;
        }
        break;

    case WAIT_HEADER2:
        if (byte == hdr_second_) {
            state_ = READ_META;
            packet_buffer_[packet_len_++] = byte;
        } else if (byte == hdr_first_) {
            packet_len_ = 0;
            packet_buffer_[packet_len_++] = byte;   // 连续同头字节，重新计数
        } else {
            state_ = WAIT_HEADER1;
            packet_len_ = 0;
        }
        break;

    case READ_META:
        packet_buffer_[packet_len_++] = byte;
        if (packet_len_ == 4) {
            current_lsn_ = packet_buffer_[3];
            if (current_lsn_ > LIDAR_MAX_LSN) {
                state_ = WAIT_HEADER1;
                packet_len_ = 0;
                break;
            }
            target_payload_size_ = 4 + (uint16_t)current_lsn_ * 3;
            state_ = READ_PAYLOAD;
        }
        break;

    case READ_PAYLOAD:
        packet_buffer_[packet_len_++] = byte;
        if (packet_len_ == 4 + target_payload_size_) {
            parsePacket(packet_buffer_);
            state_ = WAIT_HEADER1;
            packet_len_ = 0;
        }
        break;
    }
}

static void lidarTask(void *)
{
    while (true) {
        while (LidarSerial.available() > 0)
            processByte((uint8_t)LidarSerial.read());

        if (!receivedPacket && hdr_first_ == 0xAA &&
            start_retry_n < LIDAR_START_RETRY_MAX &&
            (uint32_t)(millis() - start_retry_ms) > 2000) {
            start_retry_ms = millis();
            start_retry_n++;
            uint8_t cmd[2] = {0xA5, (uint8_t)((start_retry_n & 1) ? 0x60 : 0x61)};
            LidarSerial.write(cmd, sizeof(cmd));
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// 逐个波特率统计两种帧头，合计达阈值时提前结束。
static void autoDetectLidar()
{
    static const uint32_t kCandidates[] = {150000, 115200, 128000, 100000, 230400, 256000};
    const uint32_t HIT_THRESHOLD = 20;
    const uint32_t WINDOW_MS     = 300;

    uint32_t best_baud  = LIDAR_BAUDRATE;
    uint32_t best_hits  = 0;
    bool     best_swap  = false;          // false = AA 55, true = 55 AA

    Serial.println("[Lidar] 自动识别波特率 / 帧头 ...");

    for (size_t i = 0; i < sizeof(kCandidates) / sizeof(kCandidates[0]); i++) {
        LidarSerial.begin(kCandidates[i], SERIAL_8N1, LIDAR_RX, LIDAR_TX);
        delay(20);
        LidarSerial.flush();
        while (LidarSerial.available() > 0) (void)LidarSerial.read();

        uint32_t n_aa55 = 0, n_55aa = 0;
        uint8_t  prev = 0;
        uint32_t t0 = millis();
        while (millis() - t0 < WINDOW_MS) {
            while (LidarSerial.available() > 0) {
                uint8_t b = (uint8_t)LidarSerial.read();
                if (prev == 0xAA && b == 0x55) n_aa55++;
                if (prev == 0x55 && b == 0xAA) n_55aa++;
                prev = b;
            }
        }

        uint32_t hits = n_aa55 + n_55aa;

        if (hits > best_hits) {
            best_hits = hits;
            best_baud = kCandidates[i];
            best_swap = (n_55aa > n_aa55);
        }
        if (hits >= HIT_THRESHOLD) break;
    }

    hdr_first_  = best_swap ? 0x55 : 0xAA;
    hdr_second_ = best_swap ? 0xAA : 0x55;

    LidarSerial.begin(best_baud, SERIAL_8N1, LIDAR_RX, LIDAR_TX);
    delay(20);
    LidarSerial.flush();

}

void Lidar_Init()
{
    // 首次 begin() 前设置接收缓冲区。
    LidarSerial.setRxBufferSize(2048);

    for (int i = 0; i < LIDAR_SCAN_SIZE; i++) {
        scan_ranges_[i]      = INFINITY;
        scan_ready_ranges_[i] = INFINITY;
    }

#if LIDAR_AUTODETECT
    autoDetectLidar();
#else
    LidarSerial.begin(LIDAR_BAUDRATE, SERIAL_8N1, LIDAR_RX, LIDAR_TX);
    delay(100);
    LidarSerial.flush();
#endif

    // 仅向 AA 55 设备发送启动命令；不要预发 A5 65 停止扫描。

    uint8_t start_cmd[] = {0xA5, 0x60};
    if (hdr_first_ == 0xAA) LidarSerial.write(start_cmd, sizeof(start_cmd));
    delay(50);
    LidarSerial.flush();

    if (xTaskCreate(lidarTask, "lidar_task", 4096, NULL, 2, NULL) != pdPASS)
        Serial.println("[Lidar] 任务创建失败");

}

bool lidarFresh()
{
    std::lock_guard<std::mutex> guard(scanLock);
    return last_scan_ms_ && millis() - last_scan_ms_ < 1000;
}

bool Lidar_getScan(float *ranges, uint32_t &timestamp, uint32_t &period)
{
    std::lock_guard<std::mutex> guard(scanLock);
    if (!scan_ready_) return false;
    scan_ready_ = false;
    if (millis() - last_scan_ms_ >= 1000) return false;
    memcpy(ranges, scan_ready_ranges_, sizeof(scan_ready_ranges_));
    timestamp = scan_timestamp_ms_;
    period = scan_period_ms_;
    return true;
}

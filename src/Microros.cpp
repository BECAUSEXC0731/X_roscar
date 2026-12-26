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

#include "Kinematics.h"
#include "Motion.h"
#include "Microros.h"
#include "AgentProbe.h"
#include "RosUdp.h"
#include <atomic>
#include "MPU6050.h"
#include "PinConfig.h"
#include "Lidar.h"

#include "WiFi.h"
#include "rcl/rcl.h"
#include "micro_ros_platformio.h"
#include "rclc/rclc.h"
#include "rclc/executor.h"
#include <geometry_msgs/msg/twist.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/laser_scan.h>
#include "nav_msgs/msg/odometry.h"
#include <rmw_microros/rmw_microros.h>
#include "ConfigManager.h"
#include <ESPmDNS.h>
#include <uxr/client/config.h>

#if UXR_CONFIG_CUSTOM_TRANSPORT_MTU != 2048
#warning "micro-ROS cache differs from custom.meta; check doc/MICROROS_MTU_REBUILD.md"
#endif

rcl_allocator_t allocator;
rclc_support_t support;
rclc_executor_t executor;
rcl_node_t node;
rcl_subscription_t sub_cmd_vel;
geometry_msgs__msg__Twist msg_cmd_vel;
rcl_publisher_t pub_odom;
nav_msgs__msg__Odometry msg_odom;
rcl_timer_t timer1;
rcl_publisher_t pub_mpu;
sensor_msgs__msg__Imu msg_mpu;
rcl_publisher_t pub_scan;
sensor_msgs__msg__LaserScan msg_scan;
static std::atomic<bool> connected{false};
bool rosConnected() { return connected.load(); }

static AgentProbe probe;
static std::atomic<uint32_t> sessions{0}, pingMisses{0}, publishErrors{0}, maxGap{0};
static std::atomic<uint32_t> udpErrors{0};
static std::atomic<const char *> lastLoss{"none"};
static uint32_t lastCallback;
RosStats rosStats() {
    return {sessions.load(), pingMisses.load(), publishErrors.load(), maxGap.load(), udpErrors.load(), lastLoss.load()};
}

void timer_callback(rcl_timer_t *, int64_t)
{
    const uint32_t now = millis();
    const uint32_t gap = now - lastCallback;
    lastCallback = now;
    if (gap > maxGap.load()) maxGap = gap;
    const auto s = motionState();
    const auto &odom = s.odom;
    const int64_t odom_stamp_ms = rmw_uros_epoch_millis() - (uint32_t)(millis() - s.stamp);
    msg_odom.header.stamp.sec = static_cast<int32_t>(odom_stamp_ms / 1000);
    msg_odom.header.stamp.nanosec = static_cast<uint32_t>(odom_stamp_ms % 1000) * 1e6;
    msg_odom.pose.pose.position.x = odom.x;
    msg_odom.pose.pose.position.y = odom.y;
    msg_odom.pose.pose.orientation.w = cos(odom.angle/2);
    msg_odom.pose.pose.orientation.x =0; 
    msg_odom.pose.pose.orientation.y =0;
    msg_odom.pose.pose.orientation.z=sin(odom.angle/2);
    msg_odom.twist.twist.linear.x = (odom.linear_speed/1000);
    msg_odom.twist.twist.linear.y = (odom.lateral_speed/1000);
    msg_odom.twist.twist.angular.z = odom.angular_speed;

    if(rcl_publish(&pub_odom, &msg_odom, NULL)!=RCL_RET_OK)
    {
        ++publishErrors;
    }

    ImuSample imu;
    if (imuSample(imu)) {
        const int64_t mpu_stamp_ms = rmw_uros_epoch_millis() - (uint32_t)(millis() - imu.stamp);
        msg_mpu.header.stamp.sec = static_cast<int32_t>(mpu_stamp_ms / 1000);
        msg_mpu.header.stamp.nanosec = static_cast<uint32_t>(mpu_stamp_ms % 1000) * 1e6;

        float pitch = imu.pitch;
        float roll  = imu.roll;
        float yaw   = imu.yaw;

        const float d2r = PI / 180.0f;
        float r = roll  * d2r * 0.5f;
        float p = pitch * d2r * 0.5f;
        float y = yaw   * d2r * 0.5f;

        // 欧拉角 → 四元数
        float cr = cos(r), sr = sin(r);
        float cp = cos(p), sp = sin(p);
        float cy = cos(y), sy = sin(y);

        msg_mpu.orientation.x = cy * cp * sr - sy * sp * cr;
        msg_mpu.orientation.y = sy * cp * sr + cy * sp * cr;
        msg_mpu.orientation.z = sy * cp * cr - cy * sp * sr;
        msg_mpu.orientation.w = cy * cp * cr + sy * sp * sr;

        // 角速度（陀螺仪，度/秒 → 弧度/秒）
        msg_mpu.angular_velocity.x = imu.gyro[0] * d2r;
        msg_mpu.angular_velocity.y = imu.gyro[1] * d2r;
        msg_mpu.angular_velocity.z = imu.gyro[2] * d2r;

        // 线加速度（加速度计，g → m/s²）
        msg_mpu.linear_acceleration.x = imu.accel[0] * 9.81f;
        msg_mpu.linear_acceleration.y = imu.accel[1] * 9.81f;
        msg_mpu.linear_acceleration.z = imu.accel[2] * 9.81f;

        if (rcl_publish(&pub_mpu, &msg_mpu, NULL) != RCL_RET_OK)
        {
            ++publishErrors;
        }
    }

    uint32_t scan_start_ms, period;
    if (Lidar_getScan(msg_scan.ranges.data, scan_start_ms, period)) {
        msg_scan.scan_time = period * 0.001f;
        msg_scan.time_increment = -msg_scan.scan_time / LIDAR_SCAN_SIZE;
        // 用扫描起点与当前时刻的差值回推 ROS 时间。
        int64_t scan_stamp_ms = rmw_uros_epoch_millis() - (int64_t)(millis() - scan_start_ms);
        if (scan_stamp_ms < 0) scan_stamp_ms = 0;
        msg_scan.header.stamp.sec     = (int32_t)(scan_stamp_ms / 1000);
        msg_scan.header.stamp.nanosec = (uint32_t)((scan_stamp_ms % 1000) * 1000000);

        if (rcl_publish(&pub_scan, &msg_scan, NULL) != RCL_RET_OK)
        {
            ++publishErrors;
        }
    }
}

static void twist_callback(const void *data)
{
    const auto &msg = *static_cast<const geometry_msgs__msg__Twist *>(data);
    probe.received(millis());
    motionRos(msg.linear.x, msg.linear.y, msg.angular.z);
}

static void prepareMessages()
{
    static char frame[] = "odom", base[] = "base_footprint", body[] = "base_link", laser[] = "laser_frame";
    static float ranges[LIDAR_SCAN_SIZE];
    msg_odom.header.frame_id = {frame, sizeof(frame)-1, sizeof(frame)};
    msg_odom.child_frame_id = {base, sizeof(base)-1, sizeof(base)};
    msg_mpu.header.frame_id = {body, sizeof(body)-1, sizeof(body)};
    msg_scan.header.frame_id = {laser, sizeof(laser)-1, sizeof(laser)};
    msg_scan.angle_min = 0;
    msg_scan.angle_increment = 2.f * PI / LIDAR_SCAN_SIZE;
    msg_scan.angle_max = (LIDAR_SCAN_SIZE - 1) * msg_scan.angle_increment;
    msg_scan.range_min = LIDAR_RANGE_MIN_M;
    msg_scan.range_max = LIDAR_RANGE_MAX_M;
    msg_scan.ranges = {ranges, LIDAR_SCAN_SIZE, LIDAR_SCAN_SIZE};
}

static RosUdp udp;

static bool openUdp(uxrCustomTransport *transport)
{
    auto *agent = static_cast<micro_ros_agent_locator *>(transport->args);
    return udp.start(agent->address, agent->port);
}

static bool closeUdp(uxrCustomTransport *) { return udp.stop(); }

static size_t writeUdp(uxrCustomTransport *, const uint8_t *buf, size_t len, uint8_t *error)
{
    size_t n = udp.write(buf, len, error);
    if (*error) ++udpErrors;
    return n;
}

static size_t readUdp(uxrCustomTransport *, uint8_t *buf, size_t len, int timeout, uint8_t *error)
{
    size_t n = udp.read(buf, len, timeout, error);
    if (*error) ++udpErrors;
    return n;
}

static bool transport(const ConfigData &cfg)
{
    static micro_ros_agent_locator locator;
    IPAddress ip;
    if (!ip.fromString(cfg.agent_ip)) {
        String host(cfg.agent_ip);
        if (host.endsWith(".local")) host.remove(host.length() - 6);
        ip = MDNS.queryHost(host.c_str(), 1000);
        if (!ip && !WiFi.hostByName(cfg.agent_ip, ip)) return false;
    }
    if (!ip) return false;
    locator.address = ip;
    locator.port = cfg.agent_port;
    // WiFi 由 setup 建立，避免库的 WiFi.begin 和无限等待。
    return rmw_uros_set_custom_transport(false, &locator, openUdp, closeUdp,
        writeUdp, readUdp) == RMW_RET_OK;
}

static bool session(const char *ns)
{
    support = {};
    node = rcl_get_zero_initialized_node();
    sub_cmd_vel = rcl_get_zero_initialized_subscription();
    pub_odom = pub_mpu = pub_scan = rcl_get_zero_initialized_publisher();
    timer1 = rcl_get_zero_initialized_timer();
    executor = rclc_executor_get_zero_initialized_executor();
    if (rclc_support_init(&support, 0, nullptr, &allocator) != RCL_RET_OK) return false;
    bool established = false;
    const char *reason = "wifi";
    bool n=false, sub=false, o=false, m=false, l=false, t=false, e=false;
    do {
        n = rclc_node_init_default(&node, "xcar_node", ns, &support) == RCL_RET_OK;
        if (!n) break;
        auto qos = rmw_qos_profile_sensor_data;
        qos.depth = 1;
        sub = rclc_subscription_init(&sub_cmd_vel, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs,msg,Twist), "cmd_vel", &qos) == RCL_RET_OK;
        if (!sub) break;
        o = rclc_publisher_init_best_effort(&pub_odom, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs,msg,Odometry), "odom") == RCL_RET_OK;
        m = rclc_publisher_init_best_effort(&pub_mpu, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs,msg,Imu), "imu") == RCL_RET_OK;
        l = rclc_publisher_init_best_effort(&pub_scan, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs,msg,LaserScan), "scan") == RCL_RET_OK;
        if (!o || !m || !l) break;
        t = rclc_timer_init_default(&timer1, &support, RCL_MS_TO_NS(50), timer_callback) == RCL_RET_OK;
        if (!t) break;
        e = rclc_executor_init(&executor, &support.context, 2, &allocator) == RCL_RET_OK;
        if (!e || rclc_executor_add_subscription(&executor, &sub_cmd_vel, &msg_cmd_vel,
            twist_callback, ON_NEW_DATA) != RCL_RET_OK ||
            rclc_executor_add_timer(&executor, &timer1) != RCL_RET_OK) break;
        if (rmw_uros_sync_session(1000) != RMW_RET_OK || !rmw_uros_epoch_synchronized()) break;
        established = true;
        ++sessions;
        lastCallback = millis();
        probe.received(lastCallback);
        connected = true;
        while (WiFi.status() == WL_CONNECTED) {
            auto result = rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
            if (result != RCL_RET_OK && result != RCL_RET_TIMEOUT) {
                reason = "executor";
                break;
            }
            if (probe.due(millis())) {
                if (rmw_uros_ping_agent(80, 1) == RMW_RET_OK) {
                    probe.received(millis());
                } else {
                    ++pingMisses;
                    if (probe.failed(millis())) {
                        reason = "ping";
                        break;
                    }
                }
            }
            delay(1);
        }
    } while (false);
    connected = false;
    motionRosLost();
    if (established) {
        lastLoss = reason;
        Serial.printf("[ROS] lost=%s uptime=%lu ms RSSI=%d heap=%u\n",
                      reason, millis(), (int)WiFi.RSSI(), ESP.getFreeHeap());
    }
    rmw_uros_set_context_entity_destroy_session_timeout(rcl_context_get_rmw_context(&support.context), 0);
    bool clean = true;
    if (e) clean &= rclc_executor_fini(&executor) == RCL_RET_OK;
    if (t) clean &= rcl_timer_fini(&timer1) == RCL_RET_OK;
    if (l) clean &= rcl_publisher_fini(&pub_scan, &node) == RCL_RET_OK;
    if (m) clean &= rcl_publisher_fini(&pub_mpu, &node) == RCL_RET_OK;
    if (o) clean &= rcl_publisher_fini(&pub_odom, &node) == RCL_RET_OK;
    if (sub) clean &= rcl_subscription_fini(&sub_cmd_vel, &node) == RCL_RET_OK;
    if (n) clean &= rcl_node_fini(&node) == RCL_RET_OK;
    clean &= rclc_support_fini(&support) == RCL_RET_OK;
    if (!clean) Serial.println("[ROS] 部分资源释放失败");
    return established;
}

void micro_ros_task(void *arg)
{
    const ConfigData &cfg = *static_cast<const ConfigData *>(arg);
    char ns[18] = {};
    if (cfg.robot_ns[0]) snprintf(ns, sizeof(ns), "/%s", cfg.robot_ns);
    allocator = rcl_get_default_allocator();
    prepareMessages();
    uint32_t wifiRetry = millis();
    for (;;) {
        if (WiFi.getMode() == WIFI_STA && WiFi.status() != WL_CONNECTED && millis() - wifiRetry >= 5000) {
            wifiRetry = millis();
            WiFi.reconnect();
        }
        if (WiFi.status() == WL_CONNECTED && transport(cfg) &&
            rmw_uros_ping_agent(250, 2) == RMW_RET_OK && session(ns)) {
            // 已运行的会话刚断开，立即尝试一次；探测或建连失败仍退避。
            continue;
        }
        delay(1500);
    }
}

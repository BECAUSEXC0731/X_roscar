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
#include "Pid_control.h"
#include "Motor_control.h"
#include "MPU6050.h"
#include "PinConfig.h"
#include "Lidar.h"//雷达驱动
extern odom_t odom;
// 引入microros和wifi相关的库函数------------------------------------------------------------------------
#include "WiFi.h"
#include "rcl/rcl.h"
#include "micro_ros_platformio.h"
#include "rclc/rclc.h"
#include "rclc/executor.h"
#include <geometry_msgs/msg/twist.h> //运动指令的消息接口
#include <sensor_msgs/msg/imu.h>       // MPU姿态的消息接口 (sensor_msgs/Imu)
#include <sensor_msgs/msg/laser_scan.h>// 雷达扫描的消息接口 (sensor_msgs/LaserScan)
#include "nav_msgs/msg/odometry.h"//里程计的消息接口
#include "micro_ros_utilities/string_utilities.h"//引入字符串内存分配初始化工具
#include "ConfigManager.h"//配网管理
#include <ESPmDNS.h>// mDNS 解析上位机主机名

// 声明一些结构体对象
rcl_allocator_t allocator;             // 用于动态内存分配
rclc_support_t support;                // 用于存储时钟
rclc_executor_t executor;              // 执行器，用于管理订阅和计时器的回调执行
rcl_node_t node;                       // 创建单片机上的节点
rcl_subscription_t sub_cmd_vel;        // 创建一个订阅者
geometry_msgs__msg__Twist msg_cmd_vel; // 创建一个消息存放数据
//里程计
rcl_publisher_t pub_odom;              // 创建一个里程计发布者
nav_msgs__msg__Odometry msg_odom;      //存储里程计消息
rcl_timer_t timer1;                    //创建一个定时器
//MPU姿态 (sensor_msgs/Imu)
rcl_publisher_t pub_mpu;               // MPU 姿态发布者
sensor_msgs__msg__Imu msg_mpu;         // IMU 消息（含四元数、角速度、线加速度）
//雷达扫描 (sensor_msgs/LaserScan)
rcl_publisher_t pub_scan;              // 雷达扫描发布者
sensor_msgs__msg__LaserScan msg_scan;  // 雷达扫描消息
// 外部引用：记录最后收到 cmd_vel 的时间戳（由 main.cpp 的 loop 用于控制 STATUS LED）
extern volatile unsigned long lastCmdReceivedMs;

float target_linear = 0;   // mm/s，前进
float target_lateral = 0;  // mm/s，左移（麦轮有效，差速忽略）
float target_angular = 0;  // rad/s


// 定时器回调函数
void timer_callback(rcl_timer_t *timer1, int64_t last_call_time)
{ //完成里程计的发布
    // cmd_vel 看门狗：500ms 没收到新命令就停车。
    // 否则上位机/agent/WiFi 崩溃时，PID 会一直保持最后一次目标速度。
    if (millis() - lastCmdReceivedMs > 500)
    {
        target_linear  = 0;
        target_lateral = 0;
        target_angular = 0;
        for (int i = 0; i < WHEEL_NUM; i++)
        {
            run[i].Pid_setgoal(i + 1, 0);
        }
    }

    // 原始 MPU yaw 在背装/安装方向下左转为负；固件内部航向融合需要与
    // 轮速角速度同号（左转为正），这里取反后再融合。
    // 发布的 /imu 仍保持原始符号，由上位机 imu_repub 的 mirror_mounting 处理。
    odom_update(-getMPUYaw(), MPU6050_IsReady());
    const int64_t odom_stamp_ms = rmw_uros_epoch_millis();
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
        Serial.println("odom publish failed");
    }

    // ── 发布 MPU 姿态 (sensor_msgs/Imu) ──────────────────
    {
        // 时间戳：用 mpu.update() 的采样时刻，而不是发布时刻。
        // 发布定时器 50ms，OLED/Serial/UDP 还可能再拖几十 ms；
        // 用发布时刻会把角速度标晚，EKF 在高转速下直接产生 ω×Δt 的航向误差。
        uint32_t mpu_sample_ms = MPU6050_LastSampleMs();
        int64_t mpu_stamp_ms = odom_stamp_ms;
        if (mpu_sample_ms != 0) {
            mpu_stamp_ms -= (int64_t)(millis() - mpu_sample_ms);
            if (mpu_stamp_ms < 0) mpu_stamp_ms = 0;
        }
        msg_mpu.header.stamp.sec = static_cast<int32_t>(mpu_stamp_ms / 1000);
        msg_mpu.header.stamp.nanosec = static_cast<uint32_t>(mpu_stamp_ms % 1000) * 1e6;

        // 获取欧拉角（度）
        float pitch = getMPUPitch();  // 绕 Y 轴
        float roll  = getMPURoll();   // 绕 X 轴
        float yaw   = getMPUYaw();    // 绕 Z 轴

        // 度 → 弧度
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
        msg_mpu.angular_velocity.x = getMPUGyroX() * d2r;
        msg_mpu.angular_velocity.y = getMPUGyroY() * d2r;
        msg_mpu.angular_velocity.z = getMPUGyroZ() * d2r;

        // 线加速度（加速度计，g → m/s²）
        msg_mpu.linear_acceleration.x = getMPUAccelX() * 9.81f;
        msg_mpu.linear_acceleration.y = getMPUAccelY() * 9.81f;
        msg_mpu.linear_acceleration.z = getMPUAccelZ() * 9.81f;

        if (rcl_publish(&pub_mpu, &msg_mpu, NULL) != RCL_RET_OK)
        {
            Serial.println("mpu imu publish failed");
        }
    }

    // ── 发布雷达扫描 (sensor_msgs/LaserScan) ──────────────
    if (Lidar_isScanReady())
    {
        uint32_t scan_start_ms = 0;
        Lidar_getScan(msg_scan.ranges.data, &scan_start_ms);

        // 用「采集时刻」而不是「发布时刻」打时间戳：
        // scan_start_ms 是这一圈开始时的 millis()，反推出它对应的 epoch 时间。
        // 发布定时器 50ms、扫描 200ms，用发布时刻会让点云和位姿最多差 ~250ms
        int64_t scan_stamp_ms = rmw_uros_epoch_millis() - (int64_t)(millis() - scan_start_ms);
        if (scan_stamp_ms < 0) scan_stamp_ms = 0;
        msg_scan.header.stamp.sec     = (int32_t)(scan_stamp_ms / 1000);
        msg_scan.header.stamp.nanosec = (uint32_t)((scan_stamp_ms % 1000) * 1000000);

        if (rcl_publish(&pub_scan, &msg_scan, NULL) != RCL_RET_OK)
        {
            Serial.println("scan publish failed");
        }
    }
}



// 统一的下发速度入口：ROS cmd_vel 与 Web 控制页共用
void Robot_ApplyVelocity(float linear_x, float linear_y, float angular_z)
{
    // 点亮 STATUS 指示灯（main loop 会在超时后熄灭）并刷新看门狗时间戳
    digitalWrite(STUTS, HIGH);
    lastCmdReceivedMs = millis();

    target_angular = angular_z;
    // 将 m/s 换算成 mm/s（Velocity[] 的单位就是 mm/s）
    target_linear  = linear_x * 1000.0f;
    target_lateral = linear_y * 1000.0f;

    // 运动学逆解：底盘速度 → 四个轮的轮速目标
    float wheel_target[WHEEL_NUM] = {0};
    Kinematics_inverse(target_linear, target_lateral, target_angular, wheel_target);

    if (fabs(target_linear) < 0.1 && fabs(target_lateral) < 0.1 && fabs(target_angular) < 0.01)
    { // 收到停止指令
        for (int i = 0; i < WHEEL_NUM; i++)
        {
            run[i].Pid_setgoal(i + 1, 0);
        }
    }
    else
    {
        for (int i = 0; i < WHEEL_NUM; i++)
        {
            run[i].Pid_setgoal(i + 1, wheel_target[i]);
        }
    }
}

void Robot_Stop()
{
    Robot_ApplyVelocity(0.0f, 0.0f, 0.0f);
}

// 话题收到数据的回调函数
void twist_callback(const void *msg_in)
{
    // 不在每帧 cmd_vel 里 Serial.println：USB CDC 可能阻塞，拖慢 micro-ROS 50ms 定时器。
    const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msg_in;
    Robot_ApplyVelocity(msg->linear.x, msg->linear.y, msg->angular.z);
}

void micro_ros_task(void *arg)
{
    // 1. 等待 WiFi（main.cpp 已发起连接，这里只需等待）
    Serial.println("Waiting for WiFi...");
    while (WiFi.status() != WL_CONNECTED)
    {
        delay(500);
        Serial.print(".");
        if (millis() > 15000)
        {
            Serial.println("\nWiFi timeout!");
            vTaskDelete(NULL);
        }
    }
    Serial.println("\nWiFi connected: " + WiFi.localIP().toString());

    // 2. 从配置读取 Agent 地址（IPv4 或 mDNS 主机名），设置 transport
    ConfigData cfg = configManager.getConfig();
    IPAddress agent_ip;
    uint16_t agent_port = cfg.agent_port ? cfg.agent_port : 8888;

    // 机器人命名空间：diff / mecanum；空字符串表示根命名空间（单机兼容）
    char node_namespace[18] = "";
    if (cfg.robot_ns[0] != '\0')
    {
        snprintf(node_namespace, sizeof(node_namespace), "/%s", cfg.robot_ns);
    }

    // 解析 Agent 地址：先按 IPv4 解析；否则用 mDNS 查询主机名（可带/不带 .local）
    bool resolved = agent_ip.fromString(cfg.agent_ip);
    if (!resolved)
    {
        String host = String(cfg.agent_ip);
        host.trim();
        String mdnsHost = host;
        if (mdnsHost.endsWith(".local")) {
            mdnsHost = mdnsHost.substring(0, mdnsHost.length() - 6);
        }
        for (int attempt = 0; attempt < 6 && !resolved; attempt++)
        {
            if (mdnsHost.length() > 0)
            {
                IPAddress r = MDNS.queryHost(mdnsHost.c_str(), 3000);
                if (r != IPAddress(0, 0, 0, 0))
                {
                    agent_ip = r;
                    resolved = true;
                    break;
                }
            }
            if (WiFi.hostByName(host.c_str(), agent_ip) && agent_ip != IPAddress(0, 0, 0, 0))
            {
                resolved = true;
                break;
            }
            Serial.printf("[micro-ROS] 解析主机名 \"%s\" 失败，重试 %d/6...\n",
                          cfg.agent_ip, attempt + 1);
            delay(1000);
        }
    }

    if (resolved)
    {
        Serial.printf("[micro-ROS] Agent: %s -> %s:%u\n",
                      cfg.agent_ip, agent_ip.toString().c_str(), agent_port);
    }
    else
    {
        // ⚠️ 解析失败时回退到默认值（防止 NVS 里存了损坏的地址导致连不上）
        Serial.printf("[micro-ROS] ⚠️ 无法解析 Agent 地址 \"%s\"，回退到默认 10.109.159.51\n",
                      cfg.agent_ip);
        agent_ip.fromString("10.109.159.51");
    }
    set_microros_wifi_transports(cfg.ssid, cfg.password, agent_ip, agent_port);
    delay(2000); // ⚠️ 关键：给 transport 充分时间初始化

    // 3. 初始化 micro-ROS（带错误检查！）
    allocator = rcl_get_default_allocator();

    rcl_ret_t ret = rclc_support_init(&support, 0, NULL, &allocator);
    if (ret != RCL_RET_OK)
    {
        Serial.println("rclc_support_init failed!");
        vTaskDelete(NULL);
    }

    ret = rclc_node_init_default(&node, "xcar_node", node_namespace, &support);
    if (ret != RCL_RET_OK)
    {
        Serial.println("rclc_node_init_default failed!");
        vTaskDelete(NULL);
    }

    ret = rclc_subscription_init_best_effort(
        &sub_cmd_vel,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "cmd_vel");
    if (ret != RCL_RET_OK)
    {
        Serial.println("subscription init failed!");
        vTaskDelete(NULL);
    }

    ret = rclc_executor_init(&executor, &support.context, 2, &allocator);//-----------------------------------------------------------------------------
    if (ret != RCL_RET_OK)
    {
        Serial.println("executor init failed!");
        vTaskDelete(NULL);
    }

    ret = rclc_executor_add_subscription(&executor, &sub_cmd_vel, &msg_cmd_vel, &twist_callback, ON_NEW_DATA);
    if (ret != RCL_RET_OK)
    {
        Serial.println("add subscription failed!");
        vTaskDelete(NULL);
    }
    //初始化msg
    msg_odom.header.frame_id = micro_ros_string_utilities_set(msg_odom.header.frame_id,"odom");
    msg_odom.child_frame_id = micro_ros_string_utilities_set(msg_odom.child_frame_id,"base_footprint");
    //初始化odom发布着和定时器
    rclc_publisher_init_best_effort(&pub_odom, &node,ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),"odom");

    //初始化MPU姿态发布者 (sensor_msgs/Imu)
    msg_mpu.header.frame_id = micro_ros_string_utilities_set(msg_mpu.header.frame_id, "base_link");
    rclc_publisher_init_best_effort(
        &pub_mpu, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
        "imu");

    //初始化雷达扫描发布者 (sensor_msgs/LaserScan)
    msg_scan.header.frame_id = micro_ros_string_utilities_set(msg_scan.header.frame_id, "laser_frame");
    msg_scan.angle_min = 0.0f;
    msg_scan.angle_increment = (2.0f * PI) / LIDAR_SCAN_SIZE;
    // angle_max 应为「最后一个点的角度」= angle_min + (N-1)*increment；
    // 写成 2π 会隐含 N+1 个点，按 (max-min)/increment+1 算点数的消费者会错位
    msg_scan.angle_max = 2.0f * PI - msg_scan.angle_increment;
    // 数组按 angle 升序排列，但 parsePacket 用 index_angle = 2π - angle 写入，
    // 索引增大对应采样时间更早；按 ROS 约定 time_increment 必须为负。
    msg_scan.time_increment = -(1.0f / 5.0f) / LIDAR_SCAN_SIZE; // 5Hz
    msg_scan.scan_time = 1.0f / 5.0f;
    msg_scan.range_min = LIDAR_RANGE_MIN_M;   // 与解析阶段的有效量程窗口保持一致
    msg_scan.range_max = LIDAR_RANGE_MAX_M;

    // 为 ranges 动态数组分配内存 (LIDAR_SCAN_SIZE 个 float)
    msg_scan.ranges.data = (float *)malloc(sizeof(float) * LIDAR_SCAN_SIZE);
    msg_scan.ranges.capacity = LIDAR_SCAN_SIZE;
    msg_scan.ranges.size = LIDAR_SCAN_SIZE;
    for (int i = 0; i < LIDAR_SCAN_SIZE; i++) msg_scan.ranges.data[i] = INFINITY;

    rclc_publisher_init_best_effort(
        &pub_scan, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan),
        "scan");

    //每间隔50ms调用一次回调函数
    rclc_timer_init_default(&timer1, &support, RCL_MS_TO_NS(50), timer_callback);
    rclc_executor_add_timer(&executor, &timer1);
    //同步时间
    while (!rmw_uros_epoch_synchronized() )
    {
        rmw_uros_sync_session(1000);
        delay(10);
    }
    
    Serial.println("✅ micro-ROS node 'node' ready!");
    // 4. 主循环
    while (true)
    {
        // 缩短单次阻塞：原来最多 100ms + 10ms，会把 50ms 的 odom/imu 定时器
        // 拖到 110ms；改为 10ms + 1ms，让发布节奏更接近 20Hz。
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    vTaskDelete(NULL);
}
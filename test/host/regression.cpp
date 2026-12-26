// 同一翻译单元内调用真实控制周期和雷达收圈逻辑，仅替换硬件访问。
#include "Pid.cpp"
#include "Pid_control.cpp"
#include "Motor_control.cpp"
#include "newencoder.cpp"
#include "Kinematics.cpp"
#include "Motion.cpp"
#include "AgentProbe.h"
#include "Lidar.cpp"
#include "SelfCheck.cpp"
#include "OledDisplay.cpp"

My_motor my_motor[4];
bool MPU6050_IsReady() { return false; }

static void tick(int n = 1)
{
    while (n--) { nowMs += 20; cycle(); }
}

static void stopped()
{
    for (int v : duty) assert(!v);
}

static void driveTest()
{
    ConfigData cfg{};
    for (int i = 0; i < 4; ++i) {
        cfg.pid_kp[i] = 0.28f;
        cfg.pid_ki[i] = 0.10f;
        cfg.pid_kd[i] = 0.01f;
    }
    assert(!runSelfCheck(false));
    assert(motionStart(cfg));
    for (int n : writes) assert(n == 1);
    cycle();
    Kinematics_SetConfig({KIN_MECANUM,165,140,1});
    motionRos(.1f,-.1f,0);
    for (int i=0; i<10; ++i) {
        tick();
        assert(duty[0] && !duty[1] && duty[2] && !duty[3]);
    }
    motionRos(.2f,0,0);
    tick(10);
    for (int v : duty) assert(v == 255);
    motionStop(true);
    stopped();
    assert(!motionSwitch(DriveMode::Manual, state.epoch));
    motionEndMaintenance();
    for (int i=0; i<100; ++i) {
        motionRos(.2f,0,0);
        tick();
        stopped();
    }
    assert(!motionSwitch(DriveMode::Auto,state.epoch));
    assert(motionSwitch(DriveMode::Manual,state.epoch));
    uint32_t epoch = state.epoch;
    assert(motionWeb(.2f,0,0,epoch,1,1));
    assert(!motionWeb(.2f,0,0,epoch,1,1));
    assert(!motionWeb(.2f,0,0,epoch,2,2));
    assert(!motionSwitch(DriveMode::Auto,epoch));
    motionRos(-.2f,0,0);
    tick();
    assert(state.target[0] == 200 && duty[0] > 0);
    assert(motionWeb(0,0,0,epoch,1,3));
    assert(!motionWeb(.2f,0,0,epoch,1,2));
    tick(10);
    stopped();
    assert(motionSwitch(DriveMode::Auto,state.epoch));
    motionRos(NAN,0,0);
    tick();
    stopped();
    motionRos(1.5f,1.5f,0);
    assert(state.target[1] == 1500);
    tick(39);
    assert(duty[1]);
    motionRos(INFINITY,0,0);
    tick();
    stopped();
    motionRos(.2f,0,0);
    tick();
    motionRosLost();
    stopped();
    nowMs = UINT32_MAX - 300;
    motionRos(.2f,0,0);
    tick(39);
    assert(duty[0]);
    tick();
    assert(state.leaseStops == 2);
    stopped();
    Encoder_SetMmPerTick(.28f);
    for (auto &e : encoders) e.count += 100;
    tick();
    assert(fabsf(motionState().odom.x - .028f) < 1e-6f);
}

static void lidarTest()
{
    float ranges[LIDAR_SCAN_SIZE];
    uint32_t start, duration;
    for (float r : {1.f,3.5f,3.6f,4.f,8.f}) {
        std::fill_n(scan_ranges_, LIDAR_SCAN_SIZE, r);
        scan_start_ms_ = nowMs;
        nowMs += 200;
        finishScan();
        assert(Lidar_getScan(ranges, start, duration));
        assert(duration == 200 && start == nowMs - 200);
        for (float v : ranges) assert(v == r);
        assert(!Lidar_getScan(ranges, start, duration));
    }
    std::fill_n(scan_ranges_, LIDAR_SCAN_SIZE, INFINITY);
    for (int i=0; i<12; ++i) scan_ranges_[i*15] = 5;
    finishScan();
    assert(!Lidar_getScan(ranges,start,duration));
    nowMs += 1001;
    assert(!lidarFresh());
}

static void oledTest()
{
    const float wheels[4] = {};
    assert(oledDisplay.begin());
    for (uint8_t page = 0; page < 8; ++page) {
        nowMs = 500 + page * 10;
        Wire.packets.clear();
        oledDisplay.updateDisplay(wheels, 0);
        assert(Wire.packets.size() == 3);
        const std::vector<uint8_t> command{0, 0x22, page, page, 0x21, 0, 127};
        assert(Wire.packets[0] == command);
        for (int i = 0; i < 2; ++i) {
            const auto &data = Wire.packets[1 + i];
            assert(data.size() == 65 && data[0] == 0x40);
            for (int j = 1; j <= 64; ++j) assert(data[j] == page * 2 + i);
        }
    }
    Wire.packets.clear();
    nowMs = 999;
    oledDisplay.updateDisplay(wheels, 0);
    assert(Wire.packets.empty());
    Wire.fail = true;
    nowMs = 1000;
    oledDisplay.updateDisplay(wheels, 0);
    Wire.fail = false;
    nowMs = 1010;
    oledDisplay.updateDisplay(wheels, 0);
    assert(Wire.packets.size() == 1);
    nowMs = 1500;
    oledDisplay.updateDisplay(wheels, 0);
    assert(Wire.packets.size() == 4 && Wire.packets[1][2] == 0);
}

int main()
{
    AgentProbe probe;
    probe.received(UINT32_MAX - 300);
    assert(!probe.due(698) && probe.due(699));
    assert(!probe.failed(699));
    probe.received(800);
    assert(!probe.due(1799) && probe.due(1800));
    assert(!probe.failed(1800) && probe.failed(2800));
    driveTest();
    lidarTest();
    oledTest();
    for (uint8_t type : {KIN_DIFF,KIN_MECANUM}) {
        Kinematics_SetConfig({type,165,140,1.1f});
        for (int i=-5; i<=5; ++i) for (int j=-5; j<=5; ++j) for (int k=-5; k<=5; ++k) {
            float w[4], x,y,z;
            Kinematics_inverse(100*i,100*j,.3f*k,w);
            Kinematics_forward(w,&x,&y,&z);
            assert(fabsf(x-100*i)<.001f && fabsf(y-type*100*j)<.001f && fabsf(z-.3f*k)<.0001f);
        }
    }
    puts("PASS: drive, watchdog, modes, encoder odometry, lidar, OLED pages, 2662 kinematic cases");
}

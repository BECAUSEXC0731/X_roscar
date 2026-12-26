#pragma once
enum class puType { up };
struct ESP32Encoder {
    static puType useInternalWeakPullResistors;
    long count = 0;
    long getCount() { return count; }
    void attachHalfQuad(int,int) {}
    void setFilter(int) {}
    bool isAttached() { return true; }
};
puType ESP32Encoder::useInternalWeakPullResistors;

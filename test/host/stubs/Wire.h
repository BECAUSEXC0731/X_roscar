#pragma once
#include <vector>

struct TwoWire {
    std::vector<std::vector<uint8_t>> packets;
    bool fail = false;
    void setClock(unsigned long) {}
    void beginTransmission(uint8_t address) {
        assert(address == 0x3c);
        packets.emplace_back();
    }
    size_t write(uint8_t byte) { packets.back().push_back(byte); return 1; }
    size_t write(const uint8_t *data, size_t count) {
        packets.back().insert(packets.back().end(), data, data + count);
        return count;
    }
    int endTransmission() { return fail ? 2 : 0; }
} Wire;

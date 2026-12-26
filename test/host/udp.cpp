#include <initializer_list>
#include "RosUdp.h"
#include <cassert>
#include <cstdio>
#include <cstring>

int main()
{
    int agent = socket(AF_INET, SOCK_DGRAM, 0);
    assert(agent >= 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    socklen_t size = sizeof(addr);
    assert(bind(agent, reinterpret_cast<sockaddr *>(&addr), size) == 0);
    assert(getsockname(agent, reinterpret_cast<sockaddr *>(&addr), &size) == 0);

    RosUdp udp;
    uint8_t sent[2048], received[2048], error = 1;
    for (size_t i = 0; i < sizeof(sent); ++i) sent[i] = i % 251;
    for (int i = 0; i < 20; ++i) {
        assert(udp.start(addr.sin_addr.s_addr, ntohs(addr.sin_port)));
        assert(!udp.read(received, sizeof(received), 1, &error) && !error);
        assert(udp.write(sent, sizeof(sent), &error) == sizeof(sent) && !error);
        sockaddr_in client{};
        auto peer = reinterpret_cast<sockaddr *>(&client);
        pollfd pfd{agent, POLLIN, 0};
        assert(poll(&pfd, 1, 500) == 1);
        assert(recvfrom(agent, received, sizeof(received), 0, peer, &size) == sizeof(sent));
        assert(!memcmp(sent, received, sizeof(sent)));
        for (int timeout : {0, 100}) {
            assert(sendto(agent, sent, sizeof(sent), 0, peer, size) == sizeof(sent));
            memset(received, 0, sizeof(received));
            assert(udp.read(received, sizeof(received), timeout, &error) == sizeof(sent) && !error);
            assert(!memcmp(sent, received, sizeof(sent)));
        }
        assert(udp.stop() && udp.stop());
        assert(!udp.read(received, sizeof(received), 0, &error) && error);
    }
    close(agent);
    puts("PASS: UDP loopback, 2048-byte datagrams, timeout, reopen");
}

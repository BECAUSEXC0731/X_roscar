#pragma once

#include <stdint.h>
#include <errno.h>
#include <unistd.h>
#ifdef ESP32
#include <lwip/sockets.h>
#else
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#endif

// 由同一个 micro-ROS 任务串行打开、使用、关闭。每条 XRCE 消息对应一个 UDP 数据报。
class RosUdp {
    int fd = -1;
public:
    RosUdp() = default;
    RosUdp(const RosUdp &) = delete;
    RosUdp &operator=(const RosUdp &) = delete;
    ~RosUdp() { stop(); }

    bool start(uint32_t networkAddress, uint16_t port) {
        stop();
        fd = socket(AF_INET, SOCK_DGRAM, 0);
        if (fd < 0) return false;
        sockaddr_in peer{};
        peer.sin_family = AF_INET;
        peer.sin_addr.s_addr = networkAddress;
        peer.sin_port = htons(port);
        // UDP connect 只指定收发对端；使用临时本地端口，避免接收旧会话的延迟包。
        if (connect(fd, reinterpret_cast<sockaddr *>(&peer), sizeof(peer)) == 0) return true;
        stop();
        return false;
    }

    bool stop() {
        const int old = fd;
        fd = -1;
        return old < 0 || close(old) == 0;
    }

    size_t write(const uint8_t *buf, size_t len, uint8_t *error) {
        const ssize_t sent = send(fd, buf, len, MSG_DONTWAIT);
        *error = sent < 0 || static_cast<size_t>(sent) != len;
        return *error ? 0 : len;
    }

    size_t read(uint8_t *buf, size_t len, int timeoutMs, uint8_t *error) {
        *error = 0;
        if (fd < 0) {
            *error = 1;
            return 0;
        }
        // 有等待预算时睡到数据到达；零超时也读取已经排队的数据。
        if (timeoutMs > 0) {
            pollfd pfd{fd, POLLIN, 0};
            const int ready = poll(&pfd, 1, timeoutMs);
            if (ready <= 0) {
                *error = ready < 0;
                return 0;
            }
        }
        const ssize_t n = recv(fd, buf, len, MSG_DONTWAIT);
        if (n >= 0) return static_cast<size_t>(n);
        *error = errno != EAGAIN && errno != EWOULDBLOCK;
        return 0;
    }
};

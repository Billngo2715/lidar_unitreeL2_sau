#pragma once
#include <cstddef>
#include <cstdint>
#include <string>

/**
 * Thin POSIX UDP receive socket.
 * Call open() once, then recv() in a loop from one thread.
 */
class UdpSocket
{
public:
    UdpSocket();
    ~UdpSocket();
    // Bind to local_ip:local_port. timeout_ms = SO_RCVTIMEO (0 = block).
    bool open(const std::string & local_ip, uint16_t local_port,
              int timeout_ms = 500);
    void close();
    // Returns bytes received, 0 on timeout, -1 on hard error.
    int recv(uint8_t * buf, std::size_t len);
    bool is_open() const { return fd_ >= 0; }
private:
    int fd_{ -1 };
};
#include "udp_socket.h"
#include <arpa/inet.h>
#include <errno.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

UdpSocket::UdpSocket() : fd_(-1) {}

UdpSocket::~UdpSocket() { close(); }

bool UdpSocket::open(const std::string & local_ip, uint16_t local_port,
                     int timeout_ms)
{
    fd_ = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (fd_ < 0) return false;

    int opt = 1;
    ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    // Receive timeout so the loop can wake up and check the stop flag
    if (timeout_ms > 0) {
        struct timeval tv;
        tv.tv_sec  = timeout_ms / 1000;
        tv.tv_usec = (timeout_ms % 1000) * 1000;
        ::setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    }

    // Large kernel receive buffer to absorb bursts
    int rcvbuf = 8 * 1024 * 1024;
    ::setsockopt(fd_, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

    struct sockaddr_in addr{};
    addr.sin_family      = AF_INET;
    addr.sin_port        = htons(local_port);
    addr.sin_addr.s_addr = ::inet_addr(local_ip.c_str());

    if (::bind(fd_, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
        ::close(fd_);
        fd_ = -1;
        return false;
    }
    return true;
}

int UdpSocket::recv(uint8_t * buf, std::size_t len)
{
    if (fd_ < 0) return -1;
    ssize_t n = ::recvfrom(fd_, buf, len, 0, nullptr, nullptr);
    if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) return 0;
        return -1;
    }
    return static_cast<int>(n);
}

void UdpSocket::close()
{
    if (fd_ >= 0) { ::close(fd_); fd_ = -1; }
}
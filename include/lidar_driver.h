#pragma once
#include "udp_socket.h"
#include "lidar_packet.h"

#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <thread>

using PointCloudCallback = std::function<void(const LidarPointDataPacket &)>;

/**
 * Receives UDP datagrams and dispatches:
 *   type 102 (1044 bytes) → PointCloudCallback   (3D scan line)
 *
 * All other sizes/types are silently discarded.
 * Runs a single background thread. Thread-safe start/stop.
 */
class LidarDriver
{
public:
    LidarDriver() = default;
    ~LidarDriver();

    void set_network        (const std::string & local_ip, uint16_t local_port);
    void set_callback       (PointCloudCallback   cb);   // 3D

    bool start();
    void stop();

    bool     is_running()       const { return running_.load(); }
    uint64_t packets_received() const { return pkt_recv_.load(); }
    uint64_t packets_dropped()  const { return pkt_drop_.load(); }

private:
    void recv_loop();

    std::string local_ip_   {"192.168.1.2"};
    uint16_t    local_port_ {6201};

    UdpSocket            socket_;
    std::thread          recv_thread_;
    std::atomic<bool>    running_{false};

    PointCloudCallback   callback_3d_;

    std::atomic<uint64_t> pkt_recv_{0};
    std::atomic<uint64_t> pkt_drop_{0};
};

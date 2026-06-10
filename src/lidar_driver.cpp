#include "lidar_driver.h"
#include <cstring>
#include <cstdio>

LidarDriver::~LidarDriver() { stop(); }

void LidarDriver::set_network(const std::string & local_ip, uint16_t local_port)
{
    local_ip_   = local_ip;
    local_port_ = local_port;
}

void LidarDriver::set_callback(PointCloudCallback cb)   { callback_3d_ = std::move(cb); }

bool LidarDriver::start()
{
    if (running_.load()) return true;

    if (!socket_.open(local_ip_, local_port_, 500)) {
        std::fprintf(stderr, "[LidarDriver] Cannot bind UDP socket %s:%u\n",
                     local_ip_.c_str(), local_port_);
        return false;
    }

    running_ = true;
    recv_thread_ = std::thread(&LidarDriver::recv_loop, this);
    std::printf("[LidarDriver] Listening on %s:%u\n",
                local_ip_.c_str(), local_port_);
    return true;
}

void LidarDriver::stop()
{
    if (!running_.exchange(false)) return;
    if (recv_thread_.joinable()) recv_thread_.join();
    socket_.close();
    std::printf("[LidarDriver] Stopped. recv=%lu drop=%lu\n",
                pkt_recv_.load(), pkt_drop_.load());
}

// ---------------------------------------------------------------------------
// Receive loop
// ---------------------------------------------------------------------------
void LidarDriver::recv_loop()
{
    // Buffer large enough for one 3D packet.
    static uint8_t buf[POINT_DATA_PACKET_SIZE];

    while (running_.load()) {
        int n = socket_.recv(buf, sizeof(buf));

        if (n == 0) continue;   // timeout
        if (n <  0) continue;   // error

        // Must have at least a FrameHeader to read packet_type
        if (n < static_cast<int>(sizeof(FrameHeader))) {
            ++pkt_drop_;
            continue;
        }

        // Check header magic bytes
        if (buf[0] != FRAME_HEADER_0 || buf[1] != FRAME_HEADER_1 ||
            buf[2] != FRAME_HEADER_2 || buf[3] != FRAME_HEADER_3) {
            ++pkt_drop_;
            continue;
        }

        // Read packet type (little-endian uint32 at offset 4)
        uint32_t ptype = 0;
        std::memcpy(&ptype, buf + 4, sizeof(ptype));

        // ── 3D packet (type 102, 1044 bytes) ────────────────────────────────
        if (ptype == PKT_TYPE_POINT_DATA) {
            if (n != static_cast<int>(POINT_DATA_PACKET_SIZE)) {
                ++pkt_drop_;
                continue;
            }
            // Check tail
            if (buf[n-2] != FRAME_TAIL_0 || buf[n-1] != FRAME_TAIL_1) {
                ++pkt_drop_;
                continue;
            }
            ++pkt_recv_;
            if (callback_3d_) {
                LidarPointDataPacket pkt;
                std::memcpy(&pkt, buf, sizeof(pkt));
                callback_3d_(pkt);
            }
            continue;
        }

        // Unknown type — discard
        ++pkt_drop_;
    }
}

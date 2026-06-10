#pragma once
#include <cstdint>

// ---------------------------------------------------------------------------
// Frame markers
// ---------------------------------------------------------------------------
static constexpr uint8_t  FRAME_HEADER_0 = 0x55;
static constexpr uint8_t  FRAME_HEADER_1 = 0xAA;
static constexpr uint8_t  FRAME_HEADER_2 = 0x05;
static constexpr uint8_t  FRAME_HEADER_3 = 0x0A;
static constexpr uint8_t  FRAME_TAIL_0   = 0x00;
static constexpr uint8_t  FRAME_TAIL_1   = 0xFF;

// Packet type IDs
static constexpr uint32_t PKT_TYPE_POINT_DATA    = 102u;  // 3D scan line

// On-wire sizes (verified by sizeof + static_assert)
static constexpr uint32_t POINT_DATA_PACKET_SIZE    = 1044u;

static constexpr uint32_t POINT_DATA_MAX_POINTS    = 300u;

// ---------------------------------------------------------------------------
// POD structs
// ---------------------------------------------------------------------------
#pragma pack(push, 1)

struct FrameHeader {
    uint8_t  header[4];
    uint32_t packet_type;
    uint32_t packet_size;
};
static_assert(sizeof(FrameHeader) == 12);

struct FrameTail {
    uint32_t crc32;
    uint32_t msg_type_check;
    uint8_t  reserve[2];
    uint8_t  tail[2];
};
static_assert(sizeof(FrameTail) == 12);

struct TimeStamp {
    uint32_t sec;
    uint32_t nsec;
};
static_assert(sizeof(TimeStamp) == 8);

struct DataInfo {
    uint32_t  seq;
    uint32_t  payload_size;
    TimeStamp stamp;
};
static_assert(sizeof(DataInfo) == 16);

struct LidarInsideState {
    uint32_t sys_rotation_period;
    uint32_t com_rotation_period;
    float    dirty_index;
    float    packet_lost_up;
    float    packet_lost_down;
    float    apd_temperature;
    float    apd_voltage;
    float    laser_voltage;
    float    imu_temperature;
};
static_assert(sizeof(LidarInsideState) == 36);

struct LidarCalibParam {
    float a_axis_dist;
    float b_axis_dist;
    float theta_angle_bias;
    float alpha_angle_bias;
    float beta_angle;
    float xi_angle;
    float range_bias;
    float range_scale;
};
static_assert(sizeof(LidarCalibParam) == 32);

// ── 3D packet (type 102, 1044 bytes total) ──────────────────────────────────
struct LidarPointData {
    DataInfo          info;                    // 16
    LidarInsideState  state;                   // 36
    LidarCalibParam   param;                   // 32
    float    com_horizontal_angle_start;       // azimuth of this line [rad]
    float    com_horizontal_angle_step;        // azimuth step between packets [rad]
    float    scan_period;                      // [s]
    float    range_min;                        // [m]
    float    range_max;                        // [m]
    float    angle_min;                        // first vertical angle [rad]
    float    angle_increment;                  // vertical angle step [rad]
    float    time_increment;                   // time between beams [s]
    uint32_t point_num;                        // valid points (<= 300)
    uint16_t ranges[300];                      // distance [mm], 0 = invalid
    uint8_t  intensities[300];                 // reflectivity [0-255]
};
static_assert(sizeof(LidarPointData) == 1020);

struct LidarPointDataPacket {
    FrameHeader    header;   // 12
    LidarPointData data;     // 1020
    FrameTail      tail;     // 12
};
static_assert(sizeof(LidarPointDataPacket) == 1044);

#pragma pack(pop)

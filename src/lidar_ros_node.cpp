#include "lidar_ros_node.h"
#include <sensor_msgs/msg/point_field.hpp>
#include <cmath>
#include <cstring>

static constexpr uint32_t POINT_STEP = 16u;  // x+y+z+intensity = 4×4 bytes

// ---------------------------------------------------------------------------
LidarRosNode::LidarRosNode(const rclcpp::NodeOptions & opts)
: rclcpp::Node("lidar_unitree_l2", opts)
{
    declare_parameters();
    start_driver();

    stats_timer_ = create_wall_timer(std::chrono::seconds(5), [this]() {
        RCLCPP_INFO(get_logger(), "[stats] recv=%lu  drop=%lu",
            driver_->packets_received(), driver_->packets_dropped());
    });
}

LidarRosNode::~LidarRosNode()
{
    if (driver_) driver_->stop();
}

// ---------------------------------------------------------------------------
void LidarRosNode::declare_parameters()
{
    declare_parameter<std::string>("local_ip",       "192.168.1.2");
    declare_parameter<int>        ("local_port",     6201);
    declare_parameter<std::string>("frame_id",       "unilidar_lidar");
    declare_parameter<std::string>("cloud_topic",    "unilidar/cloud");
}

// ---------------------------------------------------------------------------
void LidarRosNode::start_driver()
{
    const auto local_ip       = get_parameter("local_ip").as_string();
    const auto local_port     = static_cast<uint16_t>(get_parameter("local_port").as_int());
    const auto cloud_topic    = get_parameter("cloud_topic").as_string();
    frame_id_ = get_parameter("frame_id").as_string();

    RCLCPP_INFO(get_logger(),
        "Binding %s:%u  topic=%s  frame=%s",
        local_ip.c_str(), local_port, cloud_topic.c_str(), frame_id_.c_str());

    accum_.reserve(300 * 400);  // pre-alloc ~1 full rotation

    auto qos = rclcpp::QoS(rclcpp::KeepLast(5)).best_effort();
    pub_3d_ = create_publisher<sensor_msgs::msg::PointCloud2>(cloud_topic,    qos);

    driver_ = std::make_unique<LidarDriver>();
    driver_->set_network(local_ip, local_port);
    driver_->set_callback([this](const LidarPointDataPacket & pkt) {
        on_packet_3d(pkt);
    });

    if (!driver_->start()) {
        RCLCPP_ERROR(get_logger(), "Failed to open UDP socket — check IP/port");
    } else {
        RCLCPP_INFO(get_logger(), "LiDAR driver started");
    }
}

// ---------------------------------------------------------------------------
// Publish accumulated points as one PointCloud2 message
// ---------------------------------------------------------------------------
void LidarRosNode::publish_accumulated(uint32_t stamp_sec, uint32_t stamp_nsec)
{
    if (accum_.empty()) return;

    const uint32_t total = static_cast<uint32_t>(accum_.size());

    sensor_msgs::msg::PointCloud2 msg;
    msg.header.frame_id      = frame_id_;
    msg.header.stamp.sec     = static_cast<int32_t>(stamp_sec);
    msg.header.stamp.nanosec = stamp_nsec;
    msg.height       = 1;
    msg.width        = total;
    msg.is_dense     = false;
    msg.is_bigendian = false;
    msg.point_step   = POINT_STEP;
    msg.row_step     = POINT_STEP * total;

    using PF = sensor_msgs::msg::PointField;
    auto mf = [](const std::string & n, uint32_t off) {
        PF f; f.name=n; f.offset=off; f.datatype=PF::FLOAT32; f.count=1;
        return f;
    };
    msg.fields = { mf("x",0), mf("y",4), mf("z",8), mf("intensity",12) };
    msg.data.resize(static_cast<std::size_t>(msg.row_step));

    uint8_t * ptr = msg.data.data();
    for (const auto & pt : accum_) {
        std::memcpy(ptr + 0,  &pt.x,         4);
        std::memcpy(ptr + 4,  &pt.y,         4);
        std::memcpy(ptr + 8,  &pt.z,         4);
        std::memcpy(ptr + 12, &pt.intensity,  4);
        ptr += POINT_STEP;
    }

    pub_3d_->publish(std::move(msg));
    accum_.clear();
}

// ---------------------------------------------------------------------------
// 3D callback — accumulate by scan line, publish on azimuth wrap-around
//
// L2 horizontal motor steps azimuth from ~−π to ~+π each rotation.
// When current azimuth < previous azimuth by a large amount (wrap-around),
// we know the mirror has completed one full rotation → publish immediately.
// ---------------------------------------------------------------------------
void LidarRosNode::on_packet_3d(const LidarPointDataPacket & pkt)
{
    const LidarPointData & d = pkt.data;
    const float cur_az = d.com_horizontal_angle_start;

    // First packet ever — just init
    if (prev_azimuth_ < -998.0f) {
        prev_azimuth_ = cur_az;
        batch_sec_    = d.info.stamp.sec;
        batch_nsec_   = d.info.stamp.nsec;
    }

    // Detect wrap-around: azimuth decreased by more than π (180°)
    // This means the motor completed one full revolution
    const float delta = cur_az - prev_azimuth_;
    if (delta < -M_PI) {
        // One full rotation complete → publish accumulated frame
        publish_accumulated(batch_sec_, batch_nsec_);
        // Start new batch with timestamp of this packet
        batch_sec_  = d.info.stamp.sec;
        batch_nsec_ = d.info.stamp.nsec;
    }

    prev_azimuth_ = cur_az;

    // Convert this scan line and append to accumulator
    const uint32_t N    = std::min(d.point_num, POINT_DATA_MAX_POINTS);
    const float cos_phi = std::cos(cur_az);
    const float sin_phi = std::sin(cur_az);

    for (uint32_t i = 0; i < N; ++i) {
        if (d.ranges[i] == 0) continue;

        const float r      = static_cast<float>(d.ranges[i]) * 0.001f;
        const float theta  = d.angle_min + static_cast<float>(i) * d.angle_increment;
        const float cos_th = std::cos(theta);
        const float sin_th = std::sin(theta);

        accum_.push_back({
            r * cos_th * cos_phi,
            r * cos_th * sin_phi,
            r * sin_th,
            static_cast<float>(d.intensities[i])
        });
    }
}

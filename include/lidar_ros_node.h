#pragma once
#include "lidar_driver.h"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <memory>
#include <string>
#include <vector>

/**
 * ROS2 node — wraps LidarDriver và publish sensor_msgs/PointCloud2.
 *
 * Parameters:
 *   local_ip        string  "192.168.1.2"
 *   local_port      int     6201
 *   frame_id        string  "unilidar_lidar"
 *   cloud_topic     string  "unilidar/cloud"
 *
 * Accumulation strategy:
 *   Detect khi azimuth (com_horizontal_angle_start) wrap-around về gần 0
 *   → publish 1 frame hoàn chỉnh ngay lập tức → real-time.
 */
class LidarRosNode : public rclcpp::Node
{
public:
    explicit LidarRosNode(
        const rclcpp::NodeOptions & opts = rclcpp::NodeOptions{});
    ~LidarRosNode() override;

private:
    void declare_parameters();
    void start_driver();

    void on_packet_3d(const LidarPointDataPacket   & pkt);

    void publish_accumulated(uint32_t stamp_sec, uint32_t stamp_nsec);

    struct Point { float x, y, z, intensity; };

    std::unique_ptr<LidarDriver> driver_;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_3d_;
    rclcpp::TimerBase::SharedPtr stats_timer_;

    std::string frame_id_;

    // Accumulator — accessed only from driver recv thread, no mutex needed
    std::vector<Point> accum_;
    float   prev_azimuth_  {-999.0f};  // azimuth of previous packet
    uint32_t batch_sec_    {0};
    uint32_t batch_nsec_   {0};
};

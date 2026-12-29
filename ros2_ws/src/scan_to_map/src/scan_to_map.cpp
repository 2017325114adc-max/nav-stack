#include <cmath>
#include <cstddef>
#include <memory>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "grid_map.hpp"

using LaserScan = sensor_msgs::msg::LaserScan;
using PointCloud2 = sensor_msgs::msg::PointCloud2;
using PointStamped = geometry_msgs::msg::PointStamped;

class ScanToMap : public rclcpp::Node {
public:
    ScanToMap()
        : Node("scan_to_map"),
          tf_buffer_(std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME)),
          tf_listener_(tf_buffer_)
    {
        cloud_pub_ = create_publisher<PointCloud2>("/scan_points_map", 10);
        origin_pub_ = create_publisher<PointStamped>("/scan_origin_map", 10);

        grid_msg_.info.width = kSize;
        grid_msg_.info.height = kSize;
        grid_msg_.info.resolution = kResolution;
        grid_msg_.info.origin.position.x = kOrigin;
        grid_msg_.info.origin.position.y = kOrigin;
        grid_msg_.info.origin.orientation.w = 1.0;

        grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
            "/w8_grid_map", rclcpp::QoS(1).transient_local());

        scan_sub_ = create_subscription<LaserScan>(
            "/scan", rclcpp::SensorDataQoS(),
            [this](LaserScan::ConstSharedPtr scan) { onScan(*scan); });
    }

private:
    void onScan(const LaserScan& scan)
    {
        const rclcpp::Time stamp(scan.header.stamp);
        if (stamp.nanoseconds() == 0 || scan.ranges.empty()) {
            return;
        }

        geometry_msgs::msg::TransformStamped tf;
        try {
            tf = tf_buffer_.lookupTransform(
                "map", scan.header.frame_id, stamp,
                rclcpp::Duration::from_seconds(0.1));
        } catch (const tf2::TransformException& error) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000, "Skip scan: %s", error.what());
            return;
        }

        const auto& q = tf.transform.rotation;
        const auto& t = tf.transform.translation;
        const tf2::Transform map_from_laser(
            tf2::Quaternion(q.x, q.y, q.z, q.w),
            tf2::Vector3(t.x, t.y, t.z));

        PointCloud2 cloud;
        cloud.header = scan.header;
        cloud.header.frame_id = "map";
        cloud.height = 1;
        cloud.is_dense = true;

        sensor_msgs::PointCloud2Modifier modifier(cloud);
        modifier.setPointCloud2FieldsByString(1, "xyz");
        modifier.resize(scan.ranges.size());

        sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
        sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
        sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");

        std::size_t count = 0;
        for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
            const double range = scan.ranges[i];
            if (!std::isfinite(range) || range < scan.range_min || range > scan.range_max) {
                continue;
            }

            const double angle = scan.angle_min + i * scan.angle_increment;
            const tf2::Vector3 point = map_from_laser * tf2::Vector3(
                range * std::cos(angle), range * std::sin(angle), 0.0);

            grid_.addRay(t.x, t.y, point.x(), point.y());

            *x = point.x();
            *y = point.y();
            *z = point.z();
            ++x;
            ++y;
            ++z;
            ++count;
        }
        modifier.resize(count);

        PointStamped origin;
        origin.header = cloud.header;
        origin.point.x = t.x;
        origin.point.y = t.y;
        origin.point.z = t.z;

        cloud_pub_->publish(cloud);
        origin_pub_->publish(origin);

        grid_msg_.header = cloud.header;
        grid_msg_.data = grid_.cells();
        grid_pub_->publish(grid_msg_);
    }

    static constexpr int kSize = 240;
    static constexpr double kResolution = 0.05;
    static constexpr double kOrigin = -6.0;

    GridMap grid_{kSize, kSize, kResolution, kOrigin, kOrigin};
    nav_msgs::msg::OccupancyGrid grid_msg_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;

    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    rclcpp::Publisher<PointCloud2>::SharedPtr cloud_pub_;
    rclcpp::Publisher<PointStamped>::SharedPtr origin_pub_;
    rclcpp::Subscription<LaserScan>::SharedPtr scan_sub_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ScanToMap>());
    rclcpp::shutdown();
}
#include <array>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

class ImuCheck : public rclcpp::Node
{
    using Imu = sensor_msgs::msg::Imu;

public:
    ImuCheck()
        : Node("imu_check")
    {
        subscription_ = create_subscription<Imu>(
            "/imu",
            10,
            [this](const Imu& msg) { onImu(msg); });

        RCLCPP_INFO(get_logger(), "Listening on /imu");
    }

    void printReport() const
    {
        std::cout << std::fixed << std::setprecision(6);
        std::cout << "\n========== ROS 2 IMU REPORT ==========\n";
        std::cout << "Received: " << received_ << '\n';
        std::cout << "Non-increasing timestamps: "
                  << non_increasing_dt_count_ << '\n';

        if (received_ == 0) {
            return;
        }

        const double count = static_cast<double>(received_);
        std::cout << "Gyro mean: "
                  << gyro_sum_[0] / count << ' '
                  << gyro_sum_[1] / count << ' '
                  << gyro_sum_[2] / count << '\n';

        if (positive_dt_count_ > 0) {
            const double mean_dt =
                dt_sum_seconds_ / static_cast<double>(positive_dt_count_);
            std::cout << "Mean dt: " << mean_dt << " s\n";
        }
    }

private:
    void onImu(const Imu& msg)
    {
        const std::int64_t stamp_ns =
            static_cast<std::int64_t>(msg.header.stamp.sec) * 1000000000LL
            + msg.header.stamp.nanosec;

        if (received_ == 0) {
            RCLCPP_INFO(get_logger(), "Received first IMU message");
        } else {
            const std::int64_t dt_ns = stamp_ns - previous_stamp_ns_;
            if (dt_ns > 0) {
                dt_sum_seconds_ += static_cast<double>(dt_ns) * 1e-9;
                ++positive_dt_count_;
            }else{
                ++non_increasing_dt_count_;
            }
        }

        previous_stamp_ns_ = stamp_ns;
        gyro_sum_[0] += msg.angular_velocity.x;
        gyro_sum_[1] += msg.angular_velocity.y;
        gyro_sum_[2] += msg.angular_velocity.z;
        ++received_;
    }

    rclcpp::Subscription<Imu>::SharedPtr subscription_;
    std::size_t received_ = 0;
    std::array<double, 3> gyro_sum_{};
    std::int64_t previous_stamp_ns_ = 0;
    double dt_sum_seconds_ = 0.0;
    std::size_t positive_dt_count_ = 0;
    std::size_t non_increasing_dt_count_ = 0;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<ImuCheck>();
    rclcpp::spin(node);
    node->printReport();

    rclcpp::shutdown();
    return 0;
}
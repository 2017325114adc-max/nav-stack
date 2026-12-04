#include <chrono>
#include <exception>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

#include "imu_csv.hpp"

class ImuReplay : public rclcpp::Node
{
public:
    explicit ImuReplay(const std::string& csv_path)
        : Node("imu_replay"), csv_(csv_path)
    {
        if (!csv_.is_open()) {
            throw std::runtime_error("Cannot open CSV: " + csv_path);
        }

        publisher_ = create_publisher<sensor_msgs::msg::Imu>("/imu", 10);
        timer_ = create_wall_timer(
            std::chrono::milliseconds(100),
            [this]() { publishNext(); });

        RCLCPP_INFO(get_logger(), "Replaying %s at 10 Hz", csv_path.c_str());
    }

private:
    void publishNext()
    {

        if (publisher_->get_subscription_count() == 0) {
    return;
}

        std::string line;
        ImuSample sample;

        while (std::getline(csv_, line)) {
            if (line.empty() || line.front() == '#' || !parseImuLine(line, sample)) {
                continue;
            }

            sensor_msgs::msg::Imu msg;
            msg.header.stamp = rclcpp::Time(sample.timestamp_ns);
            msg.header.frame_id = "imu_link";
            msg.orientation_covariance[0] = -1.0;

            msg.angular_velocity.x = sample.gyro.x();
            msg.angular_velocity.y = sample.gyro.y();
            msg.angular_velocity.z = sample.gyro.z();

            msg.linear_acceleration.x = sample.accel.x();
            msg.linear_acceleration.y = sample.accel.y();
            msg.linear_acceleration.z = sample.accel.z();

            publisher_->publish(msg);
            return;
        }

        timer_->cancel();
        if (csv_.bad()) {
            RCLCPP_ERROR(get_logger(), "Error while reading the CSV");
        } else {
            RCLCPP_INFO(get_logger(), "CSV finished. Press Ctrl+C to exit.");
        }
    }

    std::ifstream csv_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
    if (args.size() != 2) {
        std::cerr << "Usage: ros2 run imu_pub imu_replay <csv_path>\n";
        rclcpp::shutdown();
        return 1;
    }

    try {
        rclcpp::spin(std::make_shared<ImuReplay>(args[1]));
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::shutdown();
    return 0;
}
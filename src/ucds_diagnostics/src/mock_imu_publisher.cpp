#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include <rclcpp_components/register_node_macro.hpp>

using namespace std::chrono_literals;

/** Publishes synthetic measurements from a stationary IMU. */
class MockImuPublisher final : public rclcpp::Node {
    public:
    explicit MockImuPublisher(const rclcpp::NodeOptions &options)
        : Node("mock_imu_publisher", options) {
        publisher_ = this->create_publisher<sensor_msgs::msg::Imu>(
            "/imu/data", rclcpp::SensorDataQoS());

        auto timer_callback = [this]() -> void {
            sensor_msgs::msg::Imu message;
            message.orientation.x = 0.0;
            message.orientation.y = 0.0;
            message.orientation.z = 0.0;
            message.orientation.w = 1.0;
            message.angular_velocity.x = 0.0;
            message.angular_velocity.y = 0.0;
            message.angular_velocity.z = 0.0;
            message.linear_acceleration.x = 0.0;
            message.linear_acceleration.y = 0.0;
            message.linear_acceleration.z = 9.81;
            message.header.stamp = this->get_clock()->now();
            message.header.frame_id = "imu_link";

            auto msg = std::make_unique<sensor_msgs::msg::Imu>(message);
            this->publisher_->publish(std::move(msg));
        };
        timer_ = this->create_wall_timer(10ms, timer_callback);
    }

    private:
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;
};

RCLCPP_COMPONENTS_REGISTER_NODE(MockImuPublisher)

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

class SensorHealthMonitor : public rclcpp::Node
{
public:
    SensorHealthMonitor()
        : Node("sensor_health_monitor")
    {
        auto topic_callback =
            [this](sensor_msgs::msg::Imu::UniquePtr msg) -> void
        {
            RCLCPP_INFO(this->get_logger(), "I heard: '%s'", msg->data.c_str());
        };
        subscription_ =
            this->create_subscription<sensor_msgs::msg::Imu>("topic", rclcpp::SensorDataQoS(), topic_callback);
    }

private:
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscription_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SensorHealthMonitor>());
    rclcpp::shutdown();
    return 0;
}
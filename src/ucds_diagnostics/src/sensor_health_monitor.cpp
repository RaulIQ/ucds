#include <memory>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"


using namespace std::chrono_literals;

class SensorHealthMonitor : public rclcpp::Node
{
public:
    SensorHealthMonitor()
        : Node("sensor_health_monitor")
    {
        auto subscription_callback =
            [this](sensor_msgs::msg::Imu::UniquePtr msg) -> void
        {
            message_count_++;
        };
        subscription_ =
            this->create_subscription<sensor_msgs::msg::Imu>("/imu/data", rclcpp::SensorDataQoS(), subscription_callback);

        auto timer_callback = 
            [this]() -> void
        {
            RCLCPP_INFO_STREAM(this->get_logger(), "Publishing: " << message_count_);
            auto freq = get_freq_();
            RCLCPP_INFO_STREAM(this->get_logger(), "Freq: " << freq);
            
        };
        timer_ = this->create_wall_timer(1000ms, timer_callback);
    }

private:
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscription_;
    rclcpp::TimerBase::SharedPtr timer_;
    uint64_t message_count_{0};
    uint64_t timer_message_count_{0};
    std::chrono::steady_clock::time_point last_time_{
        std::chrono::steady_clock::now()
    };

    double get_freq_() {
        const auto now = std::chrono::steady_clock::now();

        const double dt =
            std::chrono::duration<double>(now - last_time_).count();

        if (dt <= 0.0) {
            return 0.0;
        }

        const double freq =
            (message_count_ - timer_message_count_) / dt;

        last_time_ = now;
        timer_message_count_ = message_count_;

        return freq;
    }
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SensorHealthMonitor>());
    rclcpp::shutdown();
    return 0;
}
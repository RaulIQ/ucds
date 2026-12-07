#include <memory>
#include <chrono>
#include <cmath>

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
            last_message_age_ = std::chrono::steady_clock::now();
            if (!is_valid_imu_(*msg)) {
                invalid_message_count_++;
            }

        };
        subscription_ =
            this->create_subscription<sensor_msgs::msg::Imu>("/imu/data", rclcpp::SensorDataQoS(), subscription_callback);

        auto timer_callback = 
            [this]() -> void
        {
            RCLCPP_INFO_STREAM(this->get_logger(), "Publishing: " << message_count_);
            auto freq = get_freq_();
            RCLCPP_INFO_STREAM(this->get_logger(), "Freq: " << freq);
            const double age_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - last_message_age_
            ).count();

            RCLCPP_INFO_STREAM(this->get_logger(),
                "Last message age: " << age_ms << " ms");
            RCLCPP_INFO_STREAM(this->get_logger(), "Invalid messages: " << invalid_message_count_);
        };
        timer_ = this->create_wall_timer(1000ms, timer_callback);
    }

private:
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscription_;
    rclcpp::TimerBase::SharedPtr timer_;
    uint64_t message_count_{0};
    uint64_t timer_message_count_{0};

    uint64_t invalid_message_count_{0};

    std::chrono::steady_clock::time_point last_message_age_{
        std::chrono::steady_clock::now()
    };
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

    bool is_valid_imu_(const sensor_msgs::msg::Imu& msg) const {
        return
            // Orientation
            std::isfinite(msg.orientation.x) &&
            std::isfinite(msg.orientation.y) &&
            std::isfinite(msg.orientation.z) &&
            std::isfinite(msg.orientation.w) &&

            // Angular velocity
            std::isfinite(msg.angular_velocity.x) &&
            std::isfinite(msg.angular_velocity.y) &&
            std::isfinite(msg.angular_velocity.z) &&

            // Linear acceleration
            std::isfinite(msg.linear_acceleration.x) &&
            std::isfinite(msg.linear_acceleration.y) &&
            std::isfinite(msg.linear_acceleration.z);
    }
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SensorHealthMonitor>());
    rclcpp::shutdown();
    return 0;
}
#include <chrono>
#include <cmath>
#include <memory>

#include <cstdint>
#include <optional>

#include <mutex>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

using namespace std::chrono_literals;

class SensorHealthMonitor : public rclcpp::Node {
    public:
    SensorHealthMonitor() : Node("sensor_health_monitor") {

        subscriber_group_ =
            create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        timer_group_ =
            create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

        rclcpp::SubscriptionOptions options;
        options.callback_group = subscriber_group_;

        auto subscription_callback =
            [this](sensor_msgs::msg::Imu::UniquePtr msg) -> void {
            {
                std::lock_guard<std::mutex> guard(shared_state_mutex_);
                message_count_++;
                last_received_at_ = std::chrono::steady_clock::now();
            }

            if (!is_valid_imu_(*msg)) {
                {
                    std::lock_guard<std::mutex> guard(shared_state_mutex_);
                    invalid_message_count_++;
                }
            }
        };
        subscription_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/imu/data", rclcpp::SensorDataQoS(), subscription_callback,
            options);

        auto timer_callback = [this]() -> void {
            uint64_t count;
            {
                std::lock_guard<std::mutex> guard(shared_state_mutex_);
                count = message_count_;
            }

            RCLCPP_INFO_STREAM(this->get_logger(),
                               "Received messages: " << count);
            auto freq = calculate_frequency_();
            RCLCPP_INFO_STREAM(this->get_logger(), "Freq: " << freq);

            std::optional<std::chrono::_V2::steady_clock::time_point>
                received_at;

            {
                std::lock_guard<std::mutex> guard(shared_state_mutex_);
                received_at = last_received_at_;
            }

            if (received_at.has_value()) {
                const double age_ms =
                    std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - received_at.value())
                        .count();

                RCLCPP_INFO_STREAM(this->get_logger(),
                                   "Last message age: " << age_ms << " ms");
            } else {
                RCLCPP_INFO_STREAM(
                    this->get_logger(),
                    "Last message age: N/A (no messages received)");
            }

            {
                std::lock_guard<std::mutex> guard(shared_state_mutex_);
                count = invalid_message_count_;
            }
            RCLCPP_INFO_STREAM(this->get_logger(),
                               "Invalid messages: " << count);

            std::this_thread::sleep_for(500ms);
        };
        timer_ = this->create_wall_timer(1000ms, timer_callback, timer_group_);
    }

    private:
    rclcpp::CallbackGroup::SharedPtr subscriber_group_;
    rclcpp::CallbackGroup::SharedPtr timer_group_;

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscription_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::mutex shared_state_mutex_;
    uint64_t message_count_{0};
    uint64_t invalid_message_count_{0};
    std::optional<std::chrono::steady_clock::time_point> last_received_at_;

    uint64_t previous_message_count_{0};

    std::chrono::steady_clock::time_point last_report_at_{
        std::chrono::steady_clock::now()};

    double calculate_frequency_() {
        const auto now = std::chrono::steady_clock::now();

        const double dt =
            std::chrono::duration<double>(now - last_report_at_).count();

        if (dt <= 0.0) {
            return 0.0;
        }

        uint64_t count;
        {
            std::lock_guard<std::mutex> guard(shared_state_mutex_);
            count = message_count_;
        }

        const double freq = (count - previous_message_count_) / dt;

        last_report_at_ = now;
        previous_message_count_ = count;

        return freq;
    }

    bool is_valid_imu_(const sensor_msgs::msg::Imu &msg) const {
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

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<SensorHealthMonitor>();

    rclcpp::executors::MultiThreadedExecutor executor;

    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
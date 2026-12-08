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

struct SensorState {
    std::uint64_t message_count{0};
    std::uint64_t invalid_message_count{0};

    std::optional<std::chrono::steady_clock::time_point> last_received_at;
};

class SensorStateTracker {
    public:
    SensorState get_state() {
        std::lock_guard<std::mutex> guard(shared_state_mutex_);
        return state;
    }

    void record_message(bool is_valid) {
        std::lock_guard<std::mutex> guard(shared_state_mutex_);

        state.message_count++;
        state.last_received_at = std::chrono::steady_clock::now();

        if (!is_valid) {
            state.invalid_message_count++;
        }
    }

    private:
    SensorState state;
    std::mutex shared_state_mutex_;
};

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
            const bool is_valid = is_valid_imu_(*msg);

            tracker.record_message(is_valid);
        };
        subscription_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/imu/data", rclcpp::SensorDataQoS(), subscription_callback,
            options);

        auto timer_callback = [this]() -> void {
            auto snapshot = tracker.get_state();
            auto freq = calculate_frequency_(snapshot);

            RCLCPP_INFO_STREAM(this->get_logger(),
                               "Received messages: " << snapshot.message_count);
            RCLCPP_INFO_STREAM(this->get_logger(), "Freq: " << freq);

            if (snapshot.last_received_at.has_value()) {
                const double age_ms = std::chrono::duration<double, std::milli>(
                                          std::chrono::steady_clock::now() -
                                          snapshot.last_received_at.value())
                                          .count();

                RCLCPP_INFO_STREAM(this->get_logger(),
                                   "Last message age: " << age_ms << " ms");
            } else {
                RCLCPP_INFO_STREAM(
                    this->get_logger(),
                    "Last message age: N/A (no messages received)");
            }

            RCLCPP_INFO_STREAM(
                this->get_logger(),
                "Invalid messages: " << snapshot.invalid_message_count);

            std::this_thread::sleep_for(500ms);
        };
        timer_ = this->create_wall_timer(1000ms, timer_callback, timer_group_);
    }

    private:
    rclcpp::CallbackGroup::SharedPtr subscriber_group_;
    rclcpp::CallbackGroup::SharedPtr timer_group_;

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscription_;
    rclcpp::TimerBase::SharedPtr timer_;

    SensorStateTracker tracker;

    uint64_t previous_message_count_{0};

    std::chrono::steady_clock::time_point last_report_at_{
        std::chrono::steady_clock::now()};

    double calculate_frequency_(SensorState &snapshot) {
        const auto now = std::chrono::steady_clock::now();

        const double dt =
            std::chrono::duration<double>(now - last_report_at_).count();

        if (dt <= 0.0) {
            return 0.0;
        }

        auto message_count = snapshot.message_count;

        const double freq = (message_count - previous_message_count_) / dt;

        last_report_at_ = now;
        previous_message_count_ = message_count;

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

    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{},
                                                      2);

    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
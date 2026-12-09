#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>

#include <cstdint>
#include <optional>

#include <mutex>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "lifecycle_msgs/msg/state.hpp"
#include <exception>

using namespace std::chrono_literals;

using Milliseconds = std::chrono::duration<double, std::milli>;

struct SensorState {
    std::uint64_t message_count{0};
    std::uint64_t invalid_message_count{0};
    std::uint64_t latency_sample_count{0};
    std::optional<Milliseconds> last_latency_ms;
    std::optional<Milliseconds> min_latency_spread_ms;
    std::optional<Milliseconds> max_latency_spread_ms;
    std::optional<Milliseconds> avg_latency_ms;
    std::optional<std::chrono::steady_clock::time_point> last_received_at;
};

class SensorStateTracker {
    public:
    SensorState get_state() {
        std::lock_guard<std::mutex> guard(shared_state_mutex_);
        return state;
    }

    void record_message(bool is_valid, std::optional<Milliseconds> latency_ms) {
        std::lock_guard<std::mutex> guard(shared_state_mutex_);

        const auto abs_less = [](auto a, auto b) {
            return std::chrono::abs(a) < std::chrono::abs(b);
        };

        state.message_count++;
        state.last_received_at = std::chrono::steady_clock::now();
        state.last_latency_ms = latency_ms;

        if (latency_ms.has_value()) {
            const auto latency = latency_ms.value();
            state.latency_sample_count++;
            state.min_latency_spread_ms =
                std::min(state.min_latency_spread_ms.value_or(latency), latency,
                         abs_less);

            state.max_latency_spread_ms =
                std::max(state.max_latency_spread_ms.value_or(latency), latency,
                         abs_less);
            const auto average = state.avg_latency_ms.value_or(latency);
            state.avg_latency_ms =
                average + (latency - average) / state.latency_sample_count;
        }

        if (!is_valid) {
            state.invalid_message_count++;
        }
    }

    void reset_state() {
        std::lock_guard<std::mutex> guard(shared_state_mutex_);
        state = SensorState{};
    };

    private:
    SensorState state;
    std::mutex shared_state_mutex_;
};

class SensorHealthMonitor final : public rclcpp_lifecycle::LifecycleNode {
    public:
    using CallbackReturn = rclcpp_lifecycle::node_interfaces::
        LifecycleNodeInterface::CallbackReturn;

    using State = rclcpp_lifecycle::State;
    SensorHealthMonitor() : LifecycleNode("sensor_health_monitor") {
        declare_parameter<std::string>("imu_topic", "/imu/data");

        callback_handle_ = add_on_set_parameters_callback(
            std::bind(&SensorHealthMonitor::parameters_callback, this,
                      std::placeholders::_1));
    }

    CallbackReturn on_configure(const State &) override {
        RCLCPP_INFO(get_logger(), "Configuring sensor health monitor");
        return CallbackReturn::SUCCESS;
    }

    CallbackReturn on_activate(const State &) override {
        try {
            this->reset_statistics_();
            this->create_subscription_();
            this->create_diagnostic_timer_();

            RCLCPP_INFO(get_logger(), "Activating sensor health monitor");
            return CallbackReturn::SUCCESS;
        } catch (const std::exception &e) {
            RCLCPP_ERROR(get_logger(),
                         "Failed to activate sensor health monitor (%s)",
                         e.what());
            this->release_resources_();
            return CallbackReturn::FAILURE;
        }
    }

    CallbackReturn on_deactivate(const State &) override {
        this->release_resources_();
        RCLCPP_INFO(get_logger(), "Deactivating sensor health monitor");
        return CallbackReturn::SUCCESS;
    }

    CallbackReturn on_cleanup(const State &) override {
        this->release_resources_();
        this->reset_statistics_();
        RCLCPP_INFO(get_logger(), "Cleaning up sensor health monitor");
        return CallbackReturn::SUCCESS;
    }

    CallbackReturn on_shutdown(const State &) override {
        this->release_resources_();
        RCLCPP_INFO(get_logger(), "Shutting down sensor health monitor");
        return CallbackReturn::SUCCESS;
    }

    private:
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
        callback_handle_;
    rclcpp::CallbackGroup::SharedPtr subscriber_group_;
    rclcpp::CallbackGroup::SharedPtr timer_group_;

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscription_;
    rclcpp::TimerBase::SharedPtr timer_;

    SensorStateTracker tracker;

    uint64_t previous_message_count_{0};

    std::chrono::steady_clock::time_point last_report_at_{
        std::chrono::steady_clock::now()};

    rcl_interfaces::msg::SetParametersResult
    parameters_callback(const std::vector<rclcpp::Parameter> &parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = false;
        for (const auto &param : parameters) {
            if (param.get_name() != "imu_topic") {
                continue;
            }
            const auto state = get_current_state().id();
            if (state !=
                    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED &&
                state != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
                result.reason = "imu_topic can only be changed while "
                                "Unconfigured or Inactive";
                return result;
            }
            try {
                rclcpp::expand_topic_or_service_name(
                    param.as_string(), get_name(), get_namespace());
            } catch (const std::exception &error) {
                result.reason = error.what();
                return result;
            }
        }
        result.successful = true;
        return result;
    }

    void release_resources_() {
        if (timer_) {
            timer_->cancel();
            timer_.reset();
        }
        subscription_.reset();
    };

    void reset_statistics_() {
        this->tracker.reset_state();
        previous_message_count_ = 0;
        last_report_at_ = std::chrono::steady_clock::now();
    };

    void create_subscription_() {
        auto subscription_callback =
            [this](sensor_msgs::msg::Imu::UniquePtr msg) -> void {
            rclcpp::Time now_stamp = this->get_clock()->now();
            rclcpp::Time stamp = (*msg).header.stamp;
            const bool is_valid = is_valid_imu_(*msg);

            Milliseconds latency_ms = std::chrono::duration_cast<Milliseconds>(
                std::chrono::nanoseconds((now_stamp - stamp).nanoseconds()));

            tracker.record_message(is_valid, latency_ms);
        };
        subscription_ = this->create_subscription<sensor_msgs::msg::Imu>(
            get_parameter("imu_topic").as_string(), rclcpp::SensorDataQoS(),
            subscription_callback);
    };

    void create_diagnostic_timer_() {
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

            RCLCPP_INFO_STREAM(this->get_logger(), " ");

            if (snapshot.last_latency_ms.has_value()) {
                RCLCPP_INFO_STREAM(
                    this->get_logger(),
                    "Last latency: " << snapshot.last_latency_ms.value().count()
                                     << " ms");
            } else {
                RCLCPP_INFO_STREAM(this->get_logger(), "Last latency: N/A");
            }

            if (snapshot.latency_sample_count > 0) {
                RCLCPP_INFO_STREAM(
                    this->get_logger(),
                    "Min latency spread: "
                        << snapshot.min_latency_spread_ms.value().count()
                        << " ms");

                RCLCPP_INFO_STREAM(
                    this->get_logger(),
                    "Max latency spread: "
                        << snapshot.max_latency_spread_ms.value().count()
                        << " ms");

                RCLCPP_INFO_STREAM(
                    this->get_logger(),
                    "Avg latency: " << snapshot.avg_latency_ms.value().count()
                                    << " ms");
            }

            RCLCPP_INFO_STREAM(this->get_logger(), " ");
        };
        timer_ = this->create_wall_timer(1000ms, timer_callback);
    };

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

    rclcpp::executors::SingleThreadedExecutor executor{};

    executor.add_node(node->get_node_base_interface());
    executor.spin();

    rclcpp::shutdown();
    return 0;
}

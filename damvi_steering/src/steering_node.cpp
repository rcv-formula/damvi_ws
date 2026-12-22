// ROS 2 Jazzy node (C++17): VESC-bound steering topic -> RP2350-Zero USB CDC -> servo PWM.
//
// Default data path, using red_damvi's existing nodes unchanged:
//   /cmd_vel -> /drive -> ackermann_mux -> ackermann_to_vesc -> commands/servo/position
//                                                                        |
//                                        damvi_steering_node subscribes  v
//                                        USB CDC binary frames -> RP2350 GPIO15 PWM
//
// Only the normalized steering value is consumed. Motor speed/current commands and
// the VESC serial path are never touched by this node.
//
// SPDX-License-Identifier: MIT
#include "damvi_steering/protocol.hpp"
#include "damvi_steering/serial_link.hpp"
#include "damvi_steering/steering.hpp"

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/u_int16.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using damvi::protocol::AckPayload;
using damvi::protocol::ConfigPayload;
using damvi::protocol::TelemetryPayload;
using damvi::transport::SerialLink;
using damvi::transport::kUsbPid;
using damvi::transport::kUsbVid;
using damvi::steering::SteeringConfig;

using Float64 = std_msgs::msg::Float64;
using UInt16 = std_msgs::msg::UInt16;
using Bool = std_msgs::msg::Bool;
using AckermannDriveStamped = ackermann_msgs::msg::AckermannDriveStamped;
using Clock = std::chrono::steady_clock;

constexpr const char* kInputModeServoPosition = "servo_position";
constexpr const char* kInputModeSteeringAngle = "steering_angle";
constexpr auto kLinkRxTimeout = std::chrono::milliseconds(1000);
constexpr auto kReconnectPeriod = std::chrono::milliseconds(1000);
constexpr auto kConfigResendPeriod = std::chrono::milliseconds(250);
constexpr auto kErrorLogPeriod = std::chrono::seconds(5);
constexpr auto kWriteTimeout = std::chrono::milliseconds(50);

class DamviSteeringNode : public rclcpp::Node {
public:
    DamviSteeringNode() : rclcpp::Node("damvi_steering_node") {
        input_mode_ = declare_parameter<std::string>("input_mode", kInputModeServoPosition);
        if (input_mode_ != kInputModeServoPosition && input_mode_ != kInputModeSteeringAngle) {
            throw std::runtime_error("input_mode must be 'servo_position' or 'steering_angle'");
        }
        servo_position_topic_ = declare_parameter<std::string>("servo_position_topic", "commands/servo/position");
        ackermann_topic_ = declare_parameter<std::string>("ackermann_topic", "ackermann_cmd");

        SteeringConfig cfg;
        cfg.steering_angle_to_servo_gain = declare_parameter<double>("steering_angle_to_servo_gain", cfg.steering_angle_to_servo_gain);
        cfg.steering_angle_to_servo_offset = declare_parameter<double>("steering_angle_to_servo_offset", cfg.steering_angle_to_servo_offset);
        cfg.servo_min = declare_parameter<double>("servo_min", cfg.servo_min);
        cfg.servo_max = declare_parameter<double>("servo_max", cfg.servo_max);
        cfg.neutral_position = declare_parameter<double>("neutral_position", cfg.neutral_position);
        cfg.pwm_frequency_hz = static_cast<int>(declare_parameter<std::int64_t>("pwm_frequency_hz", cfg.pwm_frequency_hz));
        cfg.pulse_min_us = static_cast<int>(declare_parameter<std::int64_t>("pulse_min_us", cfg.pulse_min_us));
        cfg.pulse_max_us = static_cast<int>(declare_parameter<std::int64_t>("pulse_max_us", cfg.pulse_max_us));
        cfg.servo_timeout_ms = static_cast<int>(declare_parameter<std::int64_t>("servo_timeout_ms", cfg.servo_timeout_ms));
        cfg.command_timeout_s = declare_parameter<double>("command_timeout_s", cfg.command_timeout_s);
        cfg.command_rate_hz = declare_parameter<double>("command_rate_hz", cfg.command_rate_hz);

        const std::string serial_port = declare_parameter<std::string>("serial_port", "auto");
        serial_port_ = serial_port;
        serial_baudrate_ = static_cast<int>(declare_parameter<std::int64_t>("serial_baudrate", 115200));
        if (serial_baudrate_ <= 0) {
            throw std::runtime_error("serial_baudrate must be positive");
        }
        const auto validation = cfg.validate();
        if (!validation.ok) {
            throw std::runtime_error("invalid steering configuration: " + validation.reason);
        }
        config_ = cfg;

        link_ = std::make_unique<SerialLink>(serial_port, serial_baudrate_, kUsbVid, kUsbPid,
                                              static_cast<double>(kWriteTimeout.count()) / 1000.0);

        if (input_mode_ == kInputModeServoPosition) {
            servo_sub_ = create_subscription<Float64>(
                servo_position_topic_, 10, std::bind(&DamviSteeringNode::onServoPosition, this, std::placeholders::_1));
        } else {
            ackermann_sub_ = create_subscription<AckermannDriveStamped>(
                ackermann_topic_, 10, std::bind(&DamviSteeringNode::onAckermann, this, std::placeholders::_1));
        }

        applied_position_pub_ = create_publisher<Float64>("~/applied_position", 10);
        applied_pulse_pub_ = create_publisher<UInt16>("~/applied_pulse_us", 10);
        failsafe_pub_ = create_publisher<Bool>("~/failsafe_active", 10);
        link_ready_pub_ = create_publisher<Bool>("~/link_ready", 10);

        param_callback_handle_ = add_on_set_parameters_callback(
            std::bind(&DamviSteeringNode::onSetParameters, this, std::placeholders::_1));

        const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / config_.command_rate_hz));
        timer_ = create_wall_timer(period, std::bind(&DamviSteeringNode::onTimer, this));

        std::ostringstream oss;
        oss << "damvi_steering_node started: input_mode=" << input_mode_
            << ", topic=" << (input_mode_ == kInputModeServoPosition ? servo_position_topic_ : ackermann_topic_)
            << ", servo=[" << config_.servo_min << ", " << config_.servo_max << "] neutral=" << config_.neutral_position
            << ", PWM=" << config_.pwm_frequency_hz << " Hz, pulses=" << config_.pulse_min_us << ".." << config_.pulse_max_us
            << " us, rate=" << config_.command_rate_hz << " Hz, servo_timeout=" << config_.servo_timeout_ms
            << " ms, command_timeout=" << config_.command_timeout_s << " s, serial=" << serial_port_ << " (" << serial_baudrate_ << " baud)";
        info(oss.str());
        if (input_mode_ == kInputModeServoPosition) {
            info("servo_position mode: the incoming Float64 is already normalized by ackermann_to_vesc; "
                 "steering_angle_to_servo_gain/offset are not applied twice (they remain active in steering_angle mode).");
        }
    }

    ~DamviSteeringNode() override { shutdownActuator(); }

    void shutdownActuator() {
        if (shutdown_done_) {
            return;
        }
        shutdown_done_ = true;
        if (link_ && link_->connected()) {
            const auto frame = encodeSetSteer(nextSeq(), config_.neutral_position);
            (void)link_->writeFrame(frame.data(), frame.size());
            // Give the CDC endpoint a brief moment to drain the final neutral frame.
            rclcpp::sleep_for(std::chrono::milliseconds(50));
            (void)link_->poll();
        }
        if (link_) {
            link_->close();
        }
        link_ready_ = false;
        publishBool(link_ready_pub_, false);
    }

private:
    static std::vector<std::uint8_t> encodeSetSteer(std::uint16_t seq, double target) {
        const float position = static_cast<float>(target);
        std::array<std::uint8_t, damvi::protocol::kMaxFrame> buffer{};
        const std::size_t length =
            damvi::protocol::encode(damvi::protocol::kMsgSetSteer, seq, &position, sizeof(position), buffer);
        return std::vector<std::uint8_t>(buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(length));
    }

    static std::vector<std::uint8_t> encodeSetConfig(std::uint16_t seq, const SteeringConfig& cfg) {
        ConfigPayload payload{};
        payload.pwm_frequency_hz = static_cast<std::uint16_t>(cfg.pwm_frequency_hz);
        payload.pulse_min_us = static_cast<std::uint16_t>(cfg.pulse_min_us);
        payload.pulse_max_us = static_cast<std::uint16_t>(cfg.pulse_max_us);
        payload.servo_timeout_ms = static_cast<std::uint16_t>(cfg.servo_timeout_ms);
        payload.servo_min = static_cast<float>(cfg.servo_min);
        payload.servo_max = static_cast<float>(cfg.servo_max);
        payload.neutral_position = static_cast<float>(cfg.neutral_position);
        std::array<std::uint8_t, damvi::protocol::kMaxFrame> buffer{};
        const std::size_t length =
            damvi::protocol::encode(damvi::protocol::kMsgSetConfig, seq, &payload, sizeof(payload), buffer);
        return std::vector<std::uint8_t>(buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(length));
    }

    void info(const std::string& text) { RCLCPP_INFO(get_logger(), "%s", text.c_str()); }
    void warn(const std::string& text) { RCLCPP_WARN(get_logger(), "%s", text.c_str()); }
    void error(const std::string& text) { RCLCPP_ERROR(get_logger(), "%s", text.c_str()); }

    void publishBool(const rclcpp::Publisher<Bool>::SharedPtr& publisher, bool value) {
        if (!publisher) {
            return;
        }
        Bool msg;
        msg.data = value;
        publisher->publish(msg);
    }

    void setLinkReady(bool ready) {
        if (link_ready_ == ready) {
            return;
        }
        link_ready_ = ready;
        publishBool(link_ready_pub_, ready);
    }

    std::uint16_t nextSeq() noexcept {
        const std::uint16_t seq = seq_;
        seq_ = static_cast<std::uint16_t>(seq_ + 1u);
        return seq;
    }

    // ------------------------------------------------------------------ inputs
    void acceptInput(double value) {
        if (!std::isfinite(value)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "ignoring non-finite steering input");
            return;
        }
        last_input_value_ = value;
        last_input_time_ = Clock::now();
        stale_reported_ = false;
    }

    // commands/servo/position is std_msgs/Float64: normalized VESC servo position 0..1.
    void onServoPosition(const Float64::SharedPtr msg) { acceptInput(msg->data); }

    // Optional direct-angle mode: process steering only; speed is intentionally ignored.
    // Store the raw angle so the gain/offset can be tuned live without waiting for a new message.
    void onAckermann(const AckermannDriveStamped::SharedPtr msg) {
        const double angle = msg->drive.steering_angle;
        if (!std::isfinite(angle)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "ignoring non-finite steering angle");
            return;
        }
        acceptInput(angle);
    }

    bool inputIsFresh(Clock::time_point now) const {
        if (!last_input_value_.has_value() || !last_input_time_.has_value()) {
            return false;
        }
        if (config_.command_timeout_s <= 0.0) {
            return true;
        }
        const auto age = std::chrono::duration<double>(now - *last_input_time_).count();
        return age <= config_.command_timeout_s;
    }

    double desiredPosition(Clock::time_point now) {
        if (inputIsFresh(now)) {
            std::optional<double> normalized;
            if (input_mode_ == kInputModeSteeringAngle) {
                normalized = config_.angleToNormalized(*last_input_value_);
            } else {
                normalized = *last_input_value_;
            }
            if (normalized.has_value()) {
                if (const auto clipped = config_.clipped(*normalized)) {
                    return *clipped;
                }
            }
            return config_.neutral_position;
        }
        // No command yet, or upstream went silent: hold/return to neutral.
        if (last_input_time_.has_value() && !stale_reported_) {
            stale_reported_ = true;
            std::ostringstream oss;
            oss << "no fresh steering command for >" << config_.command_timeout_s
                << " s; commanding neutral position " << config_.neutral_position;
            warn(oss.str());
        }
        return config_.neutral_position;
    }

    // --------------------------------------------------------------- parameters
    rcl_interfaces::msg::SetParametersResult onSetParameters(const std::vector<rclcpp::Parameter>& parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = false;
        SteeringConfig candidate = config_;
        std::vector<std::string> changed;

        for (const auto& param : parameters) {
            const std::string& name = param.get_name();
            if (!damvi::steering::isDynamicParameter(name)) {
                result.reason = "'" + name + "' is read-only at runtime; restart the node to change it";
                return result;
            }
            const bool wants_int = name == "pwm_frequency_hz" || name == "pulse_min_us" || name == "pulse_max_us" ||
                                   name == "servo_timeout_ms";
            if (wants_int) {
                if (param.get_type() != rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER) {
                    result.reason = name + " must be an integer";
                    return result;
                }
                const auto value = param.get_value<std::int64_t>();
                if (value < -2147483648LL || value > 2147483647LL) {
                    result.reason = name + " is out of range";
                    return result;
                }
                const int int_value = static_cast<int>(value);
                if (name == "pwm_frequency_hz") candidate.pwm_frequency_hz = int_value;
                else if (name == "pulse_min_us") candidate.pulse_min_us = int_value;
                else if (name == "pulse_max_us") candidate.pulse_max_us = int_value;
                else candidate.servo_timeout_ms = int_value;
            } else {
                if (param.get_type() != rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE) {
                    result.reason = name + " must be a floating-point number";
                    return result;
                }
                const auto value = param.get_value<double>();
                if (name == "steering_angle_to_servo_gain") candidate.steering_angle_to_servo_gain = value;
                else if (name == "steering_angle_to_servo_offset") candidate.steering_angle_to_servo_offset = value;
                else if (name == "servo_min") candidate.servo_min = value;
                else if (name == "servo_max") candidate.servo_max = value;
                else if (name == "neutral_position") candidate.neutral_position = value;
                else if (name == "command_timeout_s") candidate.command_timeout_s = value;
                else {
                    result.reason = name + " is not supported";
                    return result;
                }
            }
            changed.push_back(name);
        }

        const auto validation = candidate.validate();
        if (!validation.ok) {
            result.reason = validation.reason;
            return result;
        }
        if (!changed.empty()) {
            const double previous_min = config_.servo_min;
            const double previous_max = config_.servo_max;
            config_ = candidate;
            // Push actuator-affecting values to the RP2350 before more steering frames.
            config_dirty_ = true;
            config_seq_.reset();
            config_resend_at_ = Clock::time_point{};
            std::ostringstream oss;
            oss << "steering parameters updated: ";
            for (std::size_t i = 0; i < changed.size(); ++i) {
                if (i > 0) oss << ", ";
                const std::string& name = changed[i];
                if (name == "steering_angle_to_servo_gain") oss << name << "=" << candidate.steering_angle_to_servo_gain;
                else if (name == "steering_angle_to_servo_offset") oss << name << "=" << candidate.steering_angle_to_servo_offset;
                else if (name == "servo_min") oss << name << "=" << candidate.servo_min;
                else if (name == "servo_max") oss << name << "=" << candidate.servo_max;
                else if (name == "neutral_position") oss << name << "=" << candidate.neutral_position;
                else if (name == "pwm_frequency_hz") oss << name << "=" << candidate.pwm_frequency_hz;
                else if (name == "pulse_min_us") oss << name << "=" << candidate.pulse_min_us;
                else if (name == "pulse_max_us") oss << name << "=" << candidate.pulse_max_us;
                else if (name == "servo_timeout_ms") oss << name << "=" << candidate.servo_timeout_ms;
                else if (name == "command_timeout_s") oss << name << "=" << candidate.command_timeout_s;
            }
            info(oss.str());
            if (previous_min != candidate.servo_min || previous_max != candidate.servo_max) {
                stale_reported_ = false;
            }
        }
        result.successful = true;
        result.reason = "ok";
        return result;
    }

    // ---------------------------------------------------------------- link I/O
    void dropLink(Clock::time_point now, const std::string& reason) {
        const bool was_ready = link_ready_;
        link_->close();
        setLinkReady(false);
        config_dirty_ = true;
        config_seq_.reset();
        next_connect_attempt_ = now + kReconnectPeriod;
        if (was_ready) {
            error("serial link lost (" + reason + "); firmware watchdog will center steering");
        } else if (now - last_error_log_time_ >= kErrorLogPeriod) {
            last_error_log_time_ = now;
            warn("steering actuator unavailable: " + reason);
        }
    }

    void handleFrame(const damvi::protocol::Frame& frame, Clock::time_point now) {
        using namespace damvi::protocol;
        last_rx_time_ = now;
        if (frame.type == kMsgAck) {
            if (frame.length != sizeof(AckPayload)) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "malformed ACK ignored (length %u)", frame.length);
                return;
            }
            AckPayload ack{};
            std::memcpy(&ack, frame.payload.data(), sizeof(ack));
            if (ack.acked_type == kMsgSetConfig) {
                // Ignore ACKs for superseded configuration frames.
                if (config_seq_.has_value() && frame.seq == *config_seq_) {
                    if (ack.status == Status::Ok) {
                        config_dirty_ = false;
                        config_seq_.reset();
                        if (!link_ready_) {
                            link_ready_ = true;
                            publishBool(link_ready_pub_, true);
                        }
                        std::ostringstream oss;
                        oss << "RP2350 configuration applied: servo=[" << config_.servo_min << ", " << config_.servo_max
                            << "], neutral=" << config_.neutral_position << ", PWM=" << ack.pwm_frequency_hz << " Hz";
                        info(oss.str());
                    } else {
                        config_seq_.reset();
                        config_resend_at_ = now + kConfigResendPeriod;
                        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
                                              "firmware rejected steering configuration (status %u)", static_cast<unsigned>(ack.status));
                    }
                }
            } else if (ack.acked_type == kMsgSetSteer) {
                if (ack.status == Status::Ok) {
                    ++steer_acks_;
                } else {
                    ++steer_nacks_;
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                                         "firmware rejected SET_STEER (status %u)", static_cast<unsigned>(ack.status));
                }
            } else if (ack.status != Status::Ok) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                                     "firmware returned error %u for request type 0x%02x",
                                     static_cast<unsigned>(ack.status), static_cast<unsigned>(ack.acked_type));
            }
        } else if (frame.type == kMsgTelemetry) {
            if (frame.length != sizeof(TelemetryPayload)) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "malformed telemetry ignored (length %u)", frame.length);
                return;
            }
            TelemetryPayload telemetry{};
            std::memcpy(&telemetry, frame.payload.data(), sizeof(telemetry));
            last_telemetry_ = telemetry;
            ++telemetry_count_;
            if (!firmware_version_logged_) {
                firmware_version_logged_ = true;
                std::ostringstream oss;
                oss << "RP2350 steering firmware v" << ((telemetry.fw_version >> 8) & 0xFF) << "."
                    << (telemetry.fw_version & 0xFF) << " telemetry online (pulse=" << telemetry.applied_pulse_us
                    << " us, failsafe=" << ((telemetry.flags & kFlagFailsafeActive) != 0 ? "true" : "false")
                    << ", status_led_on=" << ((telemetry.flags & kFlagStatusLedOn) != 0 ? "true" : "false") << ")";
                info(oss.str());
            }
            Float64 position_msg;
            position_msg.data = telemetry.applied_position;
            applied_position_pub_->publish(position_msg);
            UInt16 pulse_msg;
            pulse_msg.data = telemetry.applied_pulse_us;
            applied_pulse_pub_->publish(pulse_msg);
            publishBool(failsafe_pub_, (telemetry.flags & kFlagFailsafeActive) != 0);
            // Periodic link status alongside telemetry so late subscribers observe it.
            publishBool(link_ready_pub_, link_ready_);
        }
        // Other device->host types are ignored for forward compatibility.
    }

    void onTimer() {
        const auto now = Clock::now();

        if (link_->connected()) {
            for (const auto& frame : link_->poll()) {
                handleFrame(frame, now);
            }
            if (!link_->connected()) {
                dropLink(now, link_->lastError().empty() ? "serial transport error" : link_->lastError());
            } else if (now - last_rx_time_ > kLinkRxTimeout) {
                dropLink(now, "no telemetry/ACK from RP2350 for >1 s");
            }
        } else if (now >= next_connect_attempt_) {
            next_connect_attempt_ = now + kReconnectPeriod;
            if (link_->open()) {
                last_rx_time_ = now;
                config_dirty_ = true;
                config_seq_.reset();
                config_resend_at_ = Clock::time_point{};
                no_device_logged_ = false;
                info("opened steering actuator serial port " + link_->port() + "; configuring RP2350");
            } else if (!no_device_logged_ || (serial_port_ != "auto" && !serial_port_.empty())) {
                no_device_logged_ = true;
                last_error_log_time_ = now;
                warn("waiting for steering actuator on " + serial_port_ + ": " + link_->lastError());
            }
        }

        if (link_->connected() && (config_dirty_ || config_seq_.has_value())) {
            if (!config_seq_.has_value() && now >= config_resend_at_) {
                const std::uint16_t seq = nextSeq();
                const auto frame = encodeSetConfig(seq, config_);
                if (!link_->writeFrame(frame.data(), frame.size())) {
                    dropLink(now, link_->lastError().empty() ? "write failed" : link_->lastError());
                    return;
                }
                config_seq_ = seq;
                config_resend_at_ = now + kConfigResendPeriod;
            } else if (config_dirty_ && config_seq_.has_value() && now >= config_resend_at_) {
                // No ACK for pending configuration yet: resend with a fresh sequence.
                const std::uint16_t seq = nextSeq();
                const auto frame = encodeSetConfig(seq, config_);
                if (!link_->writeFrame(frame.data(), frame.size())) {
                    dropLink(now, link_->lastError().empty() ? "write failed" : link_->lastError());
                    return;
                }
                config_seq_ = seq;
                config_resend_at_ = now + kConfigResendPeriod;
            }
            if (config_dirty_) {
                // Never send steering under an unacknowledged configuration change.
                return;
            }
        }

        if (!link_->connected() || !link_ready_) {
            return;
        }

        const double target = desiredPosition(now);
        const auto frame = encodeSetSteer(nextSeq(), target);
        if (!link_->writeFrame(frame.data(), frame.size())) {
            dropLink(now, link_->lastError().empty() ? "write failed" : link_->lastError());
        }
    }

    std::string input_mode_;
    std::string servo_position_topic_;
    std::string ackermann_topic_;
    std::string serial_port_;
    int serial_baudrate_ = 115200;
    SteeringConfig config_{};

    rclcpp::Subscription<Float64>::SharedPtr servo_sub_;
    rclcpp::Subscription<AckermannDriveStamped>::SharedPtr ackermann_sub_;
    rclcpp::Publisher<Float64>::SharedPtr applied_position_pub_;
    rclcpp::Publisher<UInt16>::SharedPtr applied_pulse_pub_;
    rclcpp::Publisher<Bool>::SharedPtr failsafe_pub_;
    rclcpp::Publisher<Bool>::SharedPtr link_ready_pub_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::unique_ptr<SerialLink> link_;

    std::optional<double> last_input_value_;
    std::optional<Clock::time_point> last_input_time_;
    bool stale_reported_ = false;

    std::uint16_t seq_ = 0;
    bool link_ready_ = false;
    bool config_dirty_ = true;
    std::optional<std::uint16_t> config_seq_;
    Clock::time_point config_resend_at_{};
    Clock::time_point last_rx_time_{};
    Clock::time_point next_connect_attempt_{};
    Clock::time_point last_error_log_time_{};
    bool no_device_logged_ = false;
    std::optional<TelemetryPayload> last_telemetry_;
    std::uint64_t telemetry_count_ = 0;
    std::uint64_t steer_acks_ = 0;
    std::uint64_t steer_nacks_ = 0;
    bool firmware_version_logged_ = false;
    bool shutdown_done_ = false;
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    std::shared_ptr<DamviSteeringNode> node;
    try {
        node = std::make_shared<DamviSteeringNode>();
        rclcpp::spin(node);
    } catch (const std::exception& exc) {
        RCLCPP_FATAL(rclcpp::get_logger("damvi_steering_node"), "damvi_steering_node stopped: %s", exc.what());
        if (node) {
            node->shutdownActuator();
        }
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
        return 1;
    }
    if (node) {
        node->shutdownActuator();
    }
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    return 0;
}

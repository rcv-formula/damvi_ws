// damvi_steering_rp2350 - RP2350-Zero servo steering actuator firmware (C++17)
//
// Receives normalized VESC steering commands over USB CDC and generates the
// matching hobby-servo PWM on GPIO15 (PCB marking "15" on the Waveshare
// RP2350-Zero). Only steering is handled here; traction motors stay on VESC.
//
// Safety behaviour:
//   - PWM starts at the neutral pulse as soon as the MCU boots.
//   - Onboard WS2812 status LED (GPIO16) is lit green while firmware runs.
//   - If valid steering frames stop arriving for servo_timeout_ms, the output
//     returns to neutral (also covers USB disconnect / ROS node crash).
//   - Malformed frames are rejected (CRC-16, length and value checks).
//   - SET_CONFIG is applied atomically only if it passes validation.
//
// SPDX-License-Identifier: MIT
#include "damvi_steering/protocol.hpp"
#include "damvi_steering/steering.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <optional>

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "pico/status_led.h"
#include "pico/stdlib.h"
#include "pico/stdio/driver.h"
#include "pico/stdio_usb.h"
#include "pico/time.h"

namespace {

using damvi::protocol::AckPayload;
using damvi::protocol::ConfigPayload;
using damvi::protocol::Frame;
using damvi::protocol::Parser;
using damvi::protocol::Status;
using damvi::protocol::TelemetryPayload;
using damvi::steering::Config;

constexpr std::uint32_t kServoPin = 15u;  // PCB marking "15" on Waveshare RP2350-Zero
constexpr std::uint32_t kTelemetryPeriodMs = 100u;
constexpr std::uint32_t kMaxRxBytesPerLoop = 512u;
// WS2812 on GPIO16 is the board's colored status LED (PICO_DEFAULT_WS2812_PIN).
constexpr bool kEnableStatusLed = true;
constexpr std::uint32_t kStatusLedColor = PICO_COLORED_STATUS_LED_COLOR_FROM_RGB(0x00, 0x60, 0x18);  // dim green

class ServoActuator {
public:
    ServoActuator() {
        config_ = Config{};  // VESC/red_damvi-compatible defaults
        failsafe_active_ = true;
        last_error_ = Status::Ok;
    }

    // Bring up the servo output first: hold neutral even while USB enumerates.
    void beginHardware() {
        initStatusLed();
        configurePwm(config_.pwm_frequency_hz);
        setOutputPosition(config_.neutral_position, false);
    }

    void beginProtocol() {
        parser_.reset();
        tx_seq_ = 0;
        next_telemetry_ms_ = 0;
    }

    void runForever() {
        for (;;) {
            // Bounded RX drain keeps the failsafe deadline responsive under floods.
            for (std::uint32_t i = 0; i < kMaxRxBytesPerLoop; ++i) {
                const int received = getchar_timeout_us(0);
                if (received < 0) {
                    break;
                }
                const auto frame = parser_.feed(static_cast<std::uint8_t>(received));
                if (frame.has_value()) {
                    ++good_frames_;
                    handleFrame(*frame);
                }
            }

            serviceFailsafe();

            const std::uint32_t now_ms = to_ms_since_boot(get_absolute_time());
            if (static_cast<std::int32_t>(now_ms - next_telemetry_ms_) >= 0) {
                sendTelemetry();
                next_telemetry_ms_ = now_ms + kTelemetryPeriodMs;
            }
            tight_loop_contents();
        }
    }

private:
    struct PwmRuntime {
        std::uint32_t slice = 0;
        std::uint32_t channel = 0;
        std::uint32_t tick_hz = 0;
        std::uint32_t period_ticks = 0;
        std::uint32_t actual_frequency_hz_x100 = 0;
    };

    void initStatusLed() {
        led_ready_ = false;
        if constexpr (kEnableStatusLed) {
            if (status_led_init() && colored_status_led_supported()) {
                led_ready_ = true;
                // Light the onboard WS2812 steadily as a power/actuator-ready indicator.
                (void)colored_status_led_set_on_with_color(kStatusLedColor);
            }
        }
    }

    bool ledIsOn() const {
        if (!led_ready_) {
            return false;
        }
        return colored_status_led_get_state();
    }

    std::uint8_t statusFlags() const {
        std::uint8_t flags = damvi::protocol::kFlagOutputEnabled;
        if (failsafe_active_) {
            flags |= damvi::protocol::kFlagFailsafeActive;
        }
        if (have_steer_) {
            flags |= damvi::protocol::kFlagSteerReceived;
        }
        if (stdio_usb_connected()) {
            flags |= damvi::protocol::kFlagUsbConnected;
        }
        if (ledIsOn()) {
            flags |= damvi::protocol::kFlagStatusLedOn;
        }
        return flags;
    }

    void sendFrame(std::uint8_t type, std::uint16_t seq, const void* payload, std::uint16_t length) {
        if (!stdio_usb_connected()) {
            return;
        }
        std::array<std::uint8_t, damvi::protocol::kMaxFrame> frame{};
        const std::size_t frame_length = damvi::protocol::encode(type, seq, payload, length, frame);
        if (frame_length > 0u) {
            // CR/LF translation is disabled in main(); stdio_usb gives raw CDC bytes.
            stdio_usb.out_chars(reinterpret_cast<const char*>(frame.data()), static_cast<int>(frame_length));
        }
    }

    void sendAck(std::uint8_t acked_type, std::uint16_t seq, Status status) {
        AckPayload ack{};
        ack.acked_type = acked_type;
        ack.status = status;
        ack.applied_pulse_us = applied_pulse_us_;
        ack.applied_position = applied_position_;
        ack.pwm_frequency_hz = config_.pwm_frequency_hz;
        ack.flags = statusFlags();
        ack.reserved = 0;
        sendFrame(damvi::protocol::kMsgAck, seq, &ack, sizeof(ack));
    }

    void sendTelemetry() {
        TelemetryPayload msg{};
        msg.uptime_ms = to_ms_since_boot(get_absolute_time());
        msg.flags = statusFlags();
        msg.last_error = last_error_;
        msg.fw_version = damvi::protocol::kFirmwareVersion;
        msg.applied_pulse_us = applied_pulse_us_;
        msg.applied_position = applied_position_;
        msg.servo_min = config_.servo_min;
        msg.servo_max = config_.servo_max;
        msg.neutral_position = config_.neutral_position;
        msg.pwm_frequency_hz = config_.pwm_frequency_hz;
        msg.pulse_min_us = config_.pulse_min_us;
        msg.pulse_max_us = config_.pulse_max_us;
        msg.servo_timeout_ms = config_.servo_timeout_ms;
        msg.good_frames = good_frames_;
        msg.crc_errors = parser_.crcErrors();
        sendFrame(damvi::protocol::kMsgTelemetry, tx_seq_++, &msg, sizeof(msg));
    }

    void configurePwm(std::uint16_t frequency_hz) {
        pwm_.slice = pwm_gpio_to_slice_num(kServoPin);
        pwm_.channel = pwm_gpio_to_channel(kServoPin);

        const std::uint32_t sys_hz = clock_get_hz(clk_sys);
        pwm_.tick_hz = damvi::steering::pwmTickHz(sys_hz);
        pwm_.period_ticks = damvi::steering::pwmPeriodTicks(pwm_.tick_hz, frequency_hz);
        if (pwm_.period_ticks == 0u) {
            pwm_.period_ticks = 1u;
        } else if (pwm_.period_ticks > 65536u) {
            pwm_.period_ticks = 65536u;
        }
        pwm_.actual_frequency_hz_x100 =
            damvi::steering::actualPwmFrequencyHzX100(pwm_.tick_hz, pwm_.period_ticks);

        gpio_set_function(kServoPin, GPIO_FUNC_PWM);

        pwm_config hw_config = pwm_get_default_config();
        pwm_config_set_clkdiv(&hw_config, static_cast<float>(damvi::steering::kPwmClockDivider));
        pwm_config_set_clkdiv_mode(&hw_config, PWM_DIV_FREE_RUNNING);
        pwm_config_set_wrap(&hw_config, static_cast<std::uint16_t>(pwm_.period_ticks - 1u));
        pwm_init(pwm_.slice, &hw_config, false);
        pwm_set_chan_level(pwm_.slice, pwm_.channel, 0u);
        pwm_set_enabled(pwm_.slice, true);
    }

    // clip=true clamps requested to servo limits; clip=false is used for the
    // already validated neutral position (or exact applied value).
    void setOutputPosition(float requested, bool clip) {
        float applied = requested;
        if (clip) {
            (void)damvi::steering::clampPosition(config_, requested, &applied);
        }
        applied_position_ = applied;
        applied_pulse_us_ = damvi::steering::positionToPulseUs(config_, applied);
        pwm_level_ = damvi::steering::pulseToLevel(applied_pulse_us_, pwm_.tick_hz, pwm_.period_ticks);
        pwm_set_chan_level(pwm_.slice, pwm_.channel, static_cast<std::uint16_t>(pwm_level_));
    }

    // Re-applies the currently effective steering target after boot/config change.
    void refreshOutput() {
        if (!have_steer_ || failsafe_active_) {
            setOutputPosition(config_.neutral_position, false);
        } else {
            setOutputPosition(last_requested_position_, true);
        }
    }

    void enterFailsafe() {
        failsafe_active_ = true;
        setOutputPosition(config_.neutral_position, false);
    }

    void handleSetSteer(const Frame& frame) {
        if (frame.length != damvi::protocol::kSetSteerPayloadSize) {
            last_error_ = Status::ErrLength;
            sendAck(damvi::protocol::kMsgSetSteer, frame.seq, Status::ErrLength);
            return;
        }
        float requested = 0.0f;
        std::memcpy(&requested, frame.payload.data(), sizeof(requested));
        if (!std::isfinite(requested)) {
            last_error_ = Status::ErrValue;
            sendAck(damvi::protocol::kMsgSetSteer, frame.seq, Status::ErrValue);
            return;
        }

        float applied = 0.0f;
        (void)damvi::steering::clampPosition(config_, requested, &applied);
        last_requested_position_ = requested;
        have_steer_ = true;
        failsafe_active_ = false;
        last_command_time_ = get_absolute_time();
        last_error_ = Status::Ok;
        setOutputPosition(applied, false);
        sendAck(damvi::protocol::kMsgSetSteer, frame.seq, Status::Ok);
    }

    void handleSetConfig(const Frame& frame) {
        if (frame.length != damvi::protocol::kSetConfigPayloadSize) {
            last_error_ = Status::ErrLength;
            sendAck(damvi::protocol::kMsgSetConfig, frame.seq, Status::ErrLength);
            return;
        }
        ConfigPayload payload{};
        std::memcpy(&payload, frame.payload.data(), sizeof(payload));
        Config candidate{};
        candidate.pwm_frequency_hz = payload.pwm_frequency_hz;
        candidate.pulse_min_us = payload.pulse_min_us;
        candidate.pulse_max_us = payload.pulse_max_us;
        candidate.servo_timeout_ms = payload.servo_timeout_ms;
        candidate.servo_min = payload.servo_min;
        candidate.servo_max = payload.servo_max;
        candidate.neutral_position = payload.neutral_position;

        if (!damvi::steering::validate(candidate).ok) {
            // Reject atomically: previous config, PWM and applied position stay intact.
            last_error_ = Status::ErrConfig;
            sendAck(damvi::protocol::kMsgSetConfig, frame.seq, Status::ErrConfig);
            return;
        }

        const std::uint16_t previous_frequency = config_.pwm_frequency_hz;
        config_ = candidate;
        if (config_.pwm_frequency_hz != previous_frequency) {
            configurePwm(config_.pwm_frequency_hz);
        }
        refreshOutput();
        last_error_ = Status::Ok;
        sendAck(damvi::protocol::kMsgSetConfig, frame.seq, Status::Ok);
    }

    void handleFrame(const Frame& frame) {
        switch (frame.type) {
        case damvi::protocol::kMsgSetSteer:
            handleSetSteer(frame);
            break;
        case damvi::protocol::kMsgSetConfig:
            handleSetConfig(frame);
            break;
        case damvi::protocol::kMsgPing:
            if (frame.length != 0u) {
                last_error_ = Status::ErrLength;
                sendAck(damvi::protocol::kMsgPing, frame.seq, Status::ErrLength);
            } else {
                sendAck(damvi::protocol::kMsgPing, frame.seq, Status::Ok);
            }
            break;
        default:
            last_error_ = Status::ErrUnsupported;
            sendAck(frame.type, frame.seq, Status::ErrUnsupported);
            break;
        }
    }

    void serviceFailsafe() {
        if (!have_steer_ || failsafe_active_ || config_.servo_timeout_ms == 0u) {
            return;
        }
        const auto elapsed_us = static_cast<std::uint64_t>(
            absolute_time_diff_us(last_command_time_, get_absolute_time()));
        if (elapsed_us >= static_cast<std::uint64_t>(config_.servo_timeout_ms) * 1000ULL) {
            enterFailsafe();
        }
    }

    Config config_{};
    PwmRuntime pwm_{};
    Parser parser_{};

    float applied_position_ = 0.0f;
    std::uint16_t applied_pulse_us_ = 0;
    std::uint32_t pwm_level_ = 0;

    float last_requested_position_ = 0.0f;
    bool have_steer_ = false;
    bool failsafe_active_ = true;
    absolute_time_t last_command_time_{};
    Status last_error_ = Status::Ok;

    bool led_ready_ = false;
    std::uint32_t good_frames_ = 0;
    std::uint16_t tx_seq_ = 0;
    std::uint32_t next_telemetry_ms_ = 0;
};

}  // namespace

int main() {
    // Servo output and status LED come up before USB enumeration completes.
    static ServoActuator actuator;
    actuator.beginHardware();

    stdio_usb_init();
    stdio_set_translate_crlf(&stdio_usb, false);
    actuator.beginProtocol();
    actuator.runForever();
}

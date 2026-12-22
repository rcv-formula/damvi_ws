// Steering calibration and PWM mapping implementation (portable C++17).
// SPDX-License-Identifier: MIT
#include "damvi_steering/steering.hpp"

#include <cmath>

namespace damvi::steering {

ValidationResult SteeringConfig::validate() const noexcept {
    if (!std::isfinite(steering_angle_to_servo_gain) || !std::isfinite(steering_angle_to_servo_offset)) {
        return {false, "steering_angle_to_servo_gain/offset must be finite"};
    }
    if (!std::isfinite(servo_min) || !std::isfinite(servo_max) || !std::isfinite(neutral_position)) {
        return {false, "servo limits must be finite"};
    }
    if (!(servo_min >= 0.0 && servo_min < 1.0)) {
        return {false, "servo_min must be in [0, 1)"};
    }
    if (!(servo_max > 0.0 && servo_max <= 1.0)) {
        return {false, "servo_max must be in (0, 1]"};
    }
    if (servo_min >= servo_max) {
        return {false, "servo_min must be smaller than servo_max"};
    }
    if (neutral_position < servo_min || neutral_position > servo_max) {
        return {false, "neutral_position must lie inside [servo_min, servo_max]"};
    }
    if (pwm_frequency_hz < kMinPwmFrequencyHz || pwm_frequency_hz > kMaxPwmFrequencyHz) {
        return {false, "pwm_frequency_hz must be in [40, 400]"};
    }
    if (!(kMinPulseUs <= pulse_min_us && pulse_min_us < pulse_max_us && pulse_max_us <= kMaxPulseUs)) {
        return {false, "pulse widths must satisfy 500 <= pulse_min_us < pulse_max_us <= 2500"};
    }
    if (static_cast<std::int64_t>(pulse_max_us) * pwm_frequency_hz * 1000 > static_cast<std::int64_t>(kMaxDutyPermille) * 1000000) {
        return {false, "pulse_max_us leaves less than 5% off-time at this PWM frequency (max duty 95%)"};
    }
    if (servo_timeout_ms < 0 || servo_timeout_ms > kMaxServoTimeoutMs) {
        return {false, "servo_timeout_ms must be in [0, 60000] (0 disables firmware timeout)"};
    }
    if (!std::isfinite(command_timeout_s) || command_timeout_s < 0.0 || command_timeout_s > kMaxCommandTimeoutS) {
        return {false, "command_timeout_s must be in [0, 60] (0 holds the last command)"};
    }
    if (!std::isfinite(command_rate_hz) || command_rate_hz < kMinCommandRateHz || command_rate_hz > kMaxCommandRateHz) {
        return {false, "command_rate_hz must be in [1, 200]"};
    }
    return {true, "ok"};
}

std::optional<double> SteeringConfig::clipped(double position) const noexcept {
    if (!std::isfinite(position)) {
        return std::nullopt;
    }
    if (position < servo_min) {
        return servo_min;
    }
    if (position > servo_max) {
        return servo_max;
    }
    return position;
}

std::optional<double> SteeringConfig::angleToNormalized(double steering_angle) const noexcept {
    if (!std::isfinite(steering_angle)) {
        return std::nullopt;
    }
    const double normalized = steering_angle_to_servo_gain * steering_angle + steering_angle_to_servo_offset;
    if (!std::isfinite(normalized)) {
        return std::nullopt;
    }
    return normalized;
}

int SteeringConfig::positionToPulseUs(double applied) const noexcept {
    if (std::isnan(applied)) {
        applied = neutral_position;
    } else if (applied < servo_min) {
        applied = servo_min;
    } else if (applied > servo_max) {
        applied = servo_max;
    }
    const double span = static_cast<double>(pulse_max_us - pulse_min_us);
    const double pulse = static_cast<double>(pulse_min_us) + applied * span;
    return static_cast<int>(std::floor(pulse + 0.5));
}

bool isDynamicParameter(const std::string& name) {
    return name == "steering_angle_to_servo_gain" || name == "steering_angle_to_servo_offset" ||
           name == "servo_min" || name == "servo_max" || name == "neutral_position" ||
           name == "pwm_frequency_hz" || name == "pulse_min_us" || name == "pulse_max_us" ||
           name == "servo_timeout_ms" || name == "command_timeout_s";
}

}  // namespace damvi::steering

// Steering calibration and PWM mapping for the DAMVI ROS 2 steering bridge (C++17).
//
// SPDX-License-Identifier: MIT
//
// Defaults and formulas intentionally match red_damvi's existing VESC steering path:
//   ackermann_to_vesc : normalized = steering_angle_to_servo_gain * angle
//                                   + steering_angle_to_servo_offset
//   vesc_driver       : normalized clipped to [servo_min, servo_max]
//   VESC pwm_servo.c  : 50 Hz, pulse_us = pulse_min_us + normalized * (pulse_max_us - pulse_min_us)
//                       with VESC defaults 1000..2000 us (center 1500 us).
#pragma once

#include <cstdint>
#include <optional>
#include <string>

namespace damvi::steering {

inline constexpr double kDefaultGain = -0.52;
inline constexpr double kDefaultOffset = 0.50;
inline constexpr double kDefaultServoMin = 0.15;
inline constexpr double kDefaultServoMax = 0.85;
inline constexpr double kDefaultNeutralPosition = 0.50;
inline constexpr int kDefaultPwmFrequencyHz = 50;
inline constexpr int kDefaultPulseMinUs = 1000;
inline constexpr int kDefaultPulseMaxUs = 2000;
inline constexpr int kDefaultServoTimeoutMs = 500;
inline constexpr double kDefaultCommandTimeoutS = 0.5;
inline constexpr double kDefaultCommandRateHz = 50.0;

inline constexpr int kMinPwmFrequencyHz = 40;
inline constexpr int kMaxPwmFrequencyHz = 400;
inline constexpr int kMinPulseUs = 500;
inline constexpr int kMaxPulseUs = 2500;
inline constexpr int kMaxServoTimeoutMs = 60000;
inline constexpr int kMaxDutyPermille = 950;
inline constexpr double kMaxCommandTimeoutS = 60.0;
inline constexpr double kMinCommandRateHz = 1.0;
inline constexpr double kMaxCommandRateHz = 200.0;

struct ValidationResult {
    bool ok;
    std::string reason;
};

// All steering-related parameters. The first nine names/defaults are identical
// to red_damvi's f1tenth_stack/config/vesc.yaml steering entries or VESC
// firmware servo constants; command_timeout_s/command_rate_hz are ROS-side
// safety/transport settings.
struct SteeringConfig {
    double steering_angle_to_servo_gain = kDefaultGain;
    double steering_angle_to_servo_offset = kDefaultOffset;
    double servo_min = kDefaultServoMin;
    double servo_max = kDefaultServoMax;
    double neutral_position = kDefaultNeutralPosition;
    int pwm_frequency_hz = kDefaultPwmFrequencyHz;
    int pulse_min_us = kDefaultPulseMinUs;
    int pulse_max_us = kDefaultPulseMaxUs;
    int servo_timeout_ms = kDefaultServoTimeoutMs;
    double command_timeout_s = kDefaultCommandTimeoutS;
    double command_rate_hz = kDefaultCommandRateHz;

    ValidationResult validate() const noexcept;

    // Clips a finite normalized VESC servo position to [servo_min, servo_max].
    std::optional<double> clipped(double position) const noexcept;

    // ackermann_to_vesc formula; returned value is NOT clipped (call clipped()).
    std::optional<double> angleToNormalized(double steering_angle) const noexcept;

    // Same linear map as VESC pwm_servo_set_servo_out, rounded half-up to integer microseconds.
    int positionToPulseUs(double applied) const noexcept;
};

// Parameters that may be changed at runtime with `ros2 param set`.
bool isDynamicParameter(const std::string& name);

}  // namespace damvi::steering

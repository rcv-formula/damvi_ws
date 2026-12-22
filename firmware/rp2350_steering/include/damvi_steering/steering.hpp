// damvi_steering_rp2350 - steering / PWM mapping shared by firmware and host tests.
//
// Mapping mirrors the VESC steering path used by red_damvi:
//   ackermann_to_vesc : normalized = gain * steering_angle + offset   (ROS node, optional angle mode)
//   vesc_driver       : normalized clipped to [servo_min, servo_max]  (ROS node + firmware)
//   VESC pwm_servo.c  : 50 Hz, pulse_us = 1000 + normalized * (2000 - 1000)
//
// SPDX-License-Identifier: MIT
#pragma once

#include <cstdint>

namespace damvi::steering {

// VESC firmware defaults (conf_general.h) and red_damvi vesc.yaml defaults.
inline constexpr std::uint16_t kDefaultPwmFrequencyHz = 50u;
inline constexpr std::uint16_t kDefaultPulseMinUs = 1000u;
inline constexpr std::uint16_t kDefaultPulseMaxUs = 2000u;
inline constexpr float kDefaultServoMin = 0.15f;
inline constexpr float kDefaultServoMax = 0.85f;
inline constexpr float kDefaultNeutralPosition = 0.50f;
inline constexpr std::uint16_t kDefaultServoTimeoutMs = 500u;

// Safe adjustable ranges enforced by the firmware.
inline constexpr std::uint16_t kMinPwmFrequencyHz = 40u;
inline constexpr std::uint16_t kMaxPwmFrequencyHz = 400u;
inline constexpr std::uint16_t kMinPulseUs = 500u;
inline constexpr std::uint16_t kMaxPulseUs = 2500u;
inline constexpr std::uint16_t kMaxServoTimeoutMs = 60000u;
inline constexpr std::uint32_t kMaxDutyPermille = 950u;  // max pulse duty 95 %
inline constexpr std::uint32_t kNominalSystemClockHz = 150000000u;

// RP2350 clk_sys = 150 MHz / divider 100 -> 1.5 MHz PWM counter (0.667 us/tick).
inline constexpr std::uint32_t kPwmClockDivider = 100u;

struct Config {
    std::uint16_t pwm_frequency_hz = kDefaultPwmFrequencyHz;
    std::uint16_t pulse_min_us = kDefaultPulseMinUs;
    std::uint16_t pulse_max_us = kDefaultPulseMaxUs;
    std::uint16_t servo_timeout_ms = kDefaultServoTimeoutMs;
    float servo_min = kDefaultServoMin;
    float servo_max = kDefaultServoMax;
    float neutral_position = kDefaultNeutralPosition;
};

struct ValidationResult {
    bool ok;
    const char* reason;
};

// Returns ok=true or ok=false with a static human-readable reason.
ValidationResult validate(const Config& config) noexcept;

// Clips a finite normalized VESC servo position to [servo_min, servo_max].
// Returns false for NaN/Inf and leaves *applied untouched in that case.
bool clampPosition(const Config& config, float requested, float* applied) noexcept;

// Converts an already clipped normalized position to a pulse in microseconds,
// rounded half-up. Defensively clamps out-of-range/NaN input again.
std::uint16_t positionToPulseUs(const Config& config, float applied) noexcept;

// PWM counter rate for a system clock with the fixed divider.
constexpr std::uint32_t pwmTickHz(std::uint32_t sys_hz) noexcept { return sys_hz / kPwmClockDivider; }

// Counter ticks per PWM period (wrap + 1), rounded to nearest.
std::uint32_t pwmPeriodTicks(std::uint32_t tick_hz, std::uint16_t frequency_hz) noexcept;

// Compare level for a pulse in microseconds; always <= period_ticks - 1.
std::uint32_t pulseToLevel(std::uint16_t pulse_us, std::uint32_t tick_hz, std::uint32_t period_ticks) noexcept;

// Exact PWM frequency achieved with integer tick rounding (for telemetry/tests).
std::uint32_t actualPwmFrequencyHzX100(std::uint32_t tick_hz, std::uint32_t period_ticks) noexcept;

}  // namespace damvi::steering

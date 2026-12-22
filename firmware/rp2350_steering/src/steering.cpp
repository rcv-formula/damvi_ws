// damvi_steering_rp2350 - steering / PWM mapping (portable C++17, no SDK dependency).
// SPDX-License-Identifier: MIT
#include "damvi_steering/steering.hpp"

#include <cmath>

namespace damvi::steering {

ValidationResult validate(const Config& c) noexcept {
    const char* why = nullptr;

    if (c.pwm_frequency_hz < kMinPwmFrequencyHz || c.pwm_frequency_hz > kMaxPwmFrequencyHz) {
        why = "pwm_frequency_hz out of range";
    } else if (c.pulse_min_us < kMinPulseUs || c.pulse_max_us > kMaxPulseUs ||
               c.pulse_min_us >= c.pulse_max_us) {
        why = "pulse_min_us/pulse_max_us out of range";
    } else if (!std::isfinite(c.servo_min) || !std::isfinite(c.servo_max) ||
               !std::isfinite(c.neutral_position)) {
        why = "servo limits must be finite";
    } else if (c.servo_min < 0.0f || c.servo_max > 1.0f || c.servo_min >= c.servo_max) {
        why = "servo_min/servo_max out of range";
    } else if (c.neutral_position < c.servo_min || c.neutral_position > c.servo_max) {
        why = "neutral_position must be inside servo limits";
    } else if (c.servo_timeout_ms > kMaxServoTimeoutMs) {
        why = "servo_timeout_ms out of range";
    } else if (static_cast<std::uint64_t>(c.pulse_max_us) * c.pwm_frequency_hz * 1000ULL >
               static_cast<std::uint64_t>(kMaxDutyPermille) * 1000000ULL) {
        why = "pulse_max_us leaves less than 5% off-time at this frequency";
    } else if (pwmPeriodTicks(pwmTickHz(kNominalSystemClockHz), c.pwm_frequency_hz) > 65536u) {
        why = "pwm_frequency_hz too low for 16-bit period";
    }

    return {why == nullptr, why != nullptr ? why : "ok"};
}

bool clampPosition(const Config& config, float requested, float* applied) noexcept {
    if (!std::isfinite(requested)) {
        return false;
    }
    float value = requested;
    if (value < config.servo_min) {
        value = config.servo_min;
    } else if (value > config.servo_max) {
        value = config.servo_max;
    }
    if (applied != nullptr) {
        *applied = value;
    }
    return true;
}

std::uint16_t positionToPulseUs(const Config& config, float applied) noexcept {
    // Input is normally already clipped; clamp again defensively against misuse.
    if (std::isnan(applied)) {
        applied = config.neutral_position;
    } else if (applied < config.servo_min) {
        applied = config.servo_min;
    } else if (applied > config.servo_max) {
        applied = config.servo_max;
    }
    const float span = static_cast<float>(config.pulse_max_us) - static_cast<float>(config.pulse_min_us);
    const float pulse = static_cast<float>(config.pulse_min_us) + applied * span;
    return static_cast<std::uint16_t>(pulse + 0.5f);  // non-negative, round half up
}

std::uint32_t pwmPeriodTicks(std::uint32_t tick_hz, std::uint16_t frequency_hz) noexcept {
    if (frequency_hz == 0u) {
        return 0u;
    }
    return (tick_hz + static_cast<std::uint32_t>(frequency_hz) / 2u) / static_cast<std::uint32_t>(frequency_hz);
}

std::uint32_t pulseToLevel(std::uint16_t pulse_us, std::uint32_t tick_hz, std::uint32_t period_ticks) noexcept {
    if (period_ticks == 0u) {
        return 0u;
    }
    const std::uint64_t numerator = static_cast<std::uint64_t>(pulse_us) * static_cast<std::uint64_t>(tick_hz);
    std::uint32_t level = static_cast<std::uint32_t>((numerator + 500000ULL) / 1000000ULL);
    if (level >= period_ticks) {
        level = period_ticks - 1u;
    }
    return level;
}

std::uint32_t actualPwmFrequencyHzX100(std::uint32_t tick_hz, std::uint32_t period_ticks) noexcept {
    if (period_ticks == 0u) {
        return 0u;
    }
    const std::uint64_t numerator = static_cast<std::uint64_t>(tick_hz) * 100ULL + period_ticks / 2u;
    return static_cast<std::uint32_t>(numerator / period_ticks);
}

}  // namespace damvi::steering

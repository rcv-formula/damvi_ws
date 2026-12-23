// DAMVI steering calibration: normalized VESC servo position -> pulse width in microseconds.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace damvi::steering {

// red_damvi vesc.yaml defaults for the normalized steering limits.
inline constexpr double kDefaultServoMin = 0.15;
inline constexpr double kDefaultServoMax = 0.85;
// DAMVI SRX B200 bench calibration (linkage disconnected): 750..2250 us.
inline constexpr std::int64_t kDefaultPulseMinUs = 750;
inline constexpr std::int64_t kDefaultPulseMaxUs = 2250;
inline constexpr double kDefaultCommandTimeoutS = 0.25;

inline constexpr std::int64_t kMinPulseUs = 500;
inline constexpr std::int64_t kMaxPulseUs = 2500;

inline bool validLimits(double servo_min, double servo_max, std::int64_t pulse_min_us,
                        std::int64_t pulse_max_us) noexcept {
    return std::isfinite(servo_min) && std::isfinite(servo_max) && 0.0 <= servo_min &&
           servo_min <= servo_max && servo_max <= 1.0 && kMinPulseUs <= pulse_min_us &&
           pulse_min_us < pulse_max_us && pulse_max_us <= kMaxPulseUs;
}

inline double clampPosition(double position, double servo_min, double servo_max) noexcept {
    return std::min(std::max(position, servo_min), servo_max);
}

// VESC-style linear map: pulse_min + clipped_position * (pulse_max - pulse_min), rounded half-up.
inline int positionToPulseUs(double position, double servo_min, double servo_max,
                             std::int64_t pulse_min_us, std::int64_t pulse_max_us) noexcept {
    const double clipped = clampPosition(position, servo_min, servo_max);
    const double pulse = static_cast<double>(pulse_min_us) + clipped * static_cast<double>(pulse_max_us - pulse_min_us);
    return static_cast<int>(std::floor(pulse + 0.5));
}

}  // namespace damvi::steering

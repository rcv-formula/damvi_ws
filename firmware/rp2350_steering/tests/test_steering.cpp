// Host unit tests for the portable C++ steering/PWM core (no Pico SDK needed).
// Build: g++ -std=c++17 -Wall -Wextra -Iinclude tests/test_steering.cpp src/steering.cpp -o test_steering
#include "damvi_steering/steering.hpp"

#include <cmath>
#include <cstdio>
#include <limits>
#include <string>

using damvi::steering::Config;

namespace {
int g_failures = 0;

#define CHECK(cond)                                                           \
    do {                                                                      \
        if (!(cond)) {                                                        \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
            ++g_failures;                                                     \
        }                                                                     \
    } while (false)

bool nearU16(std::uint16_t a, std::uint16_t b, int tolerance) {
    return std::abs(static_cast<int>(a) - static_cast<int>(b)) <= tolerance;
}

void testDefaults() {
    Config c;
    const auto result = damvi::steering::validate(c);
    CHECK(result.ok);
    CHECK(std::string(result.reason) == "ok");
    CHECK(c.pwm_frequency_hz == 50);
    CHECK(c.pulse_min_us == 1000);
    CHECK(c.pulse_max_us == 2000);
    CHECK(c.servo_timeout_ms == 500);
    CHECK(std::fabs(c.servo_min - 0.15f) < 1e-7f);
    CHECK(std::fabs(c.servo_max - 0.85f) < 1e-7f);
    CHECK(std::fabs(c.neutral_position - 0.50f) < 1e-7f);
}

void testClampAndPulse() {
    Config c;
    float applied = 0.0f;

    CHECK(damvi::steering::clampPosition(c, 0.5f, &applied));
    CHECK(std::fabs(applied - 0.5f) < 1e-7f);
    CHECK(damvi::steering::positionToPulseUs(c, applied) == 1500u);

    CHECK(damvi::steering::clampPosition(c, 0.0f, &applied));
    CHECK(std::fabs(applied - 0.15f) < 1e-7f);
    CHECK(damvi::steering::positionToPulseUs(c, applied) == 1150u);

    CHECK(damvi::steering::clampPosition(c, 1.0f, &applied));
    CHECK(std::fabs(applied - 0.85f) < 1e-7f);
    CHECK(damvi::steering::positionToPulseUs(c, applied) == 1850u);

    CHECK(damvi::steering::clampPosition(c, 0.3f, &applied));
    CHECK(std::fabs(applied - 0.3f) < 1e-7f);
    CHECK(damvi::steering::positionToPulseUs(c, applied) == 1300u);

    // red_damvi: angle = 0.5 rad, gain -0.52, offset 0.50 => normalized 0.24.
    const float normalized = -0.52f * 0.5f + 0.50f;
    CHECK(damvi::steering::clampPosition(c, normalized, &applied));
    CHECK(nearU16(damvi::steering::positionToPulseUs(c, applied), 1240u, 1));

    CHECK(!damvi::steering::clampPosition(c, std::numeric_limits<float>::quiet_NaN(), &applied));
    CHECK(!damvi::steering::clampPosition(c, std::numeric_limits<float>::infinity(), &applied));
    CHECK(!damvi::steering::clampPosition(c, -std::numeric_limits<float>::infinity(), &applied));

    // Defensive clamping inside the pulse converter.
    CHECK(damvi::steering::positionToPulseUs(c, -5.0f) == 1150u);
    CHECK(damvi::steering::positionToPulseUs(c, 5.0f) == 1850u);
    CHECK(damvi::steering::positionToPulseUs(c, std::numeric_limits<float>::quiet_NaN()) == 1500u);

    // Full VESC 0..1 range maps linearly to 1000..2000 us.
    c.servo_min = 0.0f;
    c.servo_max = 1.0f;
    for (int i = 0; i <= 1000; ++i) {
        const float position = static_cast<float>(i) / 1000.0f;
        CHECK(damvi::steering::positionToPulseUs(c, position) == static_cast<std::uint16_t>(1000 + i));
    }
    c.pulse_min_us = 600;
    c.pulse_max_us = 2400;
    CHECK(damvi::steering::positionToPulseUs(c, 0.5f) == 1500u);
    CHECK(damvi::steering::positionToPulseUs(c, 0.0f) == 600u);
    CHECK(damvi::steering::positionToPulseUs(c, 1.0f) == 2400u);
}

void testPwmMath() {
    const std::uint32_t tick_hz = damvi::steering::pwmTickHz(150000000u);
    CHECK(tick_hz == 1500000u);

    const std::uint32_t period = damvi::steering::pwmPeriodTicks(tick_hz, 50u);
    CHECK(period == 30000u);  // 20.000 ms, wrap = 29999
    CHECK(1500000u / period == 50u);

    CHECK(damvi::steering::pulseToLevel(1000u, tick_hz, period) == 1500u);
    CHECK(damvi::steering::pulseToLevel(1500u, tick_hz, period) == 2250u);
    CHECK(damvi::steering::pulseToLevel(2000u, tick_hz, period) == 3000u);
    CHECK(damvi::steering::pulseToLevel(1150u, tick_hz, period) == 1725u);
    CHECK(damvi::steering::pulseToLevel(1850u, tick_hz, period) == 2775u);
    CHECK(damvi::steering::pulseToLevel(2500u, tick_hz, period) == 3750u);
    // At 400 Hz a 2500 us pulse is 100 % duty; the level must stay addressable.
    CHECK(damvi::steering::pulseToLevel(2500u, tick_hz, 3750u) == 3749u);
    CHECK(damvi::steering::pulseToLevel(1500u, tick_hz, 0u) == 0u);

    // Other supported rates keep an exact integer-tick period at 150 MHz.
    CHECK(damvi::steering::pwmPeriodTicks(tick_hz, 40u) == 37500u);
    CHECK(damvi::steering::pwmPeriodTicks(tick_hz, 100u) == 15000u);
    CHECK(damvi::steering::pwmPeriodTicks(tick_hz, 200u) == 7500u);
    CHECK(damvi::steering::pwmPeriodTicks(tick_hz, 400u) == 3750u);
    CHECK(damvi::steering::pwmPeriodTicks(tick_hz, 333u) == 4505u);
    CHECK(damvi::steering::pwmPeriodTicks(tick_hz, 0u) == 0u);
    CHECK(damvi::steering::actualPwmFrequencyHzX100(tick_hz, 30000u) == 5000u);
    CHECK(damvi::steering::actualPwmFrequencyHzX100(tick_hz, 0u) == 0u);
}

void testValidation() {
    Config c;

#define EXPECT_INVALID(mutation)                                           \
    do {                                                                   \
        c = Config{};                                                      \
        mutation;                                                          \
        const auto result = damvi::steering::validate(c);                  \
        CHECK(!result.ok);                                                 \
        CHECK(std::string(result.reason) != "ok");                         \
    } while (false)

    EXPECT_INVALID(c.pwm_frequency_hz = 39);
    EXPECT_INVALID(c.pwm_frequency_hz = 401);
    EXPECT_INVALID(c.pwm_frequency_hz = 0);
    EXPECT_INVALID(c.pulse_min_us = 499);
    EXPECT_INVALID(c.pulse_max_us = 2501);
    EXPECT_INVALID(c.pulse_min_us = 1500; c.pulse_max_us = 1500);
    EXPECT_INVALID(c.pulse_min_us = 1800; c.pulse_max_us = 1700);
    EXPECT_INVALID(c.servo_min = -0.1f);
    EXPECT_INVALID(c.servo_max = 1.1f);
    EXPECT_INVALID(c.servo_min = 0.6f; c.servo_max = 0.6f);
    EXPECT_INVALID(c.servo_min = 0.6f; c.servo_max = 0.4f; c.neutral_position = 0.5f);
    EXPECT_INVALID(c.neutral_position = 0.10f);  // below servo_min
    EXPECT_INVALID(c.neutral_position = 0.90f);  // above servo_max
    EXPECT_INVALID(c.servo_min = std::numeric_limits<float>::quiet_NaN());
    EXPECT_INVALID(c.neutral_position = std::numeric_limits<float>::infinity());
    EXPECT_INVALID(c.servo_timeout_ms = 60001);
    EXPECT_INVALID(c.pwm_frequency_hz = 400; c.pulse_max_us = 2500);  // > 95 % duty

    // Boundary values that remain valid.
    c = Config{};
    c.pwm_frequency_hz = 40;
    CHECK(damvi::steering::validate(c).ok);
    c.pwm_frequency_hz = 400;
    CHECK(damvi::steering::validate(c).ok);
    c = Config{};
    c.servo_timeout_ms = 0;
    CHECK(damvi::steering::validate(c).ok);  // failsafe timeout disabled
    c.servo_timeout_ms = 60000;
    CHECK(damvi::steering::validate(c).ok);
    c = Config{};
    c.pulse_min_us = 500;
    c.pulse_max_us = 2500;
    CHECK(damvi::steering::validate(c).ok);
    c.pwm_frequency_hz = 400;
    c.pulse_max_us = 2375;
    CHECK(damvi::steering::validate(c).ok);  // exactly 95 % duty
    c.pulse_max_us = 2376;
    CHECK(!damvi::steering::validate(c).ok);
#undef EXPECT_INVALID
}
}  // namespace

int main() {
    testDefaults();
    testClampAndPulse();
    testPwmMath();
    testValidation();
    if (g_failures == 0) {
        std::printf("test_steering (C++): all checks passed\n");
        return 0;
    }
    std::printf("test_steering (C++): %d failure(s)\n", g_failures);
    return 1;
}

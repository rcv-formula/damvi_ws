// GoogleTest unit tests for the C++ steering calibration logic (no ROS runtime needed).
// SPDX-License-Identifier: MIT
#include "damvi_steering/steering.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <limits>

using damvi::steering::SteeringConfig;

TEST(SteeringConfig, DefaultsMatchRedDamviVescConfigAndFirmware)
{
  const SteeringConfig c;
  EXPECT_DOUBLE_EQ(c.steering_angle_to_servo_gain, -0.52);
  EXPECT_DOUBLE_EQ(c.steering_angle_to_servo_offset, 0.50);
  EXPECT_DOUBLE_EQ(c.servo_min, 0.15);
  EXPECT_DOUBLE_EQ(c.servo_max, 0.85);
  EXPECT_EQ(c.neutral_position, 0.50);
  // VESC firmware conf_general.h: SERVO_OUT_RATE_HZ 50, pulses 1000..2000 us.
  EXPECT_EQ(c.pwm_frequency_hz, 50);
  EXPECT_EQ(c.pulse_min_us, 1000);
  EXPECT_EQ(c.pulse_max_us, 2000);
  EXPECT_EQ(c.servo_timeout_ms, 500);
  EXPECT_EQ(c.command_timeout_s, 0.5);
  EXPECT_EQ(c.command_rate_hz, 50.0);
  const auto result = c.validate();
  EXPECT_TRUE(result.ok);
  EXPECT_EQ(result.reason, "ok");
}

TEST(SteeringConfig, NormalizedTopicMappingMatchesVesc)
{
  const SteeringConfig c;
  ASSERT_TRUE(c.clipped(0.5).has_value());
  EXPECT_DOUBLE_EQ(*c.clipped(0.5), 0.5);
  EXPECT_EQ(c.positionToPulseUs(0.5), 1500);
  EXPECT_EQ(c.positionToPulseUs(*c.clipped(0.0)), 1150);   // clipped to servo_min 0.15
  EXPECT_EQ(c.positionToPulseUs(*c.clipped(1.0)), 1850);   // clipped to servo_max 0.85
  EXPECT_EQ(c.positionToPulseUs(0.3), 1300);
  // Out-of-range finite upstream values are clipped, not wrapped or rejected.
  EXPECT_DOUBLE_EQ(*c.clipped(-3.2), 0.15);
  EXPECT_DOUBLE_EQ(*c.clipped(7.5), 0.85);

  // Full 0..1 range is the VESC 1000..2000 us linear mapping.
  SteeringConfig wide;
  wide.servo_min = 0.0;
  wide.servo_max = 1.0;
  ASSERT_TRUE(wide.validate().ok);
  for (int i = 0; i <= 1000; ++i) {
    EXPECT_EQ(wide.positionToPulseUs(static_cast<double>(i) / 1000.0), 1000 + i);
  }

  // Alternative pulse range / frequency keep the same normalized semantics.
  SteeringConfig alternative;
  alternative.pwm_frequency_hz = 333;
  alternative.pulse_min_us = 600;
  alternative.pulse_max_us = 2400;
  alternative.servo_min = 0.0;
  alternative.servo_max = 1.0;
  ASSERT_TRUE(alternative.validate().ok);
  EXPECT_EQ(alternative.positionToPulseUs(0.5), 1500);
  EXPECT_EQ(alternative.positionToPulseUs(0.0), 600);
  EXPECT_EQ(alternative.positionToPulseUs(1.0), 2400);
}

TEST(SteeringConfig, AckermannToVescConversionForOptionalAngleMode)
{
  const SteeringConfig c;
  ASSERT_TRUE(c.angleToNormalized(0.0).has_value());
  EXPECT_DOUBLE_EQ(*c.angleToNormalized(0.0), 0.5);
  ASSERT_TRUE(c.angleToNormalized(0.5).has_value());
  EXPECT_NEAR(*c.angleToNormalized(0.5), 0.24, 1e-12);
  ASSERT_TRUE(c.angleToNormalized(-0.5).has_value());
  EXPECT_NEAR(*c.angleToNormalized(-0.5), 0.76, 1e-12);
  EXPECT_EQ(c.positionToPulseUs(*c.clipped(*c.angleToNormalized(0.5))), 1240);
  EXPECT_EQ(c.positionToPulseUs(*c.clipped(*c.angleToNormalized(-0.5))), 1760);
  // Large angles exceed the steering calibration range and clip like vesc_driver.
  EXPECT_EQ(c.positionToPulseUs(*c.clipped(*c.angleToNormalized(1.0))), 1150);
  EXPECT_EQ(c.positionToPulseUs(*c.clipped(*c.angleToNormalized(-1.0))), 1850);

  // Tuning gain/offset changes the optional angle mapping, not the normalized-topic path.
  SteeringConfig tuned;
  tuned.steering_angle_to_servo_gain = -1.0;
  tuned.steering_angle_to_servo_offset = 0.52;
  ASSERT_TRUE(tuned.angleToNormalized(0.2).has_value());
  EXPECT_NEAR(*tuned.angleToNormalized(0.2), 0.32, 1e-12);
  EXPECT_EQ(tuned.positionToPulseUs(*tuned.clipped(*tuned.angleToNormalized(0.2))), 1320);
}

TEST(SteeringConfig, RejectsNonFiniteInputs)
{
  const SteeringConfig c;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (double bad : {nan, inf, -inf}) {
    EXPECT_FALSE(c.clipped(bad).has_value());
    EXPECT_FALSE(c.angleToNormalized(bad).has_value());
  }
  // A huge finite angle whose gain*angle+offset overflows double is also rejected.
  SteeringConfig huge_gain;
  huge_gain.steering_angle_to_servo_gain = 1e308;
  EXPECT_FALSE(huge_gain.angleToNormalized(1e10).has_value());
  // Defensive handling inside the pulse mapper.
  EXPECT_EQ(c.positionToPulseUs(nan), 1500);
  EXPECT_EQ(c.positionToPulseUs(-5.0), 1150);
  EXPECT_EQ(c.positionToPulseUs(5.0), 1850);
}

TEST(SteeringConfig, ValidationLimitsMirrorFirmware)
{
  const SteeringConfig base;
  auto invalid = [&base](const std::function<void(SteeringConfig&)>& mutate) {
    SteeringConfig c = base;
    mutate(c);
    const auto result = c.validate();
    EXPECT_FALSE(result.ok);
    EXPECT_NE(result.reason, "ok");
  };

  invalid([](SteeringConfig& c) { c.pwm_frequency_hz = 39; });
  invalid([](SteeringConfig& c) { c.pwm_frequency_hz = 401; });
  invalid([](SteeringConfig& c) { c.pulse_min_us = 499; });
  invalid([](SteeringConfig& c) { c.pulse_max_us = 2501; });
  invalid([](SteeringConfig& c) { c.pulse_min_us = 1500; c.pulse_max_us = 1500; });
  invalid([](SteeringConfig& c) { c.pulse_min_us = 1800; c.pulse_max_us = 1700; });
  invalid([](SteeringConfig& c) { c.servo_min = -0.1; });
  invalid([](SteeringConfig& c) { c.servo_max = 1.1; });
  invalid([](SteeringConfig& c) { c.servo_min = 0.6; c.servo_max = 0.6; });
  invalid([](SteeringConfig& c) { c.servo_min = 0.6; c.servo_max = 0.4; c.neutral_position = 0.5; });
  invalid([](SteeringConfig& c) { c.neutral_position = 0.10; });
  invalid([](SteeringConfig& c) { c.neutral_position = 0.90; });
  invalid([](SteeringConfig& c) { c.servo_timeout_ms = 60001; });
  invalid([](SteeringConfig& c) { c.servo_timeout_ms = -1; });
  invalid([](SteeringConfig& c) { c.command_timeout_s = -0.1; });
  invalid([](SteeringConfig& c) { c.command_timeout_s = 60.1; });
  invalid([](SteeringConfig& c) { c.command_rate_hz = 0.0; });
  invalid([](SteeringConfig& c) { c.command_rate_hz = 201.0; });
  invalid([](SteeringConfig& c) { c.pwm_frequency_hz = 400; c.pulse_max_us = 2500; });  // >95 % duty
  invalid([](SteeringConfig& c) { c.servo_min = std::numeric_limits<double>::quiet_NaN(); });
  invalid([](SteeringConfig& c) { c.steering_angle_to_servo_gain = std::numeric_limits<double>::infinity(); });
  invalid([](SteeringConfig& c) { c.command_timeout_s = std::numeric_limits<double>::quiet_NaN(); });

  auto valid = [&base](const std::function<void(SteeringConfig&)>& mutate) {
    SteeringConfig c = base;
    mutate(c);
    EXPECT_TRUE(c.validate().ok) << c.validate().reason;
  };
  valid([](SteeringConfig& c) { c.pwm_frequency_hz = 40; });
  valid([](SteeringConfig& c) { c.pwm_frequency_hz = 400; });
  valid([](SteeringConfig& c) { c.servo_timeout_ms = 0; });
  valid([](SteeringConfig& c) { c.servo_timeout_ms = 60000; });
  valid([](SteeringConfig& c) { c.command_timeout_s = 0.0; });
  valid([](SteeringConfig& c) { c.command_timeout_s = 60.0; });
  valid([](SteeringConfig& c) { c.pulse_min_us = 500; c.pulse_max_us = 2500; });
  valid([](SteeringConfig& c) { c.pwm_frequency_hz = 400; c.pulse_min_us = 500; c.pulse_max_us = 2375; });
  invalid([](SteeringConfig& c) { c.pwm_frequency_hz = 400; c.pulse_min_us = 500; c.pulse_max_us = 2376; });
}

TEST(SteeringConfig, DynamicParameterNames)
{
  for (const char* name : {"steering_angle_to_servo_gain", "steering_angle_to_servo_offset", "servo_min",
                           "servo_max", "neutral_position", "pwm_frequency_hz", "pulse_min_us",
                           "pulse_max_us", "servo_timeout_ms", "command_timeout_s"}) {
    EXPECT_TRUE(damvi::steering::isDynamicParameter(name)) << name;
  }
  for (const char* name : {"serial_port", "input_mode", "command_rate_hz", "servo_position_topic",
                           "ackermann_topic", "serial_baudrate"}) {
    EXPECT_FALSE(damvi::steering::isDynamicParameter(name)) << name;
  }
}

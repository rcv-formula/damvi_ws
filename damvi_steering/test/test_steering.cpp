// GoogleTest unit tests for DAMVI steering calibration mapping (pure C++17, no ROS runtime).
#include "damvi_steering/steering_math.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace steering = damvi::steering;

TEST(SteeringMath, DefaultsFollowVescLimitsAndB200Calibration)
{
  EXPECT_DOUBLE_EQ(steering::kDefaultServoMin, 0.15);
  EXPECT_DOUBLE_EQ(steering::kDefaultServoMax, 0.85);
  EXPECT_EQ(steering::kDefaultPulseMinUs, 750);
  EXPECT_EQ(steering::kDefaultPulseMaxUs, 2250);
  EXPECT_DOUBLE_EQ(steering::kDefaultCommandTimeoutS, 0.25);
  EXPECT_TRUE(steering::validLimits(0.15, 0.85, 750, 2250));
}

TEST(SteeringMath, NormalizedTopicMappingUsesMeasuredPulseEndpoints)
{
  constexpr double lo = steering::kDefaultServoMin;
  constexpr double hi = steering::kDefaultServoMax;
  constexpr auto pmin = steering::kDefaultPulseMinUs;
  constexpr auto pmax = steering::kDefaultPulseMaxUs;
  // VESC normalized positions are clipped to vesc.yaml servo limits, then mapped to 750..2250 us.
  EXPECT_EQ(steering::positionToPulseUs(0.15, lo, hi, pmin, pmax), 975);
  EXPECT_EQ(steering::positionToPulseUs(0.50, lo, hi, pmin, pmax), 1500);
  EXPECT_EQ(steering::positionToPulseUs(0.85, lo, hi, pmin, pmax), 2025);
  EXPECT_EQ(steering::positionToPulseUs(0.24, lo, hi, pmin, pmax), 1110);  // angle +0.5 rad upstream -> 0.24
  EXPECT_EQ(steering::positionToPulseUs(0.76, lo, hi, pmin, pmax), 1890);  // angle -0.5 rad upstream -> 0.76
  // Out-of-range finite values are clipped to [servo_min, servo_max].
  EXPECT_EQ(steering::positionToPulseUs(-3.0, lo, hi, pmin, pmax), 975);
  EXPECT_EQ(steering::positionToPulseUs(5.0, lo, hi, pmin, pmax), 2025);
  // Full normalized range maps linearly to the measured endpoints themselves.
  EXPECT_EQ(steering::positionToPulseUs(0.0, 0.0, 1.0, pmin, pmax), 750);
  EXPECT_EQ(steering::positionToPulseUs(1.0, 0.0, 1.0, pmin, pmax), 2250);
  // Pulse settings are configurable, e.g. the stock VESC 1000..2000 us output.
  EXPECT_EQ(steering::positionToPulseUs(0.5, lo, hi, 1000, 2000), 1500);
  EXPECT_EQ(steering::positionToPulseUs(0.15, lo, hi, 1000, 2000), 1150);
  // Fixed center limit is allowed.
  EXPECT_EQ(steering::positionToPulseUs(0.24, 0.5, 0.5, pmin, pmax), 1500);
}

TEST(SteeringMath, LimitsValidationMatchesFirmwareAcceptanceRange)
{
  EXPECT_TRUE(steering::validLimits(0.0, 1.0, 500, 2500));
  EXPECT_TRUE(steering::validLimits(0.5, 0.5, 750, 2250));
  EXPECT_FALSE(steering::validLimits(-0.1, 0.85, 750, 2250));
  EXPECT_FALSE(steering::validLimits(0.85, 0.15, 750, 2250));
  EXPECT_FALSE(steering::validLimits(0.15, 1.01, 750, 2250));
  EXPECT_FALSE(steering::validLimits(0.15, 0.85, 499, 2250));
  EXPECT_FALSE(steering::validLimits(0.15, 0.85, 750, 2501));
  EXPECT_FALSE(steering::validLimits(0.15, 0.85, 2250, 2250));
  EXPECT_FALSE(steering::validLimits(std::numeric_limits<double>::quiet_NaN(), 0.85, 750, 2250));
}

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "agrobot_hardware/ultrasonic_line.hpp"

using agrobot_hardware::parse_ultrasonic_line;

TEST(UltrasonicLine, ParsesALineFromTheRobot)
{
  std::array<double, 3> r{};
  ASSERT_TRUE(parse_ultrasonic_line("$US,17246,326,2735,764*31\r", r));
  EXPECT_DOUBLE_EQ(r[0], 0.326);
  EXPECT_DOUBLE_EQ(r[1], 2.735);
  EXPECT_DOUBLE_EQ(r[2], 0.764);
}

TEST(UltrasonicLine, NoEchoIsInfinity)
{
  std::array<double, 3> r{};
  ASSERT_TRUE(parse_ultrasonic_line("$US,5,463,-1,1686*17", r));
  EXPECT_TRUE(std::isinf(r[1]));
}

TEST(UltrasonicLine, RejectsBrokenAndForeignLines)
{
  std::array<double, 3> r{};
  EXPECT_FALSE(parse_ultrasonic_line("$US,17246,326,2735,764*32", r));    // bad checksum
  EXPECT_FALSE(parse_ultrasonic_line("$US,17246,326,27", r));             // cut off
  EXPECT_FALSE(parse_ultrasonic_line("rst:0x15 (USB_UART_CHIP_RESET)", r));
  EXPECT_FALSE(parse_ultrasonic_line("", r));
}

TEST(UltrasonicLine, PublishedRangeClampsToTheUsefulReach)
{
  using agrobot_hardware::published_range;
  EXPECT_DOUBLE_EQ(published_range(0.3, 0.5), 0.3);
  EXPECT_DOUBLE_EQ(published_range(1.2, 0.5), 0.5);
  EXPECT_DOUBLE_EQ(published_range(std::numeric_limits<double>::infinity(), 0.5), 0.5);
}

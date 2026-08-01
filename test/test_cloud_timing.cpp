#include <gtest/gtest.h>

#include <limits>

#include "rfans_driver/cloud_timing.hpp"

TEST(CloudTiming, UsesFirstPointAsScanStart)
{
  constexpr int64_t scan_end_ns = 1'000'000'000'000LL;
  constexpr float first_point_us = 2'000'000.0F;
  constexpr float last_point_us = 2'100'000.0F;

  const int64_t scan_start_ns = rfans_driver::scan_start_time_ns(
    scan_end_ns, first_point_us, last_point_us);

  EXPECT_EQ(scan_start_ns, scan_end_ns - 100'000'000LL);
  EXPECT_DOUBLE_EQ(
    rfans_driver::point_timestamp_seconds(scan_start_ns, first_point_us, first_point_us),
    999.9);
  EXPECT_DOUBLE_EQ(
    rfans_driver::point_timestamp_seconds(scan_start_ns, first_point_us, last_point_us),
    1000.0);
}

TEST(CloudTiming, PreservesUnorderedPointOffsets)
{
  constexpr int64_t scan_start_ns = 10'000'000'000LL;
  constexpr float first_point_us = 500.0F;

  EXPECT_DOUBLE_EQ(
    rfans_driver::point_timestamp_seconds(scan_start_ns, first_point_us, 50'500.0F),
    10.05);
}

TEST(CloudTiming, FallsBackToEndStampForInvalidBounds)
{
  constexpr int64_t scan_end_ns = 123'456'789LL;
  const float nan = std::numeric_limits<float>::quiet_NaN();

  EXPECT_EQ(rfans_driver::scan_start_time_ns(scan_end_ns, nan, 1.0F), scan_end_ns);
  EXPECT_EQ(rfans_driver::scan_start_time_ns(scan_end_ns, 2.0F, 1.0F), scan_end_ns);
}

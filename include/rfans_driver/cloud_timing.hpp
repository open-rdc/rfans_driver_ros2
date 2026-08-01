#pragma once

#include <cmath>
#include <cstdint>

namespace rfans_driver
{

inline int64_t scan_start_time_ns(
  int64_t scan_end_time_ns, float first_point_time_us, float last_point_time_us)
{
  if (!std::isfinite(first_point_time_us) || !std::isfinite(last_point_time_us) ||
    last_point_time_us < first_point_time_us)
  {
    return scan_end_time_ns;
  }

  const auto scan_duration_ns = static_cast<int64_t>(std::llround(
    (static_cast<double>(last_point_time_us) - static_cast<double>(first_point_time_us)) *
    1000.0));
  return scan_end_time_ns - scan_duration_ns;
}

inline double point_timestamp_seconds(
  int64_t scan_start_time_ns, float first_point_time_us, float point_time_us)
{
  return static_cast<double>(scan_start_time_ns) * 1e-9 +
         (static_cast<double>(point_time_us) - static_cast<double>(first_point_time_us)) * 1e-6;
}

}  // namespace rfans_driver

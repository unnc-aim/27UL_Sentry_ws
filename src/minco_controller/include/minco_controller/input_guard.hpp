#pragma once

#include <cmath>
#include <cstddef>

namespace minco_guard {

// At 20 Hz, tolerate up to four odometry periods. The path has N-1 intervals.
inline bool inputsFresh(double odom_age, double path_age, std::size_t samples, double rate)
{
  constexpr double odom_timeout = 0.20;
  return samples >= 2 && std::isfinite(rate) && rate > 0.0 &&
         odom_age >= 0.0 && odom_age < odom_timeout &&
         path_age >= 0.0 && path_age < static_cast<double>(samples - 1) / rate;
}

}  // namespace minco_guard

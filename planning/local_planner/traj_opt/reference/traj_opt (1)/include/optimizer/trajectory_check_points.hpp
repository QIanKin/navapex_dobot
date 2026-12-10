#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace diff_planner
{
// A sampled trajectory check must keep one nonempty group for every requested
// control-point interval. Callers index the result by that same interval id;
// shortening a partially populated vector silently drops unchecked space.
template <typename CheckPointGroups>
inline bool hasCompleteFiniteCheckPointGroups(const CheckPointGroups &groups,
                                              std::size_t expected_groups,
                                              double trajectory_duration)
{
  if (!std::isfinite(trajectory_duration) || trajectory_duration <= 0.0 ||
      groups.size() != expected_groups)
  {
    return false;
  }

  const double time_tolerance = 1e-9 * std::max(1.0, trajectory_duration);
  double previous_time = -time_tolerance;
  for (const auto &group : groups)
  {
    if (group.empty())
    {
      return false;
    }
    for (const auto &sample : group)
    {
      if (!std::isfinite(sample.first) || sample.first < 0.0 ||
          sample.first > trajectory_duration + time_tolerance ||
          sample.first + time_tolerance < previous_time || !sample.second.allFinite())
      {
        return false;
      }
      previous_time = sample.first;
    }
  }
  return true;
}
}  // namespace diff_planner

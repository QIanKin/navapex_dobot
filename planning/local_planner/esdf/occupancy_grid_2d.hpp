#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace navapex::local_planner::esdf
{

// ROS-free equivalent of the geometry and data carried by OccupancyGrid.
// origin is the lower-left cell corner in frame_id, before origin_yaw rotation.
struct OccupancyGrid2D
{
    std::string frame_id;
    std::int64_t stamp_nanoseconds = 0;
    double resolution = 0.05;
    int width = 0;
    int height = 0;
    double origin_x = 0.0;
    double origin_y = 0.0;
    double origin_yaw = 0.0;
    std::vector<std::int8_t> data;
};

} // namespace navapex::local_planner::esdf

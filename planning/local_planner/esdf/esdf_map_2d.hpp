#pragma once

#include "occupancy_grid_2d.hpp"

#include <Eigen/Core>
#include <opencv2/core.hpp>

namespace navapex::local_planner::esdf
{

struct EsdfConfig
{
    int occupied_threshold = 50;
    bool unknown_is_occupied = true;
};

class EsdfMap2D
{
public:
    explicit EsdfMap2D(const OccupancyGrid2D &grid, EsdfConfig config = {});

    void query(const Eigen::Vector2d &position, double &distance) const;
    void query(const Eigen::Vector2d &position, double &distance,
               Eigen::Vector2d &gradient) const;
    void querySmooth(const Eigen::Vector2d &position, double &distance) const;
    void querySmooth(const Eigen::Vector2d &position, double &distance,
                     Eigen::Vector2d &gradient) const;

    double resolution() const noexcept { return resolution_; }
    int width() const noexcept { return width_; }
    int height() const noexcept { return height_; }
    const Eigen::Vector2d &origin() const noexcept { return origin_; }
    double originYaw() const noexcept { return origin_yaw_; }
    const std::string &frameId() const noexcept { return frame_id_; }
    std::int64_t stampNanoseconds() const noexcept { return stamp_nanoseconds_; }

private:
    Eigen::Vector2d toGrid(const Eigen::Vector2d &position) const;
    Eigen::Vector2d gradientToWorld(const Eigen::Vector2d &gradient) const;

    Eigen::Vector2d origin_;
    double origin_yaw_ = 0.0;
    double resolution_ = 0.05;
    int width_ = 0;
    int height_ = 0;
    std::string frame_id_;
    std::int64_t stamp_nanoseconds_ = 0;
    cv::Mat distances_;
};

} // namespace navapex::local_planner::esdf

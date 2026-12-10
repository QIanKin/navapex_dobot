#include "esdf_map_2d.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace navapex::local_planner::esdf
{
namespace
{
constexpr std::size_t kMaximumCellCount = 4'000'000;

struct Interpolation
{
    double value = 0.0;
    Eigen::Vector2d gradient = Eigen::Vector2d::Zero();
};

Interpolation bilinear(const cv::Mat &field, const Eigen::Vector2d &sample,
                       double resolution)
{
    const int x = static_cast<int>(std::floor(sample.x()));
    const int y = static_cast<int>(std::floor(sample.y()));
    const double u = sample.x() - x;
    const double v = sample.y() - y;
    const double a = field.at<float>(y, x);
    const double b = field.at<float>(y, x + 1);
    const double c = field.at<float>(y + 1, x);
    const double d = field.at<float>(y + 1, x + 1);

    return {
        (1.0 - v) * ((1.0 - u) * a + u * b) +
            v * ((1.0 - u) * c + u * d),
        Eigen::Vector2d(((1.0 - v) * (b - a) + v * (d - c)) / resolution,
                        ((1.0 - u) * (c - a) + u * (d - b)) / resolution)};
}

Interpolation catmullRom(const cv::Mat &field, const Eigen::Vector2d &sample,
                         double resolution)
{
    const int x = static_cast<int>(std::floor(sample.x()));
    const int y = static_cast<int>(std::floor(sample.y()));
    const double t[2] = {sample.x() - x, sample.y() - y};
    double weight[2][4];
    double derivative[2][4];

    for (int axis = 0; axis < 2; ++axis)
    {
        const double t2 = t[axis] * t[axis];
        const double t3 = t2 * t[axis];
        weight[axis][0] = 0.5 * (-t3 + 2.0 * t2 - t[axis]);
        weight[axis][1] = 0.5 * (3.0 * t3 - 5.0 * t2 + 2.0);
        weight[axis][2] = 0.5 * (-3.0 * t3 + 4.0 * t2 + t[axis]);
        weight[axis][3] = 0.5 * (t3 - t2);
        derivative[axis][0] = 0.5 * (-3.0 * t2 + 4.0 * t[axis] - 1.0);
        derivative[axis][1] = 0.5 * (9.0 * t2 - 10.0 * t[axis]);
        derivative[axis][2] = 0.5 * (-9.0 * t2 + 8.0 * t[axis] + 1.0);
        derivative[axis][3] = 0.5 * (3.0 * t2 - 2.0 * t[axis]);
    }

    Interpolation result;
    for (int row = 0; row < 4; ++row)
    {
        for (int col = 0; col < 4; ++col)
        {
            const double value = field.at<float>(
                std::clamp(y + row - 1, 0, field.rows - 1),
                std::clamp(x + col - 1, 0, field.cols - 1));
            result.value += weight[0][col] * weight[1][row] * value;
            result.gradient.x() += derivative[0][col] * weight[1][row] * value;
            result.gradient.y() += weight[0][col] * derivative[1][row] * value;
        }
    }
    result.gradient /= resolution;
    return result;
}
} // namespace

EsdfMap2D::EsdfMap2D(const OccupancyGrid2D &grid, EsdfConfig config)
    : origin_(grid.origin_x, grid.origin_y), origin_yaw_(grid.origin_yaw),
      resolution_(grid.resolution), width_(grid.width), height_(grid.height),
      frame_id_(grid.frame_id), stamp_nanoseconds_(grid.stamp_nanoseconds)
{
    if (width_ < 2 || height_ < 2 ||
        static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_) > kMaximumCellCount ||
        grid.data.size() != static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_) ||
        !std::isfinite(resolution_) || resolution_ <= 0.0 || !origin_.allFinite() ||
        !std::isfinite(origin_yaw_) || config.occupied_threshold < 1 ||
        config.occupied_threshold > 100)
    {
        throw std::invalid_argument("Invalid 2D occupancy grid or ESDF configuration");
    }

    // Keep a one-cell occupied border so the distance transform also has a
    // well-defined obstacle when the rolling map ends in free space.
    cv::Mat free(height_ + 2, width_ + 2, CV_8UC1, cv::Scalar(0));
    for (int y = 0; y < height_; ++y)
    {
        for (int x = 0; x < width_; ++x)
        {
            const std::int8_t value = grid.data[static_cast<std::size_t>(y) * width_ + x];
            const bool unknown = value < 0;
            const bool occupied = unknown ? config.unknown_is_occupied :
                value >= config.occupied_threshold;
            free.at<unsigned char>(y + 1, x + 1) = occupied ? 0 : 255;
        }
    }

    cv::Mat occupied, distance_outside, distance_inside;
    cv::bitwise_not(free, occupied);
    cv::distanceTransform(free, distance_outside, cv::DIST_L2, cv::DIST_MASK_PRECISE);
    cv::distanceTransform(occupied, distance_inside, cv::DIST_L2, cv::DIST_MASK_PRECISE);

    distances_.create(free.size(), CV_32FC1);
    for (int y = 0; y < free.rows; ++y)
    {
        for (int x = 0; x < free.cols; ++x)
        {
            const bool is_free = free.at<unsigned char>(y, x) != 0;
            const double cell_distance = is_free ? distance_outside.at<float>(y, x) - 0.5 :
                0.5 - distance_inside.at<float>(y, x);
            distances_.at<float>(y, x) = static_cast<float>(cell_distance * resolution_);
        }
    }
}

Eigen::Vector2d EsdfMap2D::toGrid(const Eigen::Vector2d &position) const
{
    const double c = std::cos(origin_yaw_);
    const double s = std::sin(origin_yaw_);
    const Eigen::Vector2d delta = position - origin_;
    return Eigen::Vector2d(c * delta.x() + s * delta.y(),
                           -s * delta.x() + c * delta.y()) / resolution_;
}

Eigen::Vector2d EsdfMap2D::gradientToWorld(const Eigen::Vector2d &gradient) const
{
    const double c = std::cos(origin_yaw_);
    const double s = std::sin(origin_yaw_);
    return {c * gradient.x() - s * gradient.y(),
            s * gradient.x() + c * gradient.y()};
}

void EsdfMap2D::query(const Eigen::Vector2d &position, double &distance) const
{
    const Eigen::Vector2d grid = toGrid(position);
    const Eigen::Vector2d clamped(std::clamp(grid.x(), 0.0, static_cast<double>(width_)),
                                  std::clamp(grid.y(), 0.0, static_cast<double>(height_)));
    const Eigen::Vector2d sample = clamped + Eigen::Vector2d::Constant(0.5);
    distance = bilinear(distances_, sample, resolution_).value;

    const Eigen::Vector2d offset = (grid - clamped) * resolution_;
    distance -= offset.norm();
}

void EsdfMap2D::query(const Eigen::Vector2d &position, double &distance,
                      Eigen::Vector2d &gradient) const
{
    const Eigen::Vector2d grid = toGrid(position);
    const Eigen::Vector2d clamped(std::clamp(grid.x(), 0.0, static_cast<double>(width_)),
                                  std::clamp(grid.y(), 0.0, static_cast<double>(height_)));
    const Eigen::Vector2d sample = clamped + Eigen::Vector2d::Constant(0.5);
    const Interpolation value = bilinear(distances_, sample, resolution_);
    distance = value.value;
    gradient = value.gradient;

    const Eigen::Vector2d offset = (grid - clamped) * resolution_;
    const double outside = offset.norm();
    if (outside > 0.0)
    {
        distance -= outside;
        if (grid.x() != clamped.x()) gradient.x() = 0.0;
        if (grid.y() != clamped.y()) gradient.y() = 0.0;
        gradient -= offset / outside;
    }
    gradient = gradientToWorld(gradient);
}

void EsdfMap2D::querySmooth(const Eigen::Vector2d &position, double &distance) const
{
    const Eigen::Vector2d grid = toGrid(position);
    const Eigen::Vector2d sample = grid + Eigen::Vector2d::Constant(0.5);
    const Eigen::Vector2d clamped(std::clamp(sample.x(), -1.0, static_cast<double>(distances_.cols)),
                                  std::clamp(sample.y(), -1.0, static_cast<double>(distances_.rows)));
    distance = catmullRom(distances_, clamped, resolution_).value;

    const Eigen::Vector2d offset = (sample - clamped) * resolution_;
    const double outside = offset.norm();
    if (outside > 0.0)
        distance -= std::hypot(outside, resolution_) - resolution_;
}

void EsdfMap2D::querySmooth(const Eigen::Vector2d &position, double &distance,
                            Eigen::Vector2d &gradient) const
{
    const Eigen::Vector2d grid = toGrid(position);
    const Eigen::Vector2d sample = grid + Eigen::Vector2d::Constant(0.5);
    const Eigen::Vector2d clamped(std::clamp(sample.x(), -1.0, static_cast<double>(distances_.cols)),
                                  std::clamp(sample.y(), -1.0, static_cast<double>(distances_.rows)));
    const Interpolation value = catmullRom(distances_, clamped, resolution_);
    distance = value.value;
    gradient = value.gradient;

    const Eigen::Vector2d offset = (sample - clamped) * resolution_;
    const double outside = offset.norm();
    if (outside > 0.0)
    {
        const double scale = std::hypot(outside, resolution_);
        distance -= scale - resolution_;
        if (sample.x() != clamped.x()) gradient.x() = 0.0;
        if (sample.y() != clamped.y()) gradient.y() = 0.0;
        gradient -= offset / scale;
    }
    gradient = gradientToWorld(gradient);
}

} // namespace navapex::local_planner::esdf

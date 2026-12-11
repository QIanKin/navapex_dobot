#pragma once

#include <Eigen/Core>

#include <array>
#include <string>

namespace navapex::local_planner::esdf
{
class EsdfMap2D;
}

namespace navapex::local_planner::robot_model
{

struct RobotLimits
{
    double min_linear_velocity = -0.25;
    double max_linear_velocity = 0.50;
    double max_linear_acceleration = 1.0;
    double max_angular_velocity = 1.0;
    double max_angular_acceleration = 1.5;
    double max_centripetal_acceleration = 1.0;
};

struct RectangleModelConfig
{
    double length = 0.90;
    double width = 0.50;
    double circle_softmin_temperature = 0.01;
    RobotLimits limits;
};

struct FootprintClearance
{
    double distance = 0.0;
    Eigen::Vector3d pose_gradient = Eigen::Vector3d::Zero();
    int nearest_circle = -1;
};

class RectangleModel
{
public:
    explicit RectangleModel(RectangleModelConfig config = {});
    static RectangleModel fromJson(const std::string &path);

    double length() const noexcept { return length_; }
    double width() const noexcept { return width_; }
    double circleRadius() const noexcept { return circle_radius_; }
    double radius() const noexcept { return enclosing_radius_; }
    const RobotLimits &limits() const noexcept { return limits_; }
    const std::array<Eigen::Vector2d, 6> &circleCenters() const noexcept
    {
        return circle_centers_;
    }

    // The smooth minimum is conservative and has an analytic gradient for L-BFGS.
    FootprintClearance clearanceSmooth(const Eigen::Vector2d &position, double yaw,
                                      const esdf::EsdfMap2D &esdf) const;
    std::array<FootprintClearance, 6> circleClearancesSmooth(
        const Eigen::Vector2d &position, double yaw, const esdf::EsdfMap2D &esdf) const;
    // Validation uses the actual nearest of the six circles.
    FootprintClearance clearance(const Eigen::Vector2d &position, double yaw,
                                 const esdf::EsdfMap2D &esdf) const;
    std::array<FootprintClearance, 6> circleClearances(
        const Eigen::Vector2d &position, double yaw, const esdf::EsdfMap2D &esdf) const;

private:
    double length_;
    double width_;
    double circle_softmin_temperature_;
    double circle_radius_;
    double enclosing_radius_;
    RobotLimits limits_;
    std::array<Eigen::Vector2d, 6> circle_centers_;
};

} // namespace navapex::local_planner::robot_model

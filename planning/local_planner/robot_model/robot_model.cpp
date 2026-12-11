#include "robot_model.hpp"

#include "../esdf/esdf_map_2d.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace navapex::local_planner::robot_model
{
namespace
{
struct CircleDistance
{
    double value;
    Eigen::Vector2d gradient;
    double yaw_gradient;
};

CircleDistance circleDistance(const Eigen::Vector2d &position, double yaw,
                              const Eigen::Vector2d &center, double radius,
                              const esdf::EsdfMap2D &esdf, bool smooth)
{
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const Eigen::Vector2d rotated(c * center.x() - s * center.y(),
                                  s * center.x() + c * center.y());
    const Eigen::Vector2d world_center = position + rotated;

    CircleDistance result;
    if (smooth)
        esdf.querySmooth(world_center, result.value, result.gradient);
    else
        esdf.query(world_center, result.value, result.gradient);
    result.value -= radius;

    const Eigen::Vector2d rotated_derivative(-s * center.x() - c * center.y(),
                                              c * center.x() - s * center.y());
    result.yaw_gradient = result.gradient.dot(rotated_derivative);
    return result;
}

FootprintClearance evaluate(const std::array<Eigen::Vector2d, 6> &centers,
                            double radius, const Eigen::Vector2d &position,
                            double yaw, const esdf::EsdfMap2D &esdf, bool smooth,
                            double temperature)
{
    std::array<CircleDistance, 6> distances;
    double minimum = std::numeric_limits<double>::infinity();
    int nearest = 0;
    for (int i = 0; i < static_cast<int>(centers.size()); ++i)
    {
        distances[i] = circleDistance(position, yaw, centers[i], radius, esdf, smooth);
        if (distances[i].value < minimum)
        {
            minimum = distances[i].value;
            nearest = i;
        }
    }

    FootprintClearance result;
    result.nearest_circle = nearest;
    if (!smooth)
    {
        result.distance = minimum;
        result.pose_gradient << distances[nearest].gradient, distances[nearest].yaw_gradient;
        return result;
    }

    double normalization = 0.0;
    std::array<double, 6> weights{};
    for (int i = 0; i < static_cast<int>(centers.size()); ++i)
    {
        weights[i] = std::exp(-(distances[i].value - minimum) / temperature);
        normalization += weights[i];
    }
    result.distance = minimum - temperature * std::log(normalization);
    result.pose_gradient.setZero();
    for (int i = 0; i < static_cast<int>(centers.size()); ++i)
    {
        const double weight = weights[i] / normalization;
        result.pose_gradient.head<2>() += weight * distances[i].gradient;
        result.pose_gradient.z() += weight * distances[i].yaw_gradient;
    }
    return result;
}
} // namespace

RectangleModel::RectangleModel(RectangleModelConfig config)
    : length_(config.length), width_(config.width),
      circle_softmin_temperature_(config.circle_softmin_temperature),
      circle_radius_(std::hypot(config.length / 6.0, config.width / 4.0)),
      enclosing_radius_(0.0),
      limits_(config.limits)
{
    if (!std::isfinite(length_) || length_ <= 0.0 || !std::isfinite(width_) || width_ <= 0.0 ||
        !std::isfinite(circle_softmin_temperature_) || circle_softmin_temperature_ <= 0.0)
        throw std::invalid_argument("Rectangle dimensions and soft-min temperature must be positive");
    if (!std::isfinite(limits_.min_linear_velocity) ||
        !std::isfinite(limits_.max_linear_velocity) ||
        limits_.min_linear_velocity > limits_.max_linear_velocity ||
        limits_.max_linear_velocity <= 0.0 ||
        !std::isfinite(limits_.max_linear_acceleration) || limits_.max_linear_acceleration <= 0.0 ||
        !std::isfinite(limits_.max_angular_velocity) || limits_.max_angular_velocity <= 0.0 ||
        !std::isfinite(limits_.max_angular_acceleration) || limits_.max_angular_acceleration <= 0.0 ||
        !std::isfinite(limits_.max_centripetal_acceleration) ||
        limits_.max_centripetal_acceleration <= 0.0)
        throw std::invalid_argument("Robot motion limits must be finite and positive");

    int index = 0;
    for (int row = 0; row < 2; ++row)
    {
        const double y = row == 0 ? -width_ / 4.0 : width_ / 4.0;
        for (int column = 0; column < 3; ++column)
        {
            const double x = (column - 1) * length_ / 3.0;
            circle_centers_[index++] = {x, y};
        }
    }
    for (const auto &center : circle_centers_)
        enclosing_radius_ = std::max(enclosing_radius_, center.norm() + circle_radius_);
}

RectangleModel RectangleModel::fromJson(const std::string &path)
{
    std::ifstream stream(path);
    if (!stream)
        throw std::invalid_argument("Cannot open robot model config: " + path);

    const auto json = nlohmann::json::parse(stream);
    RectangleModelConfig config;
    config.length = json.value("length", config.length);
    config.width = json.value("width", config.width);
    config.circle_softmin_temperature = json.value(
        "circle_softmin_temperature", config.circle_softmin_temperature);
    if (json.contains("limits"))
    {
        const auto &limits = json.at("limits");
        config.limits.min_linear_velocity = limits.value(
            "min_linear_velocity", config.limits.min_linear_velocity);
        config.limits.max_linear_velocity = limits.value(
            "max_linear_velocity", config.limits.max_linear_velocity);
        config.limits.max_linear_acceleration = limits.value(
            "max_linear_acceleration",
            limits.value("linear_acceleration", config.limits.max_linear_acceleration));
        config.limits.max_angular_velocity = limits.value(
            "angular_velocity", config.limits.max_angular_velocity);
        config.limits.max_angular_acceleration = limits.value(
            "angular_acceleration", config.limits.max_angular_acceleration);
        config.limits.max_centripetal_acceleration = limits.value(
            "centripetal_acceleration", config.limits.max_centripetal_acceleration);
    }
    return RectangleModel(config);
}

FootprintClearance RectangleModel::clearanceSmooth(const Eigen::Vector2d &position, double yaw,
                                                    const esdf::EsdfMap2D &esdf) const
{
    return evaluate(circle_centers_, circle_radius_, position, yaw, esdf, true,
                    circle_softmin_temperature_);
}

std::array<FootprintClearance, 6> RectangleModel::circleClearancesSmooth(
    const Eigen::Vector2d &position, double yaw, const esdf::EsdfMap2D &esdf) const
{
    std::array<FootprintClearance, 6> clearances;
    for (std::size_t index = 0; index < circle_centers_.size(); ++index)
    {
        const auto distance = circleDistance(position, yaw, circle_centers_[index],
                                              circle_radius_, esdf, true);
        clearances[index].distance = distance.value;
        clearances[index].pose_gradient << distance.gradient, distance.yaw_gradient;
        clearances[index].nearest_circle = static_cast<int>(index);
    }
    return clearances;
}

FootprintClearance RectangleModel::clearance(const Eigen::Vector2d &position, double yaw,
                                              const esdf::EsdfMap2D &esdf) const
{
    return evaluate(circle_centers_, circle_radius_, position, yaw, esdf, false,
                    circle_softmin_temperature_);
}

std::array<FootprintClearance, 6> RectangleModel::circleClearances(
    const Eigen::Vector2d &position, double yaw, const esdf::EsdfMap2D &esdf) const
{
    std::array<FootprintClearance, 6> clearances;
    for (std::size_t index = 0; index < circle_centers_.size(); ++index)
    {
        const auto distance = circleDistance(position, yaw, circle_centers_[index],
                                              circle_radius_, esdf, false);
        clearances[index].distance = distance.value;
        clearances[index].pose_gradient << distance.gradient, distance.yaw_gradient;
        clearances[index].nearest_circle = static_cast<int>(index);
    }
    return clearances;
}

} // namespace navapex::local_planner::robot_model

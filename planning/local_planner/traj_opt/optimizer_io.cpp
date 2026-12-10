#include "optimizer_io.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace navapex::local_planner::traj_opt
{
DDRTrajectory::DDRTrajectory(poly_traj::Trajectory<2> sigma, Pose2D start_pose,
                             double integration_step)
    : sigma_(std::move(sigma)), start_pose_(std::move(start_pose)),
      integration_step_(integration_step)
{
    if (sigma_.getPieceNum() == 0 || !std::isfinite(integration_step_) || integration_step_ <= 0.0)
        throw std::invalid_argument("A trajectory needs at least one piece and a positive integration step");
}

Eigen::Vector2d DDRTrajectory::integratePosition(double requested_time) const
{
    if (empty())
        throw std::logic_error("Cannot sample an empty DDR trajectory");
    if (!std::isfinite(requested_time))
        throw std::invalid_argument("Trajectory sample time must be finite");

    const double time = std::clamp(requested_time, 0.0, duration());
    if (time == 0.0)
        return start_pose_.position;

    const int intervals = std::max(1, static_cast<int>(std::ceil(time / integration_step_)));
    const double step = time / intervals;
    Eigen::Vector2d position = start_pose_.position;
    auto flowAt = [this](double t) -> Eigen::Vector2d {
        const Eigen::Vector2d state = sigma_.getPos(t);
        const Eigen::Vector2d velocity = sigma_.getVel(t);
        return velocity.y() * Eigen::Vector2d(std::cos(state.x()), std::sin(state.x()));
    };

    for (int interval = 0; interval < intervals; ++interval)
    {
        const double begin = step * interval;
        const double end = interval + 1 == intervals ? time : step * (interval + 1);
        const double middle = 0.5 * (begin + end);
        position += (end - begin) / 6.0 *
            (flowAt(begin) + 4.0 * flowAt(middle) + flowAt(end));
    }
    return position;
}

TrajectorySample DDRTrajectory::sample(double requested_time) const
{
    if (empty())
        throw std::logic_error("Cannot sample an empty DDR trajectory");
    if (!std::isfinite(requested_time))
        throw std::invalid_argument("Trajectory sample time must be finite");

    const double time = std::clamp(requested_time, 0.0, duration());
    const Eigen::Vector2d sigma = sigma_.getPos(time);
    const Eigen::Vector2d velocity = sigma_.getVel(time);
    const Eigen::Vector2d acceleration = sigma_.getAcc(time);

    TrajectorySample result;
    result.pose.position = integratePosition(time);
    result.pose.yaw = sigma.x();
    result.linear_velocity = velocity.y();
    result.angular_velocity = velocity.x();
    result.linear_acceleration = acceleration.y();
    result.angular_acceleration = acceleration.x();
    return result;
}
} // namespace navapex::local_planner::traj_opt

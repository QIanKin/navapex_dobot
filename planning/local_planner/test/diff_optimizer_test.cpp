#include "plan_manage/plan_manager.hpp"
#include "traj_opt/optimizer_interface.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <string>

namespace planner = navapex::local_planner;

int main()
{
    using planner::plan_manage::PlanManager;
    using planner::plan_manage::PlanStatus;
    using planner::traj_opt::Pose2D;

    planner::esdf::OccupancyGrid2D grid;
    grid.frame_id = "local_terrain";
    grid.width = 120;
    grid.height = 100;
    grid.origin_x = -2.0;
    grid.origin_y = -2.5;
    grid.data.assign(grid.width * grid.height, 0);

    const planner::robot_model::RectangleModel robot;
    planner::esdf::EsdfMap2D esdf(grid, {});
    const auto circle_clearances = robot.circleClearancesSmooth({0.0, 0.0}, 0.0, esdf);
    bool passed = circle_clearances.size() == 6;
    for (const auto &clearance : circle_clearances)
        passed &= std::isfinite(clearance.distance) && clearance.pose_gradient.allFinite();

    auto check_path = [&](const char *name, const std::vector<Pose2D> &path,
                          bool should_track, double initial_velocity = 0.0,
                          bool check_replan = false) {
        PlanManager manager;
        if (std::abs(manager.params().astar_search_radius - 0.25) > 1e-9)
            return false;
        if (!manager.setPath(path, grid.frame_id))
            return false;
        manager.setMap(grid);
        planner::plan_manage::PlanarRobotState state;
        state.pose = path.front();
        state.linear_velocity = initial_velocity;
        state.stamp_nanoseconds = 1;
        const auto result = manager.update(state);
        std::cout << name << " " << result.message << '\n';
        if (!should_track)
            return result.status == PlanStatus::OptimizationFailed &&
                result.linear_velocity == 0.0 && result.angular_velocity == 0.0;
        if (result.status != PlanStatus::Tracking || result.trajectory.getPieceNum() == 0)
            return false;
        if (result.linear_velocity > 0.50)
            return false;
        const Eigen::Vector3d endpoint = result.trajectory.getPos(
            result.trajectory.getTotalDuration());
        if ((endpoint.head<2>() - result.lookahead.position).norm() > 0.03)
            return false;
        if (std::string(name) == "Straight route")
        {
            double path_length = 0.0;
            double projected_distance = -1e-6;
            const Eigen::Vector2d direction =
                (result.lookahead.position - state.pose.position).normalized();
            Eigen::Vector2d previous = result.trajectory.getPos(0.0).head<2>();
            for (int sample_index = 1; sample_index <= 40; ++sample_index)
            {
                const double time = result.trajectory.getTotalDuration() * sample_index / 40.0;
                const Eigen::Vector2d current = result.trajectory.getPos(time).head<2>();
                path_length += (current - previous).norm();
                if ((current - previous).dot(direction) < -1e-4)
                    return false;
                projected_distance = std::max(projected_distance,
                    (current - state.pose.position).dot(direction));
                previous = current;
            }
            if (path_length / std::max(projected_distance, 1e-6) > 1.1)
                return false;
        }
        if (!check_replan)
            return true;
        const double preview = std::min(manager.params().tracking_preview_time,
                                        result.validated_duration * 0.5);
        const double expected_speed = result.trajectory.getVel(preview).x();
        if (expected_speed <= 0.0 || std::abs(result.linear_velocity - expected_speed) > 1e-6 ||
            std::abs(result.angular_velocity) > 1e-6)
            return false;

        double speed = 0.0;
        double yaw_rate = 0.0;
        constexpr double dt = 0.02;
        const double max_delta = robot.limits().max_linear_acceleration * dt;
        const auto &map = *manager.map();
        if (!manager.trackTrajectory(result, state, state.stamp_nanoseconds + 500000000,
                                     map, 0.0, dt, speed, yaw_rate) ||
            std::abs(speed - max_delta) > 1e-6)
            return false;
        const auto expired_time = result.trajectory_start_nanoseconds +
            static_cast<std::int64_t>((result.validated_duration + 0.01) * 1e9);
        if (manager.trackTrajectory(result, state, expired_time, map, speed, dt, speed, yaw_rate) ||
            speed != 0.0 || yaw_rate != 0.0)
            return false;

        const Eigen::Vector3d pose = result.trajectory.getPos(0.1);
        const Eigen::Vector3d velocity = result.trajectory.getVel(0.1);
        const Eigen::Vector3d acceleration = result.trajectory.getAcc(0.1);
        state.pose.position = pose.head<2>();
        state.pose.yaw = pose.z();
        const Eigen::Rotation2Dd inverse_rotation(-pose.z());
        const Eigen::Vector2d body_velocity = inverse_rotation * velocity.head<2>();
        const Eigen::Vector2d body_acceleration = inverse_rotation * acceleration.head<2>();
        state.linear_velocity = body_velocity.x();
        state.angular_velocity = velocity.z();
        state.linear_acceleration = body_acceleration.x();
        state.angular_acceleration = acceleration.z();
        state.stamp_nanoseconds += 100000000;
        const auto next = manager.update(state);
        std::cout << "Warm start " << next.message << '\n';
        return next.status == PlanStatus::Tracking && next.trajectory.getPieceNum() > 0;
    };

    const std::vector<Pose2D> straight{{{0.0, 0.0}, 0.0}, {{1.0, 0.0}, 0.0}};
    passed &= check_path("Straight route", straight, true, 0.0, true);
    passed &= check_path("Short route", {{{0.0, 0.0}, 0.0}, {{0.23, 0.0}, 0.0}}, true);
    passed &= check_path("Route beyond lookahead", {{{0.0, 0.0}, 0.0}, {{3.0, 0.0}, 0.0}}, true);
    passed &= check_path("Curved route",
        {{{0.0, 0.0}, 0.0}, {{0.5, 0.1}, 0.4}, {{1.1, 0.45}, 0.55}}, true);
    passed &= check_path("Start within the speed tolerance", straight, true, 0.60);

    planner::traj_opt::OptimizerInterface optimizer;
    planner::traj_opt::OptimizerInput input;
    input.frame_id = grid.frame_id;
    input.esdf = std::make_shared<planner::esdf::EsdfMap2D>(grid, optimizer.params().esdf);
    input.start.q << 0.0, 0.0, 0.0;
    input.goal.q << 1.0, 0.0, 0.0;
    input.inner_points.resize(3, 2);
    input.inner_points << 0.33, 0.67,
                          0.0, 0.0,
                          0.0, 0.0;
    input.durations = Eigen::VectorXd::Constant(3, 1.0);
    input.touches_goal = true;
    const auto optimized = optimizer.optimize(input);
    std::cout << "Direct Diff MINCO " << optimized.message << '\n';
    passed &= optimized.success() && optimized.trajectory.getPieceNum() == 3;

    input.durations.resize(2);
    passed &= optimizer.optimize(input).status == planner::traj_opt::OptimizationStatus::InvalidInput;

    for (int y = 0; y < grid.height; ++y)
        grid.data[y * grid.width + 50] = 100;
    passed &= check_path("Blocked local route", straight, false);

    for (int y = 0; y < grid.height; ++y)
        for (int x = 0; x < grid.width; ++x)
            grid.data[y * grid.width + x] = y < 42 || y >= 58 ? 100 :
                (x >= 32 && x < 48 ? -1 : 0);
    passed &= check_path("Unknown cells treated as free", straight, true);
    return passed ? 0 : 1;
}

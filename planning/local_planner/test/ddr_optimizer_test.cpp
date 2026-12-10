#include "plan_manage/plan_manager.hpp"
#include "traj_opt/optimizer_interface.hpp"

#include <iostream>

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

    auto check_path = [&](const char *name, const std::vector<Pose2D> &path, bool should_track,
                          double initial_velocity = 0.0, bool check_replan = false) {
        PlanManager manager;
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
        if (result.status != PlanStatus::Tracking || result.trajectory.empty())
            return false;
        if (result.linear_velocity > 0.50)
            return false;
        const auto endpoint = result.trajectory.sample(result.trajectory.duration());
        if ((endpoint.pose.position - result.lookahead.position).norm() > 0.03)
            return false;
        if (!check_replan)
            return true;

        const auto sample = result.trajectory.sample(0.1);
        state.pose = sample.pose;
        state.linear_velocity = sample.linear_velocity;
        state.angular_velocity = sample.angular_velocity;
        state.linear_acceleration = sample.linear_acceleration;
        state.angular_acceleration = sample.angular_acceleration;
        state.stamp_nanoseconds += 100000000;
        const auto next = manager.update(state);
        std::cout << "Warm start " << next.message << '\n';
        return next.status == PlanStatus::Tracking && !next.trajectory.empty();
    };

    const std::vector<Pose2D> straight{{{0.0, 0.0}, 0.0}, {{1.0, 0.0}, 0.0}};
    bool passed = check_path("Straight route", straight, true, 0.0, true);
    passed &= check_path("Short route", {{{0.0, 0.0}, 0.0}, {{0.23, 0.0}, 0.0}}, true);
    passed &= check_path("Route beyond lookahead", {{{0.0, 0.0}, 0.0}, {{3.0, 0.0}, 0.0}}, true);
    passed &= check_path("Curved route",
        {{{0.0, 0.0}, 0.0}, {{0.5, 0.1}, 0.4}, {{1.1, 0.45}, 0.55}}, true);
    passed &= check_path("Start within the speed tolerance", straight, true, 0.60);
    passed &= check_path("Start above the validation limit", straight, false, 0.75);

    planner::traj_opt::OptimizerInterface optimizer;
    planner::traj_opt::OptimizerInput input;
    input.frame_id = grid.frame_id;
    input.esdf = std::make_shared<planner::esdf::EsdfMap2D>(grid, optimizer.params().esdf);
    input.start.pose = straight.front();
    input.goal.pose = straight.back();
    input.seed_path = {{0.35, 0.0}, {0.65, 0.0}};
    const auto result = optimizer.optimize(input);
    std::cout << "Resampled seed without yaw " << result.message << '\n';
    passed &= result.success();

    input.seed_durations = {1.0, 1.0};
    passed &= optimizer.optimize(input).status == planner::traj_opt::OptimizationStatus::InvalidInput;
    input.seed_durations = {1.0, 1.0, 1.0};
    passed &= optimizer.optimize(input).success();

    // Isolate the final safety check by disabling the obstacle penalty for this test.
    auto validation_params = optimizer.params();
    validation_params.weight_obstacle = 0.0;
    validation_params.weight_obstacle_soft = 0.0;
    planner::traj_opt::OptimizerInterface validation_optimizer(
        validation_params, planner::robot_model::RectangleModel{});
    for (int y = 0; y < grid.height; ++y)
        grid.data[y * grid.width + 62] = 100;
    input.esdf = std::make_shared<planner::esdf::EsdfMap2D>(grid, validation_params.esdf);
    input.touches_goal = false;
    const auto intermediate = validation_optimizer.optimize(input);
    std::cout << "Obstacle beyond intermediate validation horizon " << intermediate.message << '\n';
    passed &= intermediate.success();
    input.touches_goal = true;
    const auto terminal = validation_optimizer.optimize(input);
    std::cout << "Obstacle at final goal " << terminal.message << '\n';
    passed &= terminal.status == planner::traj_opt::OptimizationStatus::Collision;

    for (int y = 0; y < grid.height; ++y)
        for (int x = 0; x < grid.width; ++x)
            grid.data[y * grid.width + x] = y < 42 || y >= 58 ? 100 : (x >= 32 && x < 48 ? -1 : 0);
    passed &= check_path("Corridor with unknown start", straight, true);

    for (int y = 0; y < grid.height; ++y)
        grid.data[y * grid.width + 50] = 100;
    passed &= check_path("Blocked corridor", straight, false);
    return passed ? 0 : 1;
}

#pragma once

#include "../../../../optimizer_io.hpp"

#include <Eigen/Core>

#include <vector>

namespace navapex::local_planner::traj_opt::diff
{

struct DiffCost
{
    double smoothness = 0.0;
    double time = 0.0;
    double obstacle = 0.0;
    double obstacle_soft = 0.0;
    double velocity = 0.0;
    double acceleration = 0.0;
    double angular_velocity = 0.0;
    double angular_acceleration = 0.0;
    double kinematics = 0.0;
    double spacing = 0.0;
    double swarm = 0.0;

    double total() const
    {
        return smoothness + time + obstacle + obstacle_soft + velocity + acceleration +
            angular_velocity + angular_acceleration + kinematics + spacing + swarm;
    }
};

struct DiffPlanningState
{
    const OptimizerInput *input = nullptr;
    int piece_count = 0;
    Eigen::Matrix3Xd sample_points{3, 0};
    double swarm_weight = 0.0;
    bool stop = false;
    DiffCost evaluation_cost;
    std::vector<double> min_swarm_dist_sq;
    OptimizationStatus validation_status = OptimizationStatus::Success;
    std::string failure_message;
    int solver_iterations = 0;
};

} // namespace navapex::local_planner::traj_opt::diff

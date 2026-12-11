#pragma once

#include "../esdf/esdf_map_2d.hpp"
#include "utils/poly_traj_utils.hpp"

#include <Eigen/Core>

#include <memory>
#include <string>
#include <vector>

namespace navapex::local_planner::traj_opt
{

struct Pose2D
{
    Eigen::Vector2d position = Eigen::Vector2d::Zero();
    double yaw = 0.0;
};

struct TrajectoryBoundary
{
    Eigen::Vector3d q = Eigen::Vector3d::Zero();
    Eigen::Vector3d dq = Eigen::Vector3d::Zero();
    Eigen::Vector3d ddq = Eigen::Vector3d::Zero();

    Eigen::Matrix3d matrix() const
    {
        Eigen::Matrix3d state;
        state << q, dq, ddq;
        return state;
    }
};

struct NeighborTrajectory
{
    int robot_id = -1;
    double start_time = 0.0;
    double clearance = 0.15;
    poly_traj::Trajectory<3> trajectory;
};

// ROS-free optimizer input. Position and yaw use map-frame coordinates.
// The x/y derivatives are world-frame derivatives, matching the Diff MINCO state.
struct OptimizerInput
{
    TrajectoryBoundary start;
    TrajectoryBoundary goal;
    Eigen::Matrix3Xd inner_points{3, 0};
    Eigen::VectorXd durations;
    std::shared_ptr<const esdf::EsdfMap2D> esdf;
    std::vector<NeighborTrajectory> neighbors;
    double start_time = 0.0;
    int robot_id = 0;
    std::string frame_id;
    bool touches_goal = false;
};

enum class OptimizationStatus
{
    Success,
    InvalidInput,
    SolverFailure,
    Collision,
    DynamicInfeasible
};

struct OptimizerResult
{
    OptimizationStatus status = OptimizationStatus::InvalidInput;
    std::string message;
    poly_traj::Trajectory<3> trajectory;
    double final_cost = 0.0;
    int solver_iterations = 0;
    double validated_duration = 0.0;

    bool success() const noexcept { return status == OptimizationStatus::Success; }
};

} // namespace navapex::local_planner::traj_opt

#pragma once

#include "../esdf/esdf_map_2d.hpp"
#include "../robot_model/robot_model.hpp"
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

struct DifferentialDriveState
{
    Pose2D pose;
    double linear_velocity = 0.0;
    double angular_velocity = 0.0;
    double linear_acceleration = 0.0;
    double angular_acceleration = 0.0;
};

struct OptimizerInput
{
    DifferentialDriveState start;
    DifferentialDriveState goal;
    std::string frame_id;
    std::vector<Eigen::Vector2d> seed_path;
    // Optional yaw seed parallel to seed_path. Empty means infer yaw from path tangents.
    std::vector<double> seed_yaws;
    std::shared_ptr<const esdf::EsdfMap2D> esdf;
    // Optional positive duration per piece, including the piece from the last seed point to the goal.
    std::vector<double> seed_durations;
    bool touches_goal = true;
    double min_validation_duration = 0.0;
};

struct TrajectorySample
{
    Pose2D pose;
    double linear_velocity = 0.0;
    double angular_velocity = 0.0;
    double linear_acceleration = 0.0;
    double angular_acceleration = 0.0;
};

class DDRTrajectory
{
public:
    DDRTrajectory() = default;
    DDRTrajectory(poly_traj::Trajectory<2> sigma, Pose2D start_pose,
                  double integration_step);

    bool empty() const noexcept { return sigma_.getPieceNum() == 0; }
    double duration() const noexcept { return sigma_.getTotalDuration(); }
    const poly_traj::Trajectory<2> &sigmaTrajectory() const noexcept { return sigma_; }
    TrajectorySample sample(double time) const;

private:
    Eigen::Vector2d integratePosition(double time) const;

    poly_traj::Trajectory<2> sigma_;
    Pose2D start_pose_;
    double integration_step_ = 0.01;
};

enum class OptimizationStatus
{
    Success,
    InvalidInput,
    SolverFailure,
    EndpointConstraintFailure,
    Collision,
    DynamicInfeasible
};

struct OptimizerResult
{
    OptimizationStatus status = OptimizationStatus::InvalidInput;
    std::string message;
    DDRTrajectory trajectory;
    double final_cost = 0.0;
    double endpoint_error = 0.0;
    int solver_iterations = 0;
    double validated_duration = 0.0;

    bool success() const noexcept { return status == OptimizationStatus::Success; }
};

} // namespace navapex::local_planner::traj_opt

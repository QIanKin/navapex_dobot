#pragma once

#include "../esdf/esdf_map_2d.hpp"
#include "../robot_model/robot_model.hpp"
#include "../traj_opt/optimizer_interface.hpp"

#include <Eigen/Core>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace navapex::local_planner::plan_manage
{

struct PlanarRobotState
{
    traj_opt::Pose2D pose;
    double linear_velocity = 0.0;
    double angular_velocity = 0.0;
    double linear_acceleration = 0.0;
    double angular_acceleration = 0.0;
    std::int64_t stamp_nanoseconds = 0;
};

struct PlanManagerParams
{
    double lookahead_distance = 1.2;
    double waypoint_spacing = 0.4;
    double cruise_speed = 0.18;
    double position_tolerance = 0.10;
    double yaw_tolerance = 0.10;
    double rotate_threshold = 1.05;
    double start_yaw_tolerance = 0.35;
    double control_period = 0.1;
    double tracking_preview_time = 0.10;
    double tracking_longitudinal_gain = 1.0;
    double tracking_lateral_gain = 3.0;
    double tracking_yaw_gain = 1.5;
    double replan_position_tolerance = 0.15;
    double replan_yaw_tolerance = 0.35;
    double max_rotation_velocity = 1.0;
    double max_rotation_acceleration = 1.5;
    double heading_gain = 0.8;
    double stopped_velocity_tolerance = 0.1;
    double astar_search_radius = 0.25;

    static PlanManagerParams fromJson(const std::string &path = {});
};

enum class PlanStatus
{
    NoPath,
    WaitingForStop,
    Aligning,
    Tracking,
    GoalAligning,
    SegmentComplete,
    InvalidInput,
    OptimizationFailed
};

struct PlanManagerResult
{
    PlanStatus status = PlanStatus::NoPath;
    std::string message;
    double linear_velocity = 0.0;
    double angular_velocity = 0.0;
    bool segment_complete = false;
    traj_opt::Pose2D lookahead;
    poly_traj::Trajectory<3> trajectory;
    std::int64_t trajectory_start_nanoseconds = 0;
    double validated_duration = 0.0;
};

// ROS-free segment tracker. The caller supplies a path and the latest planar
// state and occupancy grid, then consumes the body-forward speed and yaw rate.
class PlanManager
{
public:
    explicit PlanManager(const std::string &parameter_path = {},
                         const std::string &optimizer_parameter_path = {},
                         const std::string &robot_model_path = {});

    bool setPath(const std::vector<traj_opt::Pose2D> &path, std::string frame_id,
                 std::string *error = nullptr);
    void setMap(const esdf::OccupancyGrid2D &map);
    void reset();

    PlanManagerResult update(const PlanarRobotState &state);
    // May run concurrently with update() when the caller supplies a plan and map snapshot.
    bool trackTrajectory(const PlanManagerResult &plan, const PlanarRobotState &state,
                         std::int64_t now_nanoseconds, const esdf::EsdfMap2D &map,
                         double previous_speed, double command_dt,
                         double &speed, double &yaw_rate) const;
    std::shared_ptr<const esdf::EsdfMap2D> map() const noexcept { return esdf_; }
    const PlanManagerParams &params() const noexcept { return params_; }
    const std::string &pathFrame() const noexcept { return path_frame_; }

private:
    enum class Phase {NewPath, WaitingForStop, Aligning, Tracking,
                      GoalWaitingForStop, GoalAligning, Complete};

    struct SearchPath
    {
        std::vector<Eigen::Vector2d> points;
        std::string failure;
    };

    struct Seed
    {
        std::vector<Eigen::Vector2d> points;
        std::vector<double> yaws;
        std::vector<double> durations;
    };

    double findAimDistance(const Eigen::Vector2d &position) const;
    Eigen::Vector2d pathPoint(double distance) const;
    double pathTangentYaw(double distance, double fallback_yaw) const;
    int seedPieceCount(double distance) const;
    Seed makeWarmStartSeed(const PlanarRobotState &state, double aim_distance,
                           double elapsed) const;
    Seed makeColdStartSeed(const std::vector<Eigen::Vector2d> &route, double start_yaw,
                           double &aim_yaw) const;
    SearchPath searchLocalPath(const Eigen::Vector2d &start, const Eigen::Vector2d &goal,
                               bool allow_goal_relaxation) const;
    traj_opt::OptimizerResult optimizeToAim(const PlanarRobotState &state,
                                           const traj_opt::Pose2D &aim,
                                           bool touches_goal,
                                           Seed seed);
    bool commandIsClear(const traj_opt::Pose2D &pose, double speed, double yaw_rate,
                        const esdf::EsdfMap2D &map) const;
    static double wrapAngle(double angle);
    static double unwrapAngle(double angle, double reference);

    PlanManagerParams params_;
    robot_model::RectangleModel robot_model_;
    traj_opt::OptimizerInterface optimizer_;
    std::shared_ptr<const esdf::EsdfMap2D> esdf_;
    std::shared_ptr<const esdf::OccupancyGrid2D> occupancy_grid_;
    std::string path_frame_;
    std::vector<traj_opt::Pose2D> path_;
    std::vector<double> path_lengths_;
    poly_traj::Trajectory<3> previous_trajectory_;
    std::int64_t previous_start_nanoseconds_ = 0;
    double previous_validated_duration_ = 0.0;
    double previous_aim_distance_ = 0.0;
    double alignment_yaw_ = 0.0;
    double goal_yaw_ = 0.0;
    Phase phase_ = Phase::NewPath;
};

} // namespace navapex::local_planner::plan_manage

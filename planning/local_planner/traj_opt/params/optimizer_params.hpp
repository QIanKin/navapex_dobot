#pragma once

#include "../../esdf/esdf_map_2d.hpp"

#include <string>

namespace navapex::local_planner::traj_opt
{

// DiffPlanner's optimizer configuration, kept independent of ROS.
struct OptimizerParams
{
    int solver_mem_size = 16;
    int solver_max_iterations = 120;
    int solver_past = 3;
    int solver_max_linesearch = 40;
    double solver_g_epsilon = 1e-4;
    double solver_delta = 1e-6;
    double solver_min_step = 1e-32;
    double solver_max_step = 1e20;
    double solver_f_dec_coeff = 1e-4;
    double solver_s_curv_coeff = 0.9;
    double solver_xtol = 1e-16;
    int solver_abs_curv_cond = 1;

    double weight_time = 10.0;
    double weight_obstacle = 100000.0;
    double weight_obstacle_soft = 3000.0;
    double weight_swarm = 10000.0;
    double weight_smoothness = 1.0;
    double weight_feasibility = 10000.0;
    double weight_kinematics = 10000.0;
    double weight_sqrvariance = 10000.0;

    double collision_clearance = 0.10;
    double collision_soft_clearance = 0.20;
    double collision_soft_scale = 0.05;

    double max_velocity = 0.22;
    double max_acceleration = 0.40;
    double max_angular_velocity = 1.0;
    double max_angular_acceleration = 1.5;

    double swarm_clearance = 0.0;
    double swarm_penalty_scale = 1.5;
    double swarm_validation_scale = 1.25;

    double velocity_tolerance = 0.5;
    double acceleration_tolerance = 0.5;
    double angular_velocity_tolerance = 0.5;
    double angular_acceleration_tolerance = 0.5;

    int integration_intervals = 12;
    int max_attempts = 3;
    // DiffPlanner checks the first half of a nonterminal trajectory. The local
    // robot configuration adds the previously requested validation margin.
    double trajectory_check_ratio = 0.7;

    esdf::EsdfConfig esdf;

    static OptimizerParams fromJson(const std::string &path = {});
};

} // namespace navapex::local_planner::traj_opt

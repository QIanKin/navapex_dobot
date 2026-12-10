#pragma once

#include "../../esdf/esdf_map_2d.hpp"
#include "../../robot_model/robot_model.hpp"

#include <string>

namespace navapex::local_planner::traj_opt
{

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
    double weight_smoothness = 1.0;
    double weight_obstacle = 100000.0;
    double weight_obstacle_soft = 3000.0;
    double weight_velocity = 10000.0;
    double weight_acceleration = 10000.0;
    double weight_angular_velocity = 10000.0;
    double weight_angular_acceleration = 10000.0;
    double weight_centripetal_acceleration = 10000.0;

    double collision_clearance = 0.10;
    double collision_soft_clearance = 0.20;
    double collision_soft_scale = 0.05;
    double penalty_smoothing = 0.02;
    double dynamic_penalty_smoothing = 0.002;

    double velocity_tolerance = 0.20;
    double acceleration_tolerance = 0.50;
    double angular_velocity_tolerance = 0.50;
    double angular_acceleration_tolerance = 0.50;
    double centripetal_acceleration_tolerance = 0.20;

    int min_pieces = 2;
    int max_pieces = 12;
    int integration_intervals = 12;
    int max_alm_iterations = 5;
    int max_retries = 2;
    double min_piece_duration = 0.08;
    double seed_piece_length = 0.30;
    double collision_sample_step = 0.025;
    double trajectory_integration_step = 0.01;
    double endpoint_tolerance = 0.03;
    double endpoint_penalty_initial = 10000.0;
    double endpoint_penalty_growth = 10.0;
    double endpoint_penalty_max = 1e8;

    esdf::EsdfConfig esdf;

    static OptimizerParams fromJson(const std::string &path);
};

} // namespace navapex::local_planner::traj_opt

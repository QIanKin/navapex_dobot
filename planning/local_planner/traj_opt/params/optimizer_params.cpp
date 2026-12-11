#include "optimizer_params.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <stdexcept>

namespace navapex::local_planner::traj_opt
{
OptimizerParams OptimizerParams::fromJson(const std::string &path)
{
    std::ifstream stream(path);
    if (!stream)
        throw std::invalid_argument("Cannot open optimizer config: " + path);
    const auto json = nlohmann::json::parse(stream);

    OptimizerParams params;
    if (json.contains("solver"))
    {
        const auto &v = json.at("solver");
        params.solver_mem_size = v.value("mem_size", params.solver_mem_size);
        params.solver_max_iterations = v.value("max_iterations", params.solver_max_iterations);
        params.solver_past = v.value("past", params.solver_past);
        params.solver_max_linesearch = v.value("max_linesearch", params.solver_max_linesearch);
        params.solver_g_epsilon = v.value("g_epsilon", params.solver_g_epsilon);
        params.solver_delta = v.value("delta", params.solver_delta);
        params.solver_min_step = v.value("min_step", params.solver_min_step);
        params.solver_max_step = v.value("max_step", params.solver_max_step);
        params.solver_f_dec_coeff = v.value("f_dec_coeff", params.solver_f_dec_coeff);
        params.solver_s_curv_coeff = v.value("s_curv_coeff", params.solver_s_curv_coeff);
        params.solver_xtol = v.value("xtol", params.solver_xtol);
        params.solver_abs_curv_cond = v.value("abs_curv_cond", params.solver_abs_curv_cond);
    }
    if (json.contains("weights"))
    {
        const auto &v = json.at("weights");
        params.weight_time = v.value("time", params.weight_time);
        params.weight_obstacle = v.value("obstacle", params.weight_obstacle);
        params.weight_obstacle_soft = v.value("obstacle_soft", params.weight_obstacle_soft);
        params.weight_swarm = v.value("swarm", params.weight_swarm);
        params.weight_smoothness = v.value("smoothness", params.weight_smoothness);
        params.weight_feasibility = v.value("feasibility", params.weight_feasibility);
        params.weight_kinematics = v.value("kinematics", params.weight_kinematics);
        params.weight_sqrvariance = v.value("sqrvariance", params.weight_sqrvariance);
    }
    if (json.contains("collision"))
    {
        const auto &v = json.at("collision");
        params.collision_clearance = v.value("clearance", params.collision_clearance);
        params.collision_soft_clearance = v.value("soft_clearance", params.collision_soft_clearance);
        params.collision_soft_scale = v.value("soft_scale", params.collision_soft_scale);
    }
    if (json.contains("limits"))
    {
        const auto &v = json.at("limits");
        params.max_velocity = v.value("velocity", params.max_velocity);
        params.max_acceleration = v.value("acceleration", params.max_acceleration);
        params.max_angular_velocity = v.value("angular_velocity", params.max_angular_velocity);
        params.max_angular_acceleration = v.value(
            "angular_acceleration", params.max_angular_acceleration);
    }
    if (json.contains("swarm"))
    {
        const auto &v = json.at("swarm");
        params.swarm_clearance = v.value("clearance", params.swarm_clearance);
        params.swarm_penalty_scale = v.value("penalty_scale", params.swarm_penalty_scale);
        params.swarm_validation_scale = v.value("validation_scale", params.swarm_validation_scale);
    }
    if (json.contains("validation"))
    {
        const auto &v = json.at("validation");
        params.velocity_tolerance = v.value("velocity_tolerance", params.velocity_tolerance);
        params.acceleration_tolerance = v.value("acceleration_tolerance", params.acceleration_tolerance);
        params.angular_velocity_tolerance = v.value(
            "angular_velocity_tolerance", params.angular_velocity_tolerance);
        params.angular_acceleration_tolerance = v.value(
            "angular_acceleration_tolerance", params.angular_acceleration_tolerance);
        params.trajectory_check_ratio = v.value(
            "trajectory_check_ratio", params.trajectory_check_ratio);
    }
    if (json.contains("integration_intervals"))
        params.integration_intervals = json.at("integration_intervals").get<int>();
    if (json.contains("max_attempts"))
        params.max_attempts = json.at("max_attempts").get<int>();
    if (json.contains("esdf"))
    {
        const auto &v = json.at("esdf");
        params.esdf.occupied_threshold = v.value("occupied_threshold", params.esdf.occupied_threshold);
        params.esdf.unknown_is_occupied = v.value("unknown_is_occupied", params.esdf.unknown_is_occupied);
    }

    const double nonnegative[] = {
        params.weight_time, params.weight_obstacle, params.weight_obstacle_soft,
        params.weight_swarm, params.weight_smoothness, params.weight_feasibility,
        params.weight_kinematics, params.weight_sqrvariance, params.collision_clearance,
        params.collision_soft_clearance, params.swarm_clearance, params.velocity_tolerance,
        params.acceleration_tolerance, params.angular_velocity_tolerance,
        params.angular_acceleration_tolerance};
    if (!std::all_of(std::begin(nonnegative), std::end(nonnegative), [](double value) {
            return std::isfinite(value) && value >= 0.0;
        }))
        throw std::invalid_argument("Optimizer weights, clearances, and tolerances must be finite and nonnegative");

    const double positive[] = {
        params.solver_g_epsilon, params.solver_delta, params.solver_min_step,
        params.solver_max_step, params.solver_f_dec_coeff, params.solver_s_curv_coeff,
        params.solver_xtol, params.collision_soft_scale, params.max_velocity,
        params.max_acceleration, params.max_angular_velocity,
        params.max_angular_acceleration, params.swarm_penalty_scale,
        params.swarm_validation_scale, params.trajectory_check_ratio};
    if (!std::all_of(std::begin(positive), std::end(positive), [](double value) {
            return std::isfinite(value) && value > 0.0;
        }) || params.trajectory_check_ratio > 1.0 ||
        params.solver_mem_size < 3 || params.solver_max_iterations < 1 || params.solver_past < 0 ||
        params.solver_max_linesearch < 1 || params.integration_intervals < 2 || params.max_attempts < 1)
        throw std::invalid_argument("Invalid optimizer limits or iteration settings");

    return params;
}
} // namespace navapex::local_planner::traj_opt

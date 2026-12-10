#include "optimizer_params.hpp"

#include <nlohmann/json.hpp>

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
        params.weight_smoothness = v.value("smoothness", params.weight_smoothness);
        params.weight_obstacle = v.value("obstacle", params.weight_obstacle);
        params.weight_obstacle_soft = v.value("obstacle_soft", params.weight_obstacle_soft);
        params.weight_velocity = v.value("velocity", params.weight_velocity);
        params.weight_acceleration = v.value("acceleration", params.weight_acceleration);
        params.weight_angular_velocity = v.value("angular_velocity", params.weight_angular_velocity);
        params.weight_angular_acceleration = v.value(
            "angular_acceleration", params.weight_angular_acceleration);
        params.weight_centripetal_acceleration = v.value(
            "centripetal_acceleration", params.weight_centripetal_acceleration);
    }
    if (json.contains("collision"))
    {
        const auto &v = json.at("collision");
        params.collision_clearance = v.value("clearance", params.collision_clearance);
        params.collision_soft_clearance = v.value("soft_clearance", params.collision_soft_clearance);
        params.collision_soft_scale = v.value("soft_scale", params.collision_soft_scale);
        params.penalty_smoothing = v.value("penalty_smoothing", params.penalty_smoothing);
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
        params.centripetal_acceleration_tolerance = v.value(
            "centripetal_acceleration_tolerance", params.centripetal_acceleration_tolerance);
    }
    if (json.contains("optimization"))
    {
        const auto &v = json.at("optimization");
        params.min_pieces = v.value("min_pieces", params.min_pieces);
        params.max_pieces = v.value("max_pieces", params.max_pieces);
        params.integration_intervals = v.value("integration_intervals", params.integration_intervals);
        params.dynamic_penalty_smoothing = v.value(
            "dynamic_penalty_smoothing", params.dynamic_penalty_smoothing);
        params.max_alm_iterations = v.value("max_alm_iterations", params.max_alm_iterations);
        params.max_retries = v.value("max_retries", params.max_retries);
        params.min_piece_duration = v.value("min_piece_duration", params.min_piece_duration);
        params.seed_piece_length = v.value("seed_piece_length", params.seed_piece_length);
        params.collision_sample_step = v.value("collision_sample_step", params.collision_sample_step);
        params.trajectory_integration_step = v.value(
            "trajectory_integration_step", params.trajectory_integration_step);
        params.endpoint_tolerance = v.value("endpoint_tolerance", params.endpoint_tolerance);
        params.endpoint_penalty_initial = v.value(
            "endpoint_penalty_initial", params.endpoint_penalty_initial);
        params.endpoint_penalty_growth = v.value(
            "endpoint_penalty_growth", params.endpoint_penalty_growth);
        params.endpoint_penalty_max = v.value("endpoint_penalty_max", params.endpoint_penalty_max);
    }
    if (json.contains("esdf"))
    {
        const auto &v = json.at("esdf");
        params.esdf.occupied_threshold = v.value("occupied_threshold", params.esdf.occupied_threshold);
        params.esdf.unknown_is_occupied = v.value("unknown_is_occupied", params.esdf.unknown_is_occupied);
    }

    const double nonnegative[] = {
        params.weight_time, params.weight_smoothness, params.weight_obstacle,
        params.weight_obstacle_soft, params.weight_velocity, params.weight_acceleration,
        params.weight_angular_velocity, params.weight_angular_acceleration,
        params.weight_centripetal_acceleration, params.collision_clearance,
        params.collision_soft_clearance, params.collision_soft_scale,
        params.penalty_smoothing, params.dynamic_penalty_smoothing,
        params.velocity_tolerance, params.acceleration_tolerance,
        params.angular_velocity_tolerance, params.angular_acceleration_tolerance,
        params.centripetal_acceleration_tolerance};
    for (double value : nonnegative)
        if (!std::isfinite(value) || value < 0.0)
            throw std::invalid_argument("Optimizer weights and clearances must be finite and nonnegative");

    if (params.solver_mem_size < 3 || params.solver_max_iterations < 1 || params.solver_past < 0 ||
        params.solver_max_linesearch < 1 || params.min_pieces < 2 ||
        params.max_pieces < params.min_pieces || params.integration_intervals < 2 ||
        params.max_alm_iterations < 1 || params.max_retries < 0 ||
        params.min_piece_duration <= 0.0 || params.seed_piece_length <= 0.0 ||
        params.collision_sample_step <= 0.0 ||
        params.trajectory_integration_step <= 0.0 || params.endpoint_tolerance <= 0.0 ||
        params.endpoint_penalty_initial <= 0.0 || params.endpoint_penalty_growth <= 1.0 ||
        params.endpoint_penalty_max < params.endpoint_penalty_initial)
        throw std::invalid_argument("Invalid optimizer limits or iteration settings");

    return params;
}
} // namespace navapex::local_planner::traj_opt

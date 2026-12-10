#include "../include/ddr/ddr_optimizer.hpp"

#include "../../../utils/lbfgs.hpp"
#include "../../../utils/poly_traj_utils.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <sstream>
#include <utility>

namespace navapex::local_planner::traj_opt::ddr
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
using Minco = poly_traj::MinJerkOpt<2>;
using MincoState = Eigen::Matrix<double, 2, 3>;
using Basis = Eigen::Matrix<double, 6, 1>;

Basis basis(double time, int derivative = 0)
{
    Basis result = Basis::Zero();
    for (int power = derivative; power < 6; ++power)
    {
        double multiplier = 1.0;
        for (int order = 0; order < derivative; ++order)
            multiplier *= power - order;
        result[power] = multiplier * std::pow(time, power - derivative);
    }
    return result;
}

double realTime(double virtual_time)
{
    return virtual_time > 0.0 ? (0.5 * virtual_time + 1.0) * virtual_time + 1.0 :
        1.0 / ((0.5 * virtual_time - 1.0) * virtual_time + 1.0);
}

double virtualTime(double time)
{
    return time > 1.0 ? std::sqrt(2.0 * time - 1.0) - 1.0 :
        1.0 - std::sqrt(2.0 / time - 1.0);
}

double timeDerivative(double virtual_time)
{
    const double denominator = (0.5 * virtual_time - 1.0) * virtual_time + 1.0;
    return virtual_time > 0.0 ? virtual_time + 1.0 :
        (1.0 - virtual_time) / (denominator * denominator);
}

double unwrap(double angle, double reference)
{
    return reference + std::remainder(angle - reference, 2.0 * kPi);
}

struct Penalty
{
    double value = 0.0;
    double derivative = 0.0;
};

Penalty positiveSmooth(double violation, double smoothing)
{
    if (violation <= 0.0)
        return {};
    if (smoothing <= 0.0 || violation >= smoothing)
        return {violation - 0.5 * smoothing, 1.0};

    const double ratio = violation / smoothing;
    const double ratio2 = ratio * ratio;
    const double ratio3 = ratio2 * ratio;
    return {smoothing * (ratio3 - 0.5 * ratio3 * ratio),
            3.0 * ratio2 - 2.0 * ratio3};
}

void addUpperBound(double value, double limit, double weight, double smoothing,
                   double &cost, double &gradient)
{
    const Penalty penalty = positiveSmooth(value - limit, smoothing);
    cost += weight * penalty.value;
    gradient += weight * penalty.derivative;
}

void addLowerBound(double value, double limit, double weight, double smoothing,
                   double &cost, double &gradient)
{
    const Penalty penalty = positiveSmooth(limit - value, smoothing);
    cost += weight * penalty.value;
    gradient -= weight * penalty.derivative;
}

struct CurveSample
{
    double alpha = 0.0;
    Eigen::Vector2d state = Eigen::Vector2d::Zero();
    Eigen::Vector2d velocity = Eigen::Vector2d::Zero();
    Eigen::Vector2d acceleration = Eigen::Vector2d::Zero();
    Eigen::Vector2d jerk = Eigen::Vector2d::Zero();
    Eigen::Vector2d flow = Eigen::Vector2d::Zero();
    Eigen::Vector2d state_gradient = Eigen::Vector2d::Zero();
    Eigen::Vector2d velocity_gradient = Eigen::Vector2d::Zero();
    Eigen::Vector2d acceleration_gradient = Eigen::Vector2d::Zero();
    Basis position_basis = Basis::Zero();
    Basis velocity_basis = Basis::Zero();
    Basis acceleration_basis = Basis::Zero();
};

struct StepData
{
    int piece = 0;
    double duration = 0.0;
    double local_cost = 0.0;
    Eigen::Vector2d position_gradient = Eigen::Vector2d::Zero();
    std::array<CurveSample, 4> samples;
};

CurveSample evaluateCurve(const Eigen::Matrix<double, 6, 2> &coefficients,
                          double duration, double alpha)
{
    CurveSample sample;
    sample.alpha = alpha;
    const double local_time = alpha * duration;
    sample.position_basis = basis(local_time);
    sample.velocity_basis = basis(local_time, 1);
    sample.acceleration_basis = basis(local_time, 2);
    sample.state = coefficients.transpose() * sample.position_basis;
    sample.velocity = coefficients.transpose() * sample.velocity_basis;
    sample.acceleration = coefficients.transpose() * sample.acceleration_basis;
    sample.jerk = coefficients.transpose() * basis(local_time, 3);
    sample.flow = sample.velocity.y() * Eigen::Vector2d(std::cos(sample.state.x()),
                                                         std::sin(sample.state.x()));
    return sample;
}

struct SolveContext
{
    SolveContext(const OptimizerInput &optimizer_input,
                 const OptimizerParams &optimizer_params,
                 const robot_model::RectangleModel &robot_model)
        : input(optimizer_input), params(optimizer_params), robot(robot_model),
          collision_clearance(std::clamp(
              robot.clearanceSmooth(input.start.pose.position, input.start.pose.yaw,
                                    *input.esdf).distance,
              0.0, params.collision_clearance))
    {
    }

    const OptimizerInput &input;
    const OptimizerParams &params;
    const robot_model::RectangleModel &robot;
    double collision_clearance;
    int pieces = 0;
    Minco minco;
    MincoState start_boundary = MincoState::Zero();
    MincoState goal_boundary = MincoState::Zero();
    Eigen::Vector2d endpoint_multiplier = Eigen::Vector2d::Zero();
    double endpoint_penalty = 0.0;
    double obstacle_weight_scale = 1.0;
    double feasibility_weight_scale = 1.0;
    double final_cost = 0.0;
    Eigen::Vector2d endpoint_error = Eigen::Vector2d::Zero();
    int iterations = 0;
    std::string failure_message;

    int pointVariableCount() const { return 2 * (pieces - 1); }
    int tailVariableIndex() const { return pointVariableCount(); }
    int timeVariableIndex() const { return tailVariableIndex() + 1; }
    int variableCount() const { return timeVariableIndex() + pieces; }
};

bool decodeVariables(SolveContext &context, const Eigen::VectorXd &variables,
                     Eigen::Matrix2Xd &inner_points, Eigen::VectorXd &durations)
{
    if (variables.size() != context.variableCount() || !variables.allFinite())
    {
        context.failure_message = "MINCO decision vector has an invalid size or non-finite values";
        return false;
    }

    inner_points.resize(2, context.pieces - 1);
    int offset = 0;
    for (int piece = 0; piece < context.pieces - 1; ++piece)
    {
        inner_points.col(piece) = variables.segment<2>(offset);
        offset += 2;
    }

    MincoState tail = context.goal_boundary;
    tail(1, 0) = variables[context.tailVariableIndex()];
    context.minco.setTailState(tail);

    durations.resize(context.pieces);
    for (int piece = 0; piece < context.pieces; ++piece)
    {
        durations[piece] = context.params.min_piece_duration +
            realTime(variables[context.timeVariableIndex() + piece]);
        if (!std::isfinite(durations[piece]))
        {
            context.failure_message = "MINCO piece duration became non-finite";
            return false;
        }
    }
    context.minco.generate(inner_points, durations);
    if (!context.minco.get_b().allFinite())
    {
        context.failure_message = "MINCO polynomial coefficients became non-finite";
        return false;
    }
    return true;
}

bool evaluate(SolveContext &context, const Eigen::Ref<const Eigen::VectorXd> &variables,
              Eigen::Ref<Eigen::VectorXd> gradient)
{
    context.failure_message.clear();
    Eigen::Matrix2Xd inner_points;
    Eigen::VectorXd durations;
    if (!decodeVariables(context, variables, inner_points, durations))
        return false;

    Eigen::VectorXd time_gradient = Eigen::VectorXd::Zero(context.pieces);
    Eigen::Matrix2Xd point_gradient = Eigen::Matrix2Xd::Zero(2, context.pieces - 1);
    MincoState head_gradient = MincoState::Zero();
    MincoState tail_gradient = MincoState::Zero();
    double cost = 0.0;

    double smoothness_cost = 0.0;
    context.minco.initGradCost(time_gradient, smoothness_cost);
    cost += context.params.weight_smoothness * smoothness_cost;
    context.minco.get_gdC() *= context.params.weight_smoothness;
    time_gradient *= context.params.weight_smoothness;

    Eigen::Vector2d position = context.input.start.pose.position;
    std::vector<StepData> steps;
    steps.reserve(static_cast<std::size_t>(context.pieces) * context.params.integration_intervals);
    const auto &coefficients = context.minco.get_b();
    const auto &limits = context.robot.limits();
    const double obstacle_weight = context.params.weight_obstacle * context.obstacle_weight_scale;
    const double feasibility_weight_scale = context.feasibility_weight_scale;
    const double dynamic_smoothing = context.params.dynamic_penalty_smoothing;

    for (int piece = 0; piece < context.pieces; ++piece)
    {
        const double piece_duration = durations[piece];
        const double interval = piece_duration / context.params.integration_intervals;
        const auto coefficient = coefficients.block<6, 2>(6 * piece, 0);

        for (int sample = 0; sample < context.params.integration_intervals; ++sample)
        {
            StepData step;
            step.piece = piece;
            step.duration = interval;
            const double alpha_begin = static_cast<double>(sample) /
                context.params.integration_intervals;
            const double alpha_step = 1.0 / context.params.integration_intervals;
            step.samples = {
                evaluateCurve(coefficient, piece_duration, alpha_begin),
                evaluateCurve(coefficient, piece_duration, alpha_begin + 0.25 * alpha_step),
                evaluateCurve(coefficient, piece_duration, alpha_begin + 0.5 * alpha_step),
                evaluateCurve(coefficient, piece_duration, alpha_begin + alpha_step)};
            CurveSample &midpoint = step.samples[2];
            const Eigen::Vector2d sample_position = position + interval / 12.0 *
                (step.samples[0].flow + 4.0 * step.samples[1].flow + midpoint.flow);

            const double yaw = midpoint.state.x();
            const double speed = midpoint.velocity.y();

            double integrand = 0.0;
            double yaw_gradient = 0.0;
            double speed_gradient = 0.0;
            double yaw_rate_gradient = 0.0;
            double linear_acceleration_gradient = 0.0;
            double angular_acceleration_gradient = 0.0;

            const auto clearance = context.robot.clearanceSmooth(sample_position, yaw,
                                                                  *context.input.esdf);
            const double hard_violation = context.collision_clearance - clearance.distance;
            const Penalty hard = positiveSmooth(hard_violation, context.params.penalty_smoothing);
            integrand += obstacle_weight * hard.value;
            const double hard_clearance_gradient = -obstacle_weight * hard.derivative;

            const double soft_violation = context.params.collision_soft_clearance - clearance.distance;
            if (soft_violation > 0.0 && context.params.collision_soft_scale > 0.0)
            {
                const double scale = context.params.collision_soft_scale;
                const double ratio = soft_violation / scale;
                const double root = std::sqrt(1.0 + ratio * ratio);
                integrand += context.params.weight_obstacle_soft * scale * scale * (root - 1.0);
                const double derivative = -context.params.weight_obstacle_soft * soft_violation / root;
                const Eigen::Vector3d gradient_clearance =
                    (hard_clearance_gradient + derivative) * clearance.pose_gradient;
                step.position_gradient += interval * gradient_clearance.head<2>();
                yaw_gradient += interval * gradient_clearance.z();
            }
            else
            {
                step.position_gradient += interval * hard_clearance_gradient *
                    clearance.pose_gradient.head<2>();
                yaw_gradient += interval * hard_clearance_gradient * clearance.pose_gradient.z();
            }

            const double linear_velocity = speed;
            const double angular_velocity = midpoint.velocity.x();
            const double linear_acceleration = midpoint.acceleration.y();
            const double angular_acceleration = midpoint.acceleration.x();
            double penalty_cost = 0.0;
            double derivative = 0.0;

            addUpperBound(linear_velocity, limits.max_linear_velocity,
                          context.params.weight_velocity * feasibility_weight_scale,
                          dynamic_smoothing, penalty_cost, derivative);
            addLowerBound(linear_velocity, limits.min_linear_velocity,
                          context.params.weight_velocity * feasibility_weight_scale,
                          dynamic_smoothing, penalty_cost, derivative);
            speed_gradient += derivative;

            derivative = 0.0;
            addUpperBound(linear_acceleration, limits.max_linear_acceleration,
                          context.params.weight_acceleration * feasibility_weight_scale,
                          dynamic_smoothing, penalty_cost, derivative);
            addLowerBound(linear_acceleration, -limits.max_linear_acceleration,
                          context.params.weight_acceleration * feasibility_weight_scale,
                          dynamic_smoothing, penalty_cost, derivative);
            linear_acceleration_gradient += derivative;

            derivative = 0.0;
            addUpperBound(angular_velocity, limits.max_angular_velocity,
                          context.params.weight_angular_velocity * feasibility_weight_scale,
                          dynamic_smoothing, penalty_cost, derivative);
            addLowerBound(angular_velocity, -limits.max_angular_velocity,
                          context.params.weight_angular_velocity * feasibility_weight_scale,
                          dynamic_smoothing, penalty_cost, derivative);
            yaw_rate_gradient += derivative;

            derivative = 0.0;
            addUpperBound(angular_acceleration, limits.max_angular_acceleration,
                          context.params.weight_angular_acceleration * feasibility_weight_scale,
                          dynamic_smoothing, penalty_cost, derivative);
            addLowerBound(angular_acceleration, -limits.max_angular_acceleration,
                          context.params.weight_angular_acceleration * feasibility_weight_scale,
                          dynamic_smoothing, penalty_cost, derivative);
            angular_acceleration_gradient += derivative;

            const double lateral_acceleration = linear_velocity * angular_velocity;
            derivative = 0.0;
            addUpperBound(lateral_acceleration, limits.max_centripetal_acceleration,
                          context.params.weight_centripetal_acceleration * feasibility_weight_scale,
                          dynamic_smoothing, penalty_cost, derivative);
            addLowerBound(lateral_acceleration, -limits.max_centripetal_acceleration,
                          context.params.weight_centripetal_acceleration * feasibility_weight_scale,
                          dynamic_smoothing, penalty_cost, derivative);
            speed_gradient += derivative * angular_velocity;
            yaw_rate_gradient += derivative * linear_velocity;
            integrand += penalty_cost;

            step.local_cost = integrand;
            midpoint.state_gradient.x() = interval * yaw_gradient;
            midpoint.velocity_gradient.x() = interval * yaw_rate_gradient;
            midpoint.velocity_gradient.y() = interval * speed_gradient;
            midpoint.acceleration_gradient.x() = interval * angular_acceleration_gradient;
            midpoint.acceleration_gradient.y() = interval * linear_acceleration_gradient;
            cost += interval * integrand;

            position += interval / 6.0 *
                (step.samples[0].flow + 4.0 * midpoint.flow + step.samples[3].flow);
            steps.push_back(std::move(step));
        }
    }

    context.endpoint_error = position - context.input.goal.pose.position;
    cost += context.endpoint_multiplier.dot(context.endpoint_error) +
            0.5 * context.endpoint_penalty * context.endpoint_error.squaredNorm();

    Eigen::Vector2d position_adjoint = context.endpoint_multiplier +
        context.endpoint_penalty * context.endpoint_error;
    for (auto step_it = steps.rbegin(); step_it != steps.rend(); ++step_it)
    {
        StepData &step = *step_it;
        const Eigen::Vector2d next_position_adjoint = position_adjoint;
        std::array<Eigen::Vector2d, 4> flow_gradients;
        flow_gradients[0] = step.duration / 6.0 * next_position_adjoint +
            step.duration / 12.0 * step.position_gradient;
        flow_gradients[1] = step.duration / 3.0 * step.position_gradient;
        flow_gradients[2] = 2.0 * step.duration / 3.0 * next_position_adjoint +
            step.duration / 12.0 * step.position_gradient;
        flow_gradients[3] = step.duration / 6.0 * next_position_adjoint;

        for (std::size_t sample = 0; sample < step.samples.size(); ++sample)
        {
            CurveSample &curve = step.samples[sample];
            const double yaw = curve.state.x();
            const double speed = curve.velocity.y();
            const Eigen::Vector2d heading(std::cos(yaw), std::sin(yaw));
            const Eigen::Vector2d normal(-heading.y(), heading.x());
            curve.state_gradient.x() += flow_gradients[sample].dot(speed * normal);
            curve.velocity_gradient.y() += flow_gradients[sample].dot(heading);
        }

        position_adjoint = next_position_adjoint + step.position_gradient;

        const auto coefficient_offset = 6 * step.piece;
        double explicit_time_derivative = 0.0;
        for (const CurveSample &curve : step.samples)
        {
            context.minco.get_gdC().block<6, 2>(coefficient_offset, 0) +=
                curve.position_basis * curve.state_gradient.transpose() +
                curve.velocity_basis * curve.velocity_gradient.transpose() +
                curve.acceleration_basis * curve.acceleration_gradient.transpose();
            // The sample gradients already include their quadrature weights.
            explicit_time_derivative += curve.alpha *
                (curve.state_gradient.dot(curve.velocity) +
                 curve.velocity_gradient.dot(curve.acceleration) +
                 curve.acceleration_gradient.dot(curve.jerk));
        }

        const Eigen::Vector2d &start_flow = step.samples[0].flow;
        const Eigen::Vector2d &quarter_flow = step.samples[1].flow;
        const Eigen::Vector2d &middle_flow = step.samples[2].flow;
        const Eigen::Vector2d &end_flow = step.samples[3].flow;
        time_gradient[step.piece] += step.local_cost / context.params.integration_intervals +
            next_position_adjoint.dot((start_flow + 4.0 * middle_flow + end_flow) / 6.0) /
                context.params.integration_intervals +
            step.position_gradient.dot((start_flow + 4.0 * quarter_flow + middle_flow) / 12.0) /
                context.params.integration_intervals +
            explicit_time_derivative;
    }

    context.minco.getGrad2TP(time_gradient, point_gradient, head_gradient, tail_gradient);
    const double total_duration = durations.sum();
    cost += context.params.weight_time * total_duration;
    time_gradient.array() += context.params.weight_time;

    gradient.setZero();
    int variable_offset = 0;
    for (int point = 0; point < context.pieces - 1; ++point)
    {
        gradient.segment<2>(variable_offset) = point_gradient.col(point);
        variable_offset += 2;
    }
    gradient[context.tailVariableIndex()] = tail_gradient(1, 0);
    for (int piece = 0; piece < context.pieces; ++piece)
    {
        const int time_index = context.timeVariableIndex() + piece;
        gradient[time_index] = time_gradient[piece] * timeDerivative(variables[time_index]);
    }

    context.final_cost = cost;
    if (!std::isfinite(cost) || !gradient.allFinite())
    {
        context.failure_message = "Cost or gradient became non-finite";
        return false;
    }
    return true;
}

double costCallback(void *instance, const double *variables, double *gradient, int size)
{
    auto &context = *static_cast<SolveContext *>(instance);
    Eigen::Map<const Eigen::VectorXd> x(variables, size);
    Eigen::Map<Eigen::VectorXd> g(gradient, size);
    if (!evaluate(context, x, g))
    {
        g.setZero();
        return 1e100;
    }
    return context.final_cost;
}

int progressCallback(void *instance, const double *, const double *, double, double,
                     double, double, int, int iteration, int)
{
    (void)iteration;
    static_cast<SolveContext *>(instance)->iterations += 1;
    return 0;
}

bool acceptedSolverCode(int code)
{
    return code == planner_lbfgs::LBFGS_CONVERGENCE ||
           code == planner_lbfgs::LBFGS_STOP ||
           code == planner_lbfgs::LBFGS_ALREADY_MINIMIZED ||
           code == planner_lbfgs::LBFGSERR_MAXIMUMITERATION;
}

bool recoverableLineSearchExit(int code)
{
    // L-BFGS restores the last accepted variables when its line search fails.
    return code == planner_lbfgs::LBFGSERR_MAXIMUMLINESEARCH ||
           code == planner_lbfgs::LBFGSERR_MINIMUMSTEP ||
           code == planner_lbfgs::LBFGSERR_ROUNDING_ERROR ||
           code == planner_lbfgs::LBFGSERR_WIDTHTOOSMALL;
}

struct PreparedSeed
{
    std::vector<Eigen::Vector2d> points;
    std::vector<double> yaws;
    bool has_yaws = false;
};

PreparedSeed prepareSeed(const OptimizerInput &input,
                         const OptimizerParams &params,
                         int &pieces)
{
    PreparedSeed seed;
    seed.has_yaws = !input.seed_yaws.empty();
    const bool timed_seed = !input.seed_durations.empty();
    seed.points.reserve(input.seed_path.size() + 2);
    seed.yaws.reserve(input.seed_path.size() + 2);
    seed.points.push_back(input.start.pose.position);
    seed.yaws.push_back(input.start.pose.yaw);
    for (std::size_t i = 0; i < input.seed_path.size(); ++i)
    {
        const Eigen::Vector2d &point = input.seed_path[i];
        if (timed_seed || (point.allFinite() && (point - seed.points.back()).norm() > 1e-4 &&
            (point - input.goal.pose.position).norm() > 1e-4))
        {
            seed.points.push_back(point);
            seed.yaws.push_back(seed.has_yaws ? unwrap(input.seed_yaws[i], seed.yaws.back()) :
                                               seed.yaws.back());
        }
    }
    if (timed_seed || (input.goal.pose.position - seed.points.back()).norm() > 1e-4)
    {
        seed.points.push_back(input.goal.pose.position);
        seed.yaws.push_back(unwrap(input.goal.pose.yaw, seed.yaws.back()));
    }

    const int path_pieces = static_cast<int>(seed.points.size()) - 1;
    if (timed_seed)
    {
        pieces = path_pieces;
        return seed;
    }

    std::vector<double> cumulative(seed.points.size(), 0.0);
    for (std::size_t i = 1; i < seed.points.size(); ++i)
        cumulative[i] = cumulative[i - 1] + (seed.points[i] - seed.points[i - 1]).norm();

    const int distance_pieces = cumulative.back() > 0.0 ?
        static_cast<int>(std::ceil(cumulative.back() / params.seed_piece_length)) : 0;
    const int desired_pieces = std::max(path_pieces, distance_pieces);
    pieces = std::clamp(desired_pieces, params.min_pieces, params.max_pieces);
    if (pieces != path_pieces)
    {
        PreparedSeed resampled;
        resampled.has_yaws = seed.has_yaws;
        resampled.points.reserve(static_cast<std::size_t>(pieces) + 1);
        resampled.yaws.reserve(static_cast<std::size_t>(pieces) + 1);
        for (int i = 0; i <= pieces; ++i)
        {
            const double fraction_along_path = static_cast<double>(i) / pieces;
            if (cumulative.back() == 0.0)
            {
                resampled.points.push_back(seed.points.front());
                resampled.yaws.push_back(input.start.pose.yaw + fraction_along_path *
                    (unwrap(input.goal.pose.yaw, input.start.pose.yaw) - input.start.pose.yaw));
                continue;
            }
            const double distance = cumulative.back() * fraction_along_path;
            auto upper = std::upper_bound(cumulative.begin(), cumulative.end(), distance);
            if (upper == cumulative.begin())
            {
                resampled.points.push_back(seed.points.front());
                resampled.yaws.push_back(seed.yaws.front());
                continue;
            }
            if (upper == cumulative.end())
            {
                resampled.points.push_back(seed.points.back());
                resampled.yaws.push_back(seed.yaws.back());
                continue;
            }
            const std::size_t index = static_cast<std::size_t>(upper - cumulative.begin());
            const double length = cumulative[index] - cumulative[index - 1];
            const double fraction = length > 1e-9 ? (distance - cumulative[index - 1]) / length : 0.0;
            resampled.points.push_back(seed.points[index - 1] +
                fraction * (seed.points[index] - seed.points[index - 1]));
            resampled.yaws.push_back(seed.yaws[index - 1] +
                fraction * (seed.yaws[index] - seed.yaws[index - 1]));
        }
        seed = std::move(resampled);
    }
    return seed;
}

Eigen::VectorXd initialVariables(SolveContext &context, const OptimizerInput &input)
{
    int pieces = 0;
    const PreparedSeed seed = prepareSeed(input, context.params, pieces);
    const auto &path = seed.points;
    context.pieces = pieces;

    std::vector<double> cumulative(path.size(), 0.0);
    std::vector<double> yaws(path.size(), input.start.pose.yaw);
    for (std::size_t i = 1; i < path.size(); ++i)
    {
        cumulative[i] = cumulative[i - 1] + (path[i] - path[i - 1]).norm();
        if (seed.has_yaws)
            yaws[i - 1] = seed.yaws[i - 1];
        else
        {
            const Eigen::Vector2d direction = path[i] - path[i - 1];
            if (direction.norm() > 1e-9)
                yaws[i - 1] = std::atan2(direction.y(), direction.x());
            else
                yaws[i - 1] = yaws[i > 1 ? i - 2 : 0];
        }
    }
    yaws.back() = input.goal.pose.yaw;
    yaws[0] = input.start.pose.yaw;
    for (std::size_t i = 1; i < yaws.size(); ++i)
        yaws[i] = unwrap(yaws[i], yaws[i - 1]);

    context.start_boundary.setZero();
    context.start_boundary.col(0) << yaws.front(), 0.0;
    context.start_boundary.col(1) << input.start.angular_velocity, input.start.linear_velocity;
    context.start_boundary.col(2) << input.start.angular_acceleration, input.start.linear_acceleration;

    context.goal_boundary.setZero();
    context.goal_boundary.col(0) << yaws.back(), cumulative.back();
    context.goal_boundary.col(1) << input.goal.angular_velocity, input.goal.linear_velocity;
    context.goal_boundary.col(2) << input.goal.angular_acceleration, input.goal.linear_acceleration;
    context.minco.reset(context.start_boundary, context.goal_boundary, pieces);

    Eigen::VectorXd variables(context.variableCount());
    int offset = 0;
    for (int point = 1; point < pieces; ++point)
    {
        variables[offset++] = yaws[point];
        variables[offset++] = cumulative[point];
    }
    variables[context.tailVariableIndex()] = cumulative.back();

    const auto &limits = context.robot.limits();
    const double preferred_speed = std::max(0.15, 0.7 * limits.max_linear_velocity);
    for (int piece = 0; piece < pieces; ++piece)
    {
        const double distance = (path[piece + 1] - path[piece]).norm();
        const double yaw_change = std::abs(yaws[piece + 1] - yaws[piece]);
        const double duration = input.seed_durations.empty() ?
            std::max(distance / preferred_speed, yaw_change / limits.max_angular_velocity) :
            input.seed_durations[piece];
        const double minimum = context.params.min_piece_duration;
        variables[context.timeVariableIndex() + piece] =
            virtualTime(std::max(0.5 * minimum, duration - minimum));
    }
    return variables;
}

enum class Validation
{
    Valid,
    Collision,
    DynamicInfeasible,
    NumericalFailure
};

Validation validateTrajectory(const poly_traj::Trajectory<2> &sigma,
                              const OptimizerInput &input,
                              const OptimizerParams &params,
                              const robot_model::RectangleModel &robot,
                              double &endpoint_error, double &check_duration, std::string &failure)
{
    const auto &limits = robot.limits();
    const auto durations = sigma.getDurations();
    const double total_duration = sigma.getTotalDuration();
    if (!std::isfinite(total_duration) || total_duration <= 0.0)
    {
        failure = "Trajectory duration is not finite and positive";
        return Validation::NumericalFailure;
    }
    check_duration = total_duration;
    if (!input.touches_goal)
    {
        const int samples = sigma.getPieceNum() * params.integration_intervals;
        const int end = samples - (samples - 1) / 2;
        const int piece = end / params.integration_intervals;
        const double fraction = static_cast<double>(end % params.integration_intervals) /
            params.integration_intervals;
        check_duration = std::clamp(durations.head(piece).sum() + durations[piece] * fraction,
                                    std::min(input.min_validation_duration, total_duration),
                                    total_duration);
    }
    double circle_offset = 0.0;
    for (const auto &center : robot.circleCenters())
        circle_offset = std::max(circle_offset, center.norm());
    const double footprint_speed = std::max(std::abs(limits.min_linear_velocity),
        limits.max_linear_velocity) + params.velocity_tolerance +
        circle_offset * (limits.max_angular_velocity + params.angular_velocity_tolerance);
    const double esdf_step = input.esdf->resolution() /
        (2.0 * std::max(footprint_speed, 1e-3));
    const double step = std::min({params.collision_sample_step, esdf_step,
                                 durations.minCoeff() / params.integration_intervals / 1.5});
    Eigen::Vector2d position = input.start.pose.position;

    auto flowAt = [&sigma](double time) -> Eigen::Vector2d {
        const Eigen::Vector2d state = sigma.getPos(time);
        const Eigen::Vector2d velocity = sigma.getVel(time);
        return velocity.y() * Eigen::Vector2d(std::cos(state.x()), std::sin(state.x()));
    };

    double time = 0.0;
    for (;;)
    {
        if (time <= check_duration)
        {
            const double yaw = sigma.getPos(time).x();
            const Eigen::Vector2d velocity = sigma.getVel(time);
            const Eigen::Vector2d acceleration = sigma.getAcc(time);
            struct Limit
            {
                const char *name;
                double value;
                double lower;
                double upper;
            };
            const std::array<Limit, 5> checks{{
                {"v [m/s]", velocity.y(),
                 limits.min_linear_velocity - params.velocity_tolerance,
                 limits.max_linear_velocity + params.velocity_tolerance},
                {"omega [rad/s]", std::abs(velocity.x()), 0.0,
                 limits.max_angular_velocity + params.angular_velocity_tolerance},
                {"a [m/s^2]", std::abs(acceleration.y()), 0.0,
                 limits.max_linear_acceleration + params.acceleration_tolerance},
                {"alpha [rad/s^2]", std::abs(acceleration.x()), 0.0,
                 limits.max_angular_acceleration + params.angular_acceleration_tolerance},
                {"v*omega [m/s^2]", std::abs(velocity.y() * velocity.x()), 0.0,
                 limits.max_centripetal_acceleration + params.centripetal_acceleration_tolerance}
            }};
            for (const auto &check : checks)
            {
                if (std::isfinite(check.value) && check.value >= check.lower && check.value <= check.upper)
                    continue;
                std::ostringstream message;
                message << "Trajectory exceeds a differential-drive limit at t=" << time
                        << "/" << check_duration << " s, " << check.name << "=" << check.value
                        << " outside [" << check.lower << ", " << check.upper << "]";
                failure = message.str();
                return Validation::DynamicInfeasible;
            }

            if (!position.allFinite() || !std::isfinite(yaw))
            {
                failure = "Trajectory pose became non-finite during validation";
                return Validation::NumericalFailure;
            }
            const auto clearance = robot.clearance(position, yaw, *input.esdf);
            if (clearance.distance < 0.0)
            {
                std::ostringstream message;
                message << "Trajectory intersects ESDF at t=" << time << "/" << check_duration
                        << " s, " << input.frame_id << " base_link xy=(" << position.x()
                        << ", " << position.y() << "), yaw=" << yaw << ", circle="
                        << clearance.nearest_circle << ", clearance=" << clearance.distance << " m";
                failure = message.str();
                return Validation::Collision;
            }
        }
        if (time >= total_duration)
            break;

        const double next_time = std::min(time + step,
            time < check_duration ? check_duration : total_duration);
        if (next_time <= time)
        {
            failure = "Trajectory validation time step stalled";
            return Validation::NumericalFailure;
        }
        const double dt = next_time - time;
        const Eigen::Vector2d midpoint_flow = flowAt(0.5 * (time + next_time));
        position += dt / 6.0 * (flowAt(time) + 4.0 * midpoint_flow + flowAt(next_time));
        time = next_time;
    }

    endpoint_error = (position - input.goal.pose.position).norm();
    return Validation::Valid;
}

} // namespace

DDROptimizer::DDROptimizer(OptimizerParams params, robot_model::RectangleModel robot)
    : params_(std::move(params)), robot_(std::move(robot))
{
}

OptimizerResult DDROptimizer::optimize(const OptimizerInput &input)
{
    OptimizerResult result;
    if (!input.esdf || input.frame_id.empty() || input.frame_id != input.esdf->frameId() ||
        !input.start.pose.position.allFinite() || !input.goal.pose.position.allFinite() ||
        !std::isfinite(input.start.pose.yaw) || !std::isfinite(input.goal.pose.yaw) ||
        !std::isfinite(input.start.linear_velocity) || !std::isfinite(input.start.angular_velocity) ||
        !std::isfinite(input.start.linear_acceleration) || !std::isfinite(input.start.angular_acceleration) ||
        !std::isfinite(input.goal.linear_velocity) || !std::isfinite(input.goal.angular_velocity) ||
        !std::isfinite(input.goal.linear_acceleration) || !std::isfinite(input.goal.angular_acceleration) ||
        !std::isfinite(input.min_validation_duration) || input.min_validation_duration < 0.0 ||
        (!input.seed_yaws.empty() && input.seed_yaws.size() != input.seed_path.size()) ||
        !std::all_of(input.seed_yaws.begin(), input.seed_yaws.end(),
                     [](double yaw) {return std::isfinite(yaw);}))
    {
        result.status = OptimizationStatus::InvalidInput;
        result.message = "Input states and ESDF must be finite and use the same frame";
        return result;
    }
    const auto piece_count = input.seed_durations.size();
    if (piece_count != 0 &&
        (piece_count - 1 != input.seed_path.size() ||
         piece_count < static_cast<std::size_t>(params_.min_pieces) ||
         piece_count > static_cast<std::size_t>(params_.max_pieces) ||
         !std::all_of(input.seed_durations.begin(), input.seed_durations.end(),
                      [](double time) {return std::isfinite(time) && time > 0.0;}) ||
         !std::all_of(input.seed_path.begin(), input.seed_path.end(),
                      [](const Eigen::Vector2d &point) {return point.allFinite();})))
    {
        result.message = "Timed seed needs finite waypoints and one positive duration per piece within the configured piece limits";
        return result;
    }

    SolveContext context{input, params_, robot_};
    Eigen::VectorXd variables = initialVariables(context, input);

    for (int retry = 0; retry <= params_.max_retries; ++retry)
    {
        context.obstacle_weight_scale = std::pow(2.0, retry);
        context.feasibility_weight_scale = std::pow(2.0, retry);
        context.endpoint_multiplier.setZero();
        context.endpoint_penalty = params_.endpoint_penalty_initial;

        for (int outer = 0; outer < params_.max_alm_iterations; ++outer)
        {
            planner_lbfgs::lbfgs_parameter_t solver;
            planner_lbfgs::lbfgs_load_default_parameters(&solver);
            solver.mem_size = params_.solver_mem_size;
            solver.max_iterations = params_.solver_max_iterations;
            solver.past = params_.solver_past;
            solver.max_linesearch = params_.solver_max_linesearch;
            solver.g_epsilon = params_.solver_g_epsilon;
            solver.delta = params_.solver_delta;
            solver.min_step = params_.solver_min_step;
            solver.max_step = params_.solver_max_step;
            solver.f_dec_coeff = params_.solver_f_dec_coeff;
            solver.s_curv_coeff = params_.solver_s_curv_coeff;
            solver.xtol = params_.solver_xtol;
            solver.abs_curv_cond = params_.solver_abs_curv_cond;

            const int code = planner_lbfgs::lbfgs_optimize(
                variables.size(), variables.data(), &context.final_cost,
                costCallback, nullptr, progressCallback, &context, &solver);
            result.status = OptimizationStatus::SolverFailure;
            if (!acceptedSolverCode(code) && !recoverableLineSearchExit(code))
            {
                if (context.failure_message.empty())
                    context.failure_message = "L-BFGS " + std::to_string(code) + ": " +
                        planner_lbfgs::lbfgs_strerror(code);
                break;
            }

            Eigen::VectorXd final_gradient(variables.size());
            if (!evaluate(context, variables, final_gradient))
                break;
            result.endpoint_error = context.endpoint_error.norm();
            if (result.endpoint_error <= params_.endpoint_tolerance)
            {
                const auto sigma = context.minco.getTraj();
                double checked_endpoint_error = result.endpoint_error;
                double validated_duration = 0.0;
                const Validation validation = validateTrajectory(sigma, input, params_, robot_,
                                                                 checked_endpoint_error,
                                                                 validated_duration,
                                                                 context.failure_message);
                result.endpoint_error = checked_endpoint_error;
                if (validation == Validation::Valid &&
                    checked_endpoint_error <= params_.endpoint_tolerance)
                {
                    result.status = OptimizationStatus::Success;
                    result.message = "Trajectory optimized and validated";
                    result.trajectory = DDRTrajectory(sigma, input.start.pose,
                                                      params_.trajectory_integration_step);
                    result.final_cost = context.final_cost;
                    result.solver_iterations = context.iterations;
                    result.validated_duration = validated_duration;
                    return result;
                }
                if (validation == Validation::Collision)
                {
                    result.status = OptimizationStatus::Collision;
                }
                else if (validation == Validation::DynamicInfeasible)
                {
                    result.status = OptimizationStatus::DynamicInfeasible;
                }
                else if (validation == Validation::Valid)
                {
                    result.status = OptimizationStatus::EndpointConstraintFailure;
                    context.failure_message = "Integrated endpoint exceeds the requested tolerance";
                }
                break;
            }

            context.endpoint_multiplier += context.endpoint_penalty * context.endpoint_error;
            context.endpoint_penalty = std::min(context.endpoint_penalty * params_.endpoint_penalty_growth,
                                                params_.endpoint_penalty_max);
            result.status = OptimizationStatus::EndpointConstraintFailure;
            context.failure_message = "Integrated endpoint exceeds the requested tolerance";
        }
    }

    result.message = context.failure_message.empty() ? "Optimizer did not meet endpoint tolerance" :
        context.failure_message;
    result.final_cost = context.final_cost;
    result.solver_iterations = context.iterations;
    return result;
}

} // namespace navapex::local_planner::traj_opt::ddr

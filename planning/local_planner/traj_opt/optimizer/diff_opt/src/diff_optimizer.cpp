#include "../include/diff/diff_optimizer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "../../../utils/lbfgs.hpp"

namespace navapex::local_planner::traj_opt::diff
{

namespace
{

Eigen::Matrix<double, 6, 1> basis(double t, int d = 0)
{
    Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
    for (int k = d; k < 6; ++k)
    {
        double f = 1;
        for (int j = 0; j < d; ++j)
            f *= k - j;
        b[k] = f * std::pow(t, k - d);
    }
    return b;
}

double realTime(double x)
{
    return x > 0 ? (0.5 * x + 1) * x + 1 : 1 / ((0.5 * x - 1) * x + 1);
}

double virtualTime(double t)
{
    return t > 1 ? std::sqrt(2 * t - 1) - 1 : 1 - std::sqrt(2 / t - 1);
}

double timeDerivative(double x)
{
    double d = (0.5 * x - 1) * x + 1;
    return x > 0 ? x + 1 : (1 - x) / (d * d);
}

void neighborState(const NeighborTrajectory &n, double t, Eigen::Vector3d &p, Eigen::Vector3d &v)
{
    double duration = n.trajectory.getTotalDuration();
    if (t < 0)
    {
        p = n.trajectory.getPos(0);
        v.setZero();
    }
    else if (t <= duration)
    {
        p = n.trajectory.getPos(t);
        v = n.trajectory.getVel(t);
    }
    else
    {
        //匀速外推
        v = n.trajectory.getVel(duration);
        p = n.trajectory.getPos(duration) + (t - duration) * v;
    }
}

} // namespace

DiffOptimizer::DiffOptimizer(OptimizerParams params, robot_model::RectangleModel robot)
    : params_(std::move(params)), robot_(std::move(robot))
{
    const auto &limits = robot_.limits();
    params_.max_velocity = std::min(params_.max_velocity, limits.max_linear_velocity);
    params_.max_acceleration = std::min(params_.max_acceleration, limits.max_linear_acceleration);
    params_.max_angular_velocity = std::min(params_.max_angular_velocity, limits.max_angular_velocity);
    params_.max_angular_acceleration = std::min(params_.max_angular_acceleration,
                                                limits.max_angular_acceleration);
}

OptimizerResult DiffOptimizer::optimize(const OptimizerInput &input)
{
    OptimizerResult result;
    state_ = {};
    state_.input = &input;
    if (!initializePlanning(input))
    {
        result.status = OptimizationStatus::InvalidInput;
        result.message = state_.failure_message.empty() ? "Invalid DiffPlanner optimizer input" :
            state_.failure_message;
        return result;
    }
    if (runOptimization(result))
    {
        result.trajectory = minco_.getTraj();
        result.status = OptimizationStatus::Success;
        result.message = "Diff MINCO optimization succeeded";
        result.final_cost = state_.evaluation_cost.total();
        result.solver_iterations = state_.solver_iterations;
    }
    else
    {
        result.status = state_.validation_status;
        if (result.message.empty())
            result.message = state_.failure_message.empty() ? "Diff MINCO optimization failed" :
                state_.failure_message;
        result.final_cost = state_.evaluation_cost.total();
        result.solver_iterations = state_.solver_iterations;
    }
    return result;
}

bool DiffOptimizer::initializePlanning(const OptimizerInput &input)
{
    if (!input.esdf || input.frame_id.empty() || input.esdf->frameId() != input.frame_id ||
        input.durations.size() < 2 ||
        input.inner_points.rows() != 3 ||
        input.inner_points.cols() != input.durations.size() - 1 ||
        !input.start.matrix().allFinite() || !input.goal.matrix().allFinite() ||
        !input.inner_points.allFinite() || !input.durations.allFinite() ||
        !std::isfinite(input.start_time) ||
        (input.durations.array() <= 0.0).any())
    {
        state_.failure_message = "Diff optimizer needs a matching ESDF frame, finite boundary states, and one positive duration per piece";
        return false;
    }

    state_.swarm_weight = params_.weight_swarm;
    state_.piece_count = static_cast<int>(input.durations.size());
    state_.min_swarm_dist_sq.resize(input.neighbors.size());
    state_.sample_points.resize(3, state_.piece_count * params_.integration_intervals + 1);

    minco_.reset(input.start.matrix(), input.goal.matrix(), state_.piece_count);
    minco_.generate(input.inner_points, input.durations);
    if (!minco_.get_b().allFinite())
    {
        state_.failure_message = "Diff MINCO generated non-finite initial coefficients";
        return false;
    }
    return true;
}

bool DiffOptimizer::runOptimization(OptimizerResult &result)
{
    Eigen::VectorXd variables = Eigen::VectorXd::Zero(4 * state_.piece_count - 3);
    for (int k = 0; k < state_.piece_count - 1; ++k)
        variables.segment<3>(3 * k) = state_.input->inner_points.col(k);
    for (int i = 0; i < state_.piece_count; ++i){
        variables.tail(state_.piece_count)[i] = virtualTime(state_.input->durations[i]);
    }

    for (int attempt = 0; attempt < params_.max_attempts; ++attempt)
    {
        if (!solveLbfgs(variables))
        {
            state_.validation_status = OptimizationStatus::SolverFailure;
            if (result.message.empty())
                result.message = state_.failure_message.empty() ? "L-BFGS solver failed" :
                    state_.failure_message;
            return false;
        }

        bool swarm_safe = true;
        for (std::size_t i = 0; i < state_.input->neighbors.size(); ++i)
        {
            const auto &neighbor = state_.input->neighbors[i];
            if (neighbor.robot_id < 0 || neighbor.robot_id == state_.input->robot_id ||
                neighbor.trajectory.getPieceNum() == 0)
                continue;
            double clearance = params_.swarm_validation_scale *
                (robot_.radius() + neighbor.clearance + params_.swarm_clearance);
            if (state_.min_swarm_dist_sq[i] < clearance * clearance)
            {
                swarm_safe = false;
                break;
            }
        }
        if (!swarm_safe)
            state_.swarm_weight *= 2;
        else if (checkTrajectory(result))
        {
            return true;
        }
    }
    if (result.message.empty())
    {
        state_.validation_status = OptimizationStatus::Collision;
        state_.failure_message = "Diff trajectory failed swarm-clearance validation";
    }
    return false;
}

bool DiffOptimizer::solveLbfgs(Eigen::VectorXd &variables)
{
    planner_lbfgs::lbfgs_parameter_t p;
    planner_lbfgs::lbfgs_load_default_parameters(&p);
    p.mem_size = params_.solver_mem_size;
    p.max_iterations = params_.solver_max_iterations;
    p.past = params_.solver_past;
    p.max_linesearch = params_.solver_max_linesearch;
    p.g_epsilon = params_.solver_g_epsilon;
    p.delta = params_.solver_delta;
    p.min_step = params_.solver_min_step;
    p.max_step = params_.solver_max_step;
    p.f_dec_coeff = params_.solver_f_dec_coeff;
    p.s_curv_coeff = params_.solver_s_curv_coeff;
    p.xtol = params_.solver_xtol;
    p.abs_curv_cond = params_.solver_abs_curv_cond;
    state_.stop = false;
    int code = planner_lbfgs::lbfgs_optimize(variables.size(), variables.data(), nullptr,
                                             costFunctionCallback, nullptr,
                                             progressCallback, this, &p);
    if (state_.stop)
    {
        state_.failure_message = "Diff cost evaluation returned a non-finite value";
        return false;
    }
    bool accepted = code == planner_lbfgs::LBFGS_CONVERGENCE ||
                    code == planner_lbfgs::LBFGSERR_MAXIMUMITERATION ||
                    code == planner_lbfgs::LBFGS_ALREADY_MINIMIZED ||
                    code == planner_lbfgs::LBFGS_STOP;
    if (!accepted)
    {
        state_.failure_message = "L-BFGS failed: ";
        state_.failure_message += planner_lbfgs::lbfgs_strerror(code);
        return false;
    }
    return true;
}

double DiffOptimizer::costFunctionCallback(void *instance, const double *raw, double *grad, int n)
{
    auto &planner = *static_cast<DiffOptimizer *>(instance);
    Eigen::Map<Eigen::VectorXd> out(grad, n);
    if (!planner.evaluateCost(Eigen::Map<const Eigen::VectorXd>(raw, n), out))
    {
        planner.state_.stop = true;
        out.setZero();
        return 1e100;
    }
    return planner.state_.evaluation_cost.total();
}

int DiffOptimizer::progressCallback(void *instance, const double *, const double *, double,
                                   double, double, double, int, int iteration, int)
{
    auto &planner = *static_cast<DiffOptimizer *>(instance);
    planner.state_.solver_iterations = std::max(planner.state_.solver_iterations, iteration);
    return planner.state_.stop ? 1 : 0;
}

bool DiffOptimizer::evaluateCost(Eigen::Ref<const Eigen::VectorXd> variables,
                                  Eigen::Ref<Eigen::VectorXd> gradient)
{
    state_.evaluation_cost = {};
    std::fill(state_.min_swarm_dist_sq.begin(), state_.min_swarm_dist_sq.end(),
              std::numeric_limits<double>::infinity());

    // 2.2.1 新变量更新minco轨迹
    if (!decodeVariables(variables))
    {
        state_.failure_message = "Diff MINCO decoded non-finite trajectory variables";
        return false;
    }
    Eigen::VectorXd time_gradient(state_.piece_count);

    // 2.2.2 更新代价和梯度 (ci梯度更新在minco_内)
    addJerkCost(time_gradient);                                                // jerk 代价函数
    addPenaltyCosts(time_gradient);                                            // 时间积分罚函数
    addSpacingCost(time_gradient);                                             // 间距惩罚函数
    state_.evaluation_cost.time = params_.weight_time * minco_.get_T1().sum();  // 时间项函数
    propagateGradient(variables, time_gradient, gradient);                     // 回传梯度

    if (!std::isfinite(state_.evaluation_cost.total()) || !gradient.allFinite())
    {
        state_.failure_message = "Diff cost or gradient became non-finite";
        return false;
    }
    return true;
}

bool DiffOptimizer::decodeVariables(Eigen::Ref<const Eigen::VectorXd> variables)
{
    Eigen::VectorXd times(state_.piece_count);
    Eigen::Matrix3Xd inner_points(3, state_.piece_count - 1);
    for (int i = 0; i < state_.piece_count; ++i){
        times[i] = realTime(variables.tail(state_.piece_count)[i]);
    }
    for (int k = 0; k < state_.piece_count - 1; ++k){
        inner_points.col(k) = variables.segment<3>(3 * k);
    }
    if (!times.allFinite() || (times.array() <= 0).any())
        return false;
    minco_.generate(inner_points, times);
    return minco_.get_b().allFinite();
}

void DiffOptimizer::addJerkCost(Eigen::VectorXd &time_gradient)
{
    minco_.initGradCost(time_gradient, state_.evaluation_cost.smoothness);
    state_.evaluation_cost.smoothness *= params_.weight_smoothness;
    minco_.get_gdC() *= params_.weight_smoothness;
    time_gradient *= params_.weight_smoothness;
}

void DiffOptimizer::addPenaltyCosts(Eigen::VectorXd &time_gradient)
{
    const auto &coefficients = minco_.get_b();
    int K = params_.integration_intervals;
    int check_end = checkEnd();
    double elapsed = 0;

    for (int i = 0; i < state_.piece_count; ++i)
    {
        auto c = coefficients.block<6, 3>(6 * i, 0);
        double h = minco_.get_T1()[i] / K;
        for (int j = 0; j <= K; ++j)
        {
            double alpha = double(j) / K;
            double t = alpha * minco_.get_T1()[i];
            double w = (j == 0 || j == K) ? 0.5 : 1.0;

            auto b0 = basis(t);
            auto b1 = basis(t, 1);
            auto b2 = basis(t, 2);

            Eigen::Vector3d p = c.transpose() * b0;
            Eigen::Vector3d v = c.transpose() * b1;
            Eigen::Vector3d a = c.transpose() * b2;
            Eigen::Vector3d jer = c.transpose() * basis(t, 3);

            state_.sample_points.col(i * K + j) = p;
            Eigen::Vector3d gp = Eigen::Vector3d::Zero();
            Eigen::Vector3d gv = Eigen::Vector3d::Zero();
            Eigen::Vector3d ga = Eigen::Vector3d::Zero();
            double integrand = 0;
            double explicit_time = 0;

            //静态避障
            if (i * K + j > 0)
            {
                const auto circles = robot_.circleClearancesSmooth(
                    p.head<2>(), p.z(), *state_.input->esdf);
                for (const auto &circle : circles)
                {
                    const double hard = params_.collision_clearance - circle.distance;
                    const double soft = params_.collision_soft_clearance - circle.distance;
                    if (hard > 0.0)
                    {
                        const double f = params_.weight_obstacle * hard * hard * hard;
                        state_.evaluation_cost.obstacle += w * h * f;
                        integrand += f;
                        gp -= 3.0 * params_.weight_obstacle * hard * hard * circle.pose_gradient;
                    }
                    if (soft > 0.0)
                    {
                        const double r = params_.collision_soft_scale;
                        const double q = std::sqrt(1.0 + soft * soft / (r * r));
                        const double f = params_.weight_obstacle_soft * r * r * (q - 1.0);
                        state_.evaluation_cost.obstacle_soft += w * h * f;
                        integrand += f;
                        gp -= params_.weight_obstacle_soft * soft / q * circle.pose_gradient;
                    }
                }
            }

            //集群避障
            if (i * K + j > 0)
            {
                for(std::size_t neighbor_index = 0; neighbor_index < state_.input->neighbors.size(); ++neighbor_index)
                {
                    const auto &n = state_.input->neighbors[neighbor_index];
                    if (n.robot_id < 0 || n.robot_id == state_.input->robot_id ||
                        n.trajectory.getPieceNum() == 0)
                        continue;

                    Eigen::Vector3d np;
                    Eigen::Vector3d nv;
                    neighborState(n, (state_.input->start_time - n.start_time) + elapsed + t, np, nv);
                    Eigen::Vector2d diff = (p - np).head<2>();
                    double safe = params_.swarm_penalty_scale * (robot_.radius() + n.clearance + params_.swarm_clearance);
                    double distance_squared = diff.squaredNorm();
                    if (i * K + j <= check_end)
                        state_.min_swarm_dist_sq[neighbor_index] = std::min(state_.min_swarm_dist_sq[neighbor_index], distance_squared);
                    double violation = safe * safe - distance_squared;
                    if (violation > 0)
                    {
                        double f = state_.swarm_weight * violation * violation * violation;
                        Eigen::Vector2d g = -6 * state_.swarm_weight * violation * violation * diff;
                        state_.evaluation_cost.swarm += w * h * f;
                        integrand += f;
                        gp.head<2>() += g;
                        double previous = -g.dot(nv.head<2>());
                        explicit_time += previous;
                        if (i > 0)
                            time_gradient.head(i).array() += w * h * previous;
                    }
                }
            }

            // 运动学一致性
            {
                Eigen::Vector2d heading(std::cos(p.z()), std::sin(p.z()));
                Eigen::Vector2d normal(-heading.y(), heading.x());
                double alignment = normal.dot(v.head<2>());           //横向速度
                double forward = heading.dot(v.head<2>());            //前进速度
                double backward = std::min(forward, 0.0);             //不允许倒车
                double kinematic_cost = params_.weight_kinematics * (alignment * alignment + backward * backward);
                state_.evaluation_cost.kinematics += w * h * kinematic_cost;
                integrand += kinematic_cost;
                gp.z() += 2 * params_.weight_kinematics * alignment * (backward - forward);
                gv.head<2>() += 2 * params_.weight_kinematics * (alignment * normal + backward * heading);
            }
            
            // 运动可行性
            auto feasibility = [&](double squared_value, double limit, double &part)
            {
                double violation = squared_value - limit * limit;
                if (violation <= 0) return 0.0;
                double f = params_.weight_feasibility * violation * violation * violation;
                part += w * h * f;
                integrand += f;
                return 6 * params_.weight_feasibility * violation * violation;
            };
            gv.head<2>() += feasibility(v.head<2>().squaredNorm(), params_.max_velocity,
                                        state_.evaluation_cost.velocity) * v.head<2>();
            ga.head<2>() += feasibility(a.head<2>().squaredNorm(), params_.max_acceleration,
                                        state_.evaluation_cost.acceleration) * a.head<2>();
            gv.z() += feasibility(v.z() * v.z(), params_.max_angular_velocity,
                                  state_.evaluation_cost.angular_velocity) * v.z();
            ga.z() += feasibility(a.z() * a.z(), params_.max_angular_acceleration,
                                  state_.evaluation_cost.angular_acceleration) * a.z();

            minco_.get_gdC().block<6, 3>(6 * i, 0) += w * h *
                (b0 * gp.transpose() + b1 * gv.transpose() + b2 * ga.transpose());
            time_gradient[i] += w * (integrand / K +
                    h * alpha * (gp.dot(v) + gv.dot(a) + ga.dot(jer) + explicit_time));
        }
        elapsed += minco_.get_T1()[i];
    }
}

void DiffOptimizer::addSpacingCost(Eigen::VectorXd &time_gradient)
{
    const auto &coefficients = minco_.get_b();
    int K = params_.integration_intervals;
    Eigen::Matrix3Xd sample_gradient = Eigen::Matrix3Xd::Zero(3, state_.sample_points.cols());
    int edges = state_.sample_points.cols() - 1;
    for (int k = 0; k < edges; ++k)
    {
        Eigen::Vector2d d = (state_.sample_points.col(k + 1) - state_.sample_points.col(k)).head<2>();
        double d2 = d.squaredNorm();
        state_.evaluation_cost.spacing += params_.weight_sqrvariance * d2 * d2 / edges;
        Eigen::Vector2d g = 4 * params_.weight_sqrvariance * d2 / edges * d;
        sample_gradient.col(k).head<2>() -= g;
        sample_gradient.col(k + 1).head<2>() += g;
    }
    for (int i = 0; i < state_.piece_count; ++i)
    {
        for (int j = 0; j <= K; ++j)
        {
            double alpha = double(j) / K;
            double t = alpha * minco_.get_T1()[i];
            double w = (j == 0 || j == K) ? 0.5 : 1;
            Eigen::Vector3d g = sample_gradient.col(i * K + j);
            Eigen::Vector3d v = coefficients.block<6, 3>(6 * i, 0).transpose() * basis(t, 1);
            minco_.get_gdC().block<6, 3>(6 * i, 0) += w * basis(t) * g.transpose();
            time_gradient[i] += w * alpha * g.dot(v);
        }
    }
}

void DiffOptimizer::propagateGradient(Eigen::Ref<const Eigen::VectorXd> variables,
                                       Eigen::VectorXd &time_gradient,
                                       Eigen::Ref<Eigen::VectorXd> gradient)
{
    Eigen::Matrix3Xd point_gradient(3, state_.piece_count - 1);
    minco_.getGrad2TP(time_gradient, point_gradient);
    for (int k = 0; k < state_.piece_count - 1; ++k){
        gradient.segment<3>(3 * k) = point_gradient.col(k);
    }
    for (int i = 0; i < state_.piece_count; ++i){
        gradient.tail(state_.piece_count)[i] = (time_gradient[i] + params_.weight_time) *
                                                timeDerivative(variables.tail(state_.piece_count)[i]);
    }
}

bool DiffOptimizer::checkTrajectory(OptimizerResult &result)
{
    auto tr = minco_.getTraj();
    auto durations = tr.getDurations();
    const double resolution = state_.input->esdf->resolution();
    int end = checkEnd();
    int end_piece = std::min(end / params_.integration_intervals, state_.piece_count - 1);
    const double check_duration = durations.head(end_piece).sum() + durations[end_piece] *
        (end - end_piece * params_.integration_intervals) / params_.integration_intervals;

    double step = std::min(resolution / (2 * (params_.max_velocity + params_.velocity_tolerance)),
                           durations.minCoeff() / params_.integration_intervals / 1.5);
    if (!std::isfinite(step) || step <= 0)
    {
        state_.validation_status = OptimizationStatus::DynamicInfeasible;
        result.message = "Diff trajectory validation step is invalid";
        return false;
    }

    for (double time = 0;;)
    {
        const Eigen::Vector3d position = tr.getPos(time);
        const auto footprint = robot_.clearance(position.head<2>(), position.z(), *state_.input->esdf);
        if (footprint.distance < 0.0)
        {
            state_.validation_status = OptimizationStatus::Collision;
            result.message = "Diff trajectory intersects the ESDF field at t=" +
                std::to_string(time) + " s with clearance=" +
                std::to_string(footprint.distance) + " m, circle=" +
                std::to_string(footprint.nearest_circle) + ", pose=(" +
                std::to_string(position.x()) + ", " + std::to_string(position.y()) +
                ", " + std::to_string(position.z()) + ")";
            return false;
        }
        const Eigen::Vector3d v = tr.getVel(time);
        const Eigen::Vector3d a = tr.getAcc(time);
        const double velocity = v.head<2>().norm();
        if (!std::isfinite(velocity) || velocity > params_.max_velocity + params_.velocity_tolerance)
        {
            state_.validation_status = OptimizationStatus::DynamicInfeasible;
            result.message = "Diff trajectory exceeds linear velocity acceptance at t=" +
                std::to_string(time) + " s, value=" + std::to_string(velocity) +
                " m/s, limit=" + std::to_string(params_.max_velocity + params_.velocity_tolerance);
            return false;
        }
        const double acceleration = a.head<2>().norm();
        if (!std::isfinite(acceleration) || acceleration > params_.max_acceleration + params_.acceleration_tolerance)
        {
            state_.validation_status = OptimizationStatus::DynamicInfeasible;
            result.message = "Diff trajectory exceeds linear acceleration acceptance at t=" +
                std::to_string(time) + " s, value=" + std::to_string(acceleration) +
                " m/s^2, limit=" + std::to_string(params_.max_acceleration + params_.acceleration_tolerance);
            return false;
        }
        const double angular_velocity = std::abs(v.z());
        if (!std::isfinite(angular_velocity) || angular_velocity > params_.max_angular_velocity + params_.angular_velocity_tolerance)
        {
            state_.validation_status = OptimizationStatus::DynamicInfeasible;
            result.message = "Diff trajectory exceeds yaw-rate acceptance at t=" +
                std::to_string(time) + " s, value=" + std::to_string(angular_velocity) +
                " rad/s, limit=" +
                std::to_string(params_.max_angular_velocity + params_.angular_velocity_tolerance);
            return false;
        }
        const double angular_acceleration = std::abs(a.z());
        if (!std::isfinite(angular_acceleration) || angular_acceleration > params_.max_angular_acceleration + params_.angular_acceleration_tolerance)
        {
            state_.validation_status = OptimizationStatus::DynamicInfeasible;
            result.message = "Diff trajectory exceeds yaw-acceleration acceptance at t=" +
                std::to_string(time) + " s, value=" + std::to_string(angular_acceleration) +
                " rad/s^2, limit=" +
                std::to_string(params_.max_angular_acceleration + params_.angular_acceleration_tolerance);
            return false;
        }
        if (time == check_duration)
            break;
        if (time + step <= time)
        {
            state_.validation_status = OptimizationStatus::DynamicInfeasible;
            result.message = "Diff trajectory validation time stalled";
            return false;
        }
        time = std::min(time + step, check_duration);
    }
    result.validated_duration = check_duration;
    return true;
}

int DiffOptimizer::checkEnd() const
{
    int last = state_.piece_count * params_.integration_intervals;
    if (state_.input->touches_goal)
        return last;
    return std::clamp(static_cast<int>(std::ceil(last * params_.trajectory_check_ratio)), 1, last);
}

} // namespace navapex::local_planner::traj_opt::diff

#include "plan_manager.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <nlohmann/json.hpp>
#include <queue>
#include <stdexcept>
#include <utility>

namespace navapex::local_planner::plan_manage
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kGoalRelaxRadius = 0.2;

std::filesystem::path defaultParamsPath()
{
    return std::filesystem::path(__FILE__).parent_path() / "config/plan_manager.json";
}

std::filesystem::path defaultRobotPath()
{
    return std::filesystem::path(__FILE__).parent_path() / "../robot_model/config/robot.json";
}

} // namespace

PlanManagerParams PlanManagerParams::fromJson(const std::string &path)
{
    const auto config_path = path.empty() ? defaultParamsPath() : std::filesystem::path(path);
    std::ifstream stream(config_path);
    if (!stream)
        throw std::invalid_argument("Cannot open plan manager config: " + config_path.string());

    nlohmann::json json;
    stream >> json;
    PlanManagerParams params;
    const auto &local = json.at("local");
    params.lookahead_distance = local.value("lookahead_distance", params.lookahead_distance);
    params.waypoint_spacing = local.value("waypoint_spacing", params.waypoint_spacing);
    params.cruise_speed = local.value("cruise_speed", params.cruise_speed);
    params.position_tolerance = local.value("position_tolerance", params.position_tolerance);
    params.yaw_tolerance = local.value("yaw_tolerance", params.yaw_tolerance);
    params.rotate_threshold = local.value("rotate_threshold", params.rotate_threshold);
    params.start_yaw_tolerance = local.value("start_yaw_tolerance", params.start_yaw_tolerance);
    params.astar_search_radius = local.value("astar_search_radius", params.astar_search_radius);

    const auto &control = json.at("control");
    params.control_period = control.value("period", params.control_period);
    params.tracking_distance = control.value("tracking_distance", params.tracking_distance);
    params.tracking_position_gain = control.value("tracking_position_gain", params.tracking_position_gain);
    params.tracking_lateral_gain = control.value("tracking_lateral_gain", params.tracking_lateral_gain);
    params.max_linear_acceleration = control.value("max_acceleration", params.max_linear_acceleration);
    params.max_rotation_velocity = control.value("max_rotation_velocity", params.max_rotation_velocity);
    params.max_rotation_acceleration = control.value("max_rotation_acceleration",
                                                      params.max_rotation_acceleration);
    params.heading_gain = control.value("heading_gain", params.heading_gain);
    params.stopped_velocity_tolerance = control.value("stopped_velocity_tolerance",
                                                       params.stopped_velocity_tolerance);

    const double values[] = {params.lookahead_distance, params.waypoint_spacing, params.cruise_speed,
        params.position_tolerance, params.yaw_tolerance, params.start_yaw_tolerance,
        params.control_period, params.tracking_distance, params.tracking_position_gain,
        params.tracking_lateral_gain, params.max_linear_acceleration,
        params.max_rotation_velocity, params.max_rotation_acceleration,
        params.heading_gain, params.stopped_velocity_tolerance};
    if (!std::all_of(std::begin(values), std::end(values),
                     [](double value) {return std::isfinite(value) && value > 0.0;}))
        throw std::invalid_argument("Plan manager parameters must be finite and positive");
    if (!std::isfinite(params.rotate_threshold) || params.rotate_threshold > kPi)
        throw std::invalid_argument("rotate_threshold must be finite and no greater than pi");
    if (!std::isfinite(params.astar_search_radius) || params.astar_search_radius < 0.0)
        throw std::invalid_argument("astar_search_radius must be finite and non-negative");
    return params;
}

PlanManager::PlanManager(const std::string &parameter_path,
                         const std::string &optimizer_parameter_path,
                         const std::string &robot_model_path)
    : params_(PlanManagerParams::fromJson(parameter_path)),
      robot_model_(robot_model::RectangleModel::fromJson(
          robot_model_path.empty() ? defaultRobotPath().string() : robot_model_path)),
      optimizer_(optimizer_parameter_path,
                 robot_model_path.empty() ? defaultRobotPath().string() : robot_model_path)
{
}

bool PlanManager::setPath(const std::vector<traj_opt::Pose2D> &path, std::string frame_id,
                          std::string *error)
{
    reset();
    path_frame_ = std::move(frame_id);
    if (path_frame_.empty() || path.empty())
    {
        if (error) *error = "Path and frame id must be non-empty";
        return false;
    }

    path_.reserve(path.size());
    for (const auto &point : path)
    {
        if (!point.position.allFinite() || !std::isfinite(point.yaw))
        {
            path_.clear();
            path_frame_.clear();
            if (error) *error = "Path contains a non-finite pose";
            return false;
        }
        if (path_.empty() || (point.position - path_.back().position).norm() > 1e-6)
            path_.push_back(point);
        else
            path_.back().yaw = point.yaw;
    }

    path_lengths_.resize(path_.size(), 0.0);
    for (std::size_t i = 1; i < path_.size(); ++i)
        path_lengths_[i] = path_lengths_[i - 1] +
            (path_[i].position - path_[i - 1].position).norm();
    goal_yaw_ = path_.back().yaw;
    return true;
}

void PlanManager::setMap(const esdf::OccupancyGrid2D &map)
{
    auto occupancy = std::make_shared<esdf::OccupancyGrid2D>(map);
    esdf_ = std::make_shared<esdf::EsdfMap2D>(*occupancy, optimizer_.params().esdf);
    occupancy_grid_ = std::move(occupancy);
}

void PlanManager::reset()
{
    path_frame_.clear();
    path_.clear();
    path_lengths_.clear();
    previous_trajectory_ = {};
    previous_start_nanoseconds_ = 0;
    previous_aim_distance_ = 0.0;
    alignment_yaw_ = 0.0;
    goal_yaw_ = 0.0;
    phase_ = Phase::NewPath;
}

double PlanManager::wrapAngle(double angle)
{
    return std::remainder(angle, 2.0 * kPi);
}

double PlanManager::unwrapAngle(double angle, double reference)
{
    return reference + wrapAngle(angle - reference);
}

double PlanManager::findAimDistance(const Eigen::Vector2d &position) const
{
    if (path_.size() < 2)
        return 0.0;

    const double step = params_.lookahead_distance / 20.0;
    for (double distance = previous_aim_distance_; distance < path_lengths_.back(); distance += step)
    {
        if ((pathPoint(distance) - position).norm() >= params_.lookahead_distance)
            return distance;
    }
    return path_lengths_.back();
}

Eigen::Vector2d PlanManager::pathPoint(double distance) const
{
    if (path_.size() == 1 || distance >= path_lengths_.back())
        return path_.back().position;

    const auto next = std::upper_bound(path_lengths_.begin(), path_lengths_.end(), distance);
    const std::size_t index = std::max<std::size_t>(1, next - path_lengths_.begin());
    const double length = path_lengths_[index] - path_lengths_[index - 1];
    const double fraction = length > 1e-9 ? (distance - path_lengths_[index - 1]) / length : 0.0;
    return path_[index - 1].position + fraction *
        (path_[index].position - path_[index - 1].position);
}

double PlanManager::pathTangentYaw(double distance, double fallback_yaw) const
{
    if (path_.size() == 1)
        return fallback_yaw;
    const double window = params_.waypoint_spacing;
    const double lower = std::max(0.0, std::min(distance - window * 0.5,
                                                path_lengths_.back() - window));
    const double upper = std::min(lower + window, path_lengths_.back());
    const Eigen::Vector2d delta = pathPoint(upper) - pathPoint(lower);
    return delta.norm() > 1e-9 ? std::atan2(delta.y(), delta.x()) : fallback_yaw;
}

PlanManager::SearchPath PlanManager::searchLocalPath(const Eigen::Vector2d &start,
                                                     const Eigen::Vector2d &goal,
                                                     bool allow_goal_relaxation) const
{
    SearchPath result;
    if (!esdf_ || !occupancy_grid_ || esdf_->frameId() != path_frame_ ||
        !start.allFinite() || !goal.allFinite())
        return result;

    const auto &map = *occupancy_grid_;
    const double resolution = map.resolution;
    const double footprint_radius = params_.astar_search_radius;
    const double c = std::cos(map.origin_yaw);
    const double s = std::sin(map.origin_yaw);
    auto worldToGrid = [&](const Eigen::Vector2d &position) -> Eigen::Vector2d {
        const Eigen::Vector2d delta = position - Eigen::Vector2d(map.origin_x, map.origin_y);
        return Eigen::Vector2d(c * delta.x() + s * delta.y(),
                               -s * delta.x() + c * delta.y()) / resolution;
    };
    auto cellCenter = [&](int x, int y) -> Eigen::Vector2d {
        const Eigen::Vector2d local((x + 0.5) * resolution, (y + 0.5) * resolution);
        return Eigen::Vector2d(map.origin_x, map.origin_y) +
            Eigen::Vector2d(c * local.x() - s * local.y(), s * local.x() + c * local.y());
    };
    auto inBounds = [&](int x, int y) {
        return x >= 0 && y >= 0 && x < map.width && y < map.height;
    };
    auto pointFree = [&](const Eigen::Vector2d &position, bool relax_goal) {
        const Eigen::Vector2d grid = worldToGrid(position);
        if (grid.x() < 0.0 || grid.y() < 0.0 || grid.x() >= map.width || grid.y() >= map.height)
            return false;
        if (relax_goal && (position - goal).norm() <= kGoalRelaxRadius)
            return true;
        double clearance = 0.0;
        esdf_->query(position, clearance);
        return clearance >= footprint_radius;
    };
    auto segmentFree = [&](const Eigen::Vector2d &from, const Eigen::Vector2d &to,
                           bool relax_goal) {
        const int samples = std::max(2, static_cast<int>(std::ceil((to - from).norm() /
                                                                   (resolution * 0.5))));
        for (int sample = 0; sample <= samples; ++sample)
        {
            const double fraction = static_cast<double>(sample) / samples;
            if (!pointFree(from + fraction * (to - from), relax_goal))
                return false;
        }
        return true;
    };
    auto connect = [&](const Eigen::Vector2d &point, int &cell_x, int &cell_y,
                       bool relax_goal) {
        const Eigen::Vector2d grid = worldToGrid(point);
        const int origin_x = static_cast<int>(std::floor(grid.x()));
        const int origin_y = static_cast<int>(std::floor(grid.y()));
        if (!inBounds(origin_x, origin_y) || !pointFree(point, relax_goal))
            return false;
        if (segmentFree(point, cellCenter(origin_x, origin_y), relax_goal))
        {
            cell_x = origin_x;
            cell_y = origin_y;
            return true;
        }

        double best_distance = std::numeric_limits<double>::infinity();
        for (int dy = -1; dy <= 1; ++dy)
            for (int dx = -1; dx <= 1; ++dx)
            {
                const int x = origin_x + dx;
                const int y = origin_y + dy;
                if (!inBounds(x, y)) continue;
                const Eigen::Vector2d center = cellCenter(x, y);
                const double distance = (center - point).squaredNorm();
                if (distance < best_distance && pointFree(center, relax_goal) &&
                    segmentFree(point, center, relax_goal))
                {
                    best_distance = distance;
                    cell_x = x;
                    cell_y = y;
                }
            }
        return std::isfinite(best_distance);
    };

    int start_x = 0, start_y = 0, goal_x = 0, goal_y = 0;
    if (!connect(start, start_x, start_y, false))
    {
        result.failure = "start cannot connect to a traversable cell";
        return result;
    }
    if (!connect(goal, goal_x, goal_y, allow_goal_relaxation))
    {
        result.failure = "lookahead cannot connect to a traversable cell";
        return result;
    }

    const std::size_t cell_count = static_cast<std::size_t>(map.width) * map.height;
    const int start_id = start_y * map.width + start_x;
    const int goal_id = goal_y * map.width + goal_x;
    struct Node
    {
        double cost = std::numeric_limits<double>::infinity();
        int parent = -1;
        bool closed = false;
    };
    struct Entry {double score; double cost; int id;};
    struct Later
    {
        bool operator()(const Entry &left, const Entry &right) const
        {
            return left.score > right.score ||
                (left.score == right.score && left.id > right.id);
        }
    };
    std::vector<Node> nodes(cell_count);
    std::priority_queue<Entry, std::vector<Entry>, Later> open;
    auto heuristic = [&](int x, int y) {
        return std::hypot(static_cast<double>(goal_x - x), static_cast<double>(goal_y - y));
    };
    nodes[static_cast<std::size_t>(start_id)].cost = 0.0;
    open.push({heuristic(start_x, start_y), 0.0, start_id});
    bool found = false;
    const std::array<int, 8> steps_x{-1, 0, 1, -1, 1, -1, 0, 1};
    const std::array<int, 8> steps_y{-1, -1, -1, 0, 0, 1, 1, 1};

    while (!open.empty())
    {
        const Entry entry = open.top();
        open.pop();
        Node &current = nodes[static_cast<std::size_t>(entry.id)];
        if (current.closed || entry.cost != current.cost)
            continue;
        if (entry.id == goal_id)
        {
            found = true;
            break;
        }
        current.closed = true;
        const int x = entry.id % map.width;
        const int y = entry.id / map.width;
        for (std::size_t step = 0; step < steps_x.size(); ++step)
        {
            const int next_x = x + steps_x[step];
            const int next_y = y + steps_y[step];
            if (!inBounds(next_x, next_y)) continue;
            const Eigen::Vector2d next_position = cellCenter(next_x, next_y);
            const bool relax_goal = allow_goal_relaxation &&
                (next_position - goal).norm() <= kGoalRelaxRadius;
            if (!pointFree(next_position, relax_goal)) continue;
            if (steps_x[step] != 0 && steps_y[step] != 0 &&
                (!pointFree(cellCenter(x + steps_x[step], y), false) ||
                 !pointFree(cellCenter(x, y + steps_y[step]), false)))
                continue;
            if (!segmentFree(cellCenter(x, y), next_position, relax_goal)) continue;

            const int next_id = next_y * map.width + next_x;
            Node &next = nodes[static_cast<std::size_t>(next_id)];
            const double step_cost = std::hypot(static_cast<double>(steps_x[step]),
                                                static_cast<double>(steps_y[step]));
            const double cost = current.cost + step_cost;
            if (next.closed || cost >= next.cost) continue;
            next.cost = cost;
            next.parent = entry.id;
            open.push({cost + heuristic(next_x, next_y), cost, next_id});
        }
    }
    if (!found)
        return result;

    std::vector<Eigen::Vector2d> reverse_path;
    for (int id = goal_id; id >= 0; id = nodes[static_cast<std::size_t>(id)].parent)
        reverse_path.push_back(cellCenter(id % map.width, id / map.width));
    std::reverse(reverse_path.begin(), reverse_path.end());
    result.points.reserve(reverse_path.size() + 2);
    result.points.push_back(start);
    for (const auto &point : reverse_path)
        if ((point - result.points.back()).norm() > 1e-4)
            result.points.push_back(point);
    if ((goal - result.points.back()).norm() > 1e-4)
        result.points.push_back(goal);

    std::vector<Eigen::Vector2d> shortened;
    shortened.push_back(result.points.front());
    std::size_t from = 0;
    while (from + 1 < result.points.size())
    {
        std::size_t next = result.points.size() - 1;
        while (next > from + 1 && !segmentFree(result.points[from], result.points[next],
                allow_goal_relaxation && next + 1 == result.points.size()))
            --next;
        shortened.push_back(result.points[next]);
        from = next;
    }
    result.points = std::move(shortened);

    return result;
}

int PlanManager::seedPieceCount(double distance) const
{
    return std::max(2, static_cast<int>(std::ceil(distance / params_.waypoint_spacing)));
}

PlanManager::Seed PlanManager::makeWarmStartSeed(
    const PlanarRobotState &state, double aim_distance, double elapsed) const
{
    Seed seed;
    const double remaining = previous_trajectory_.getTotalDuration() - elapsed;
    const double extension_time = std::max(0.0, aim_distance - previous_aim_distance_) /
        params_.cruise_speed;
    const double distance_to_aim = (pathPoint(aim_distance) - state.pose.position).norm();
    const int pieces = seedPieceCount(distance_to_aim);
    const double duration = remaining + extension_time;
    seed.durations.assign(pieces, duration / pieces);
    double previous_yaw = state.pose.yaw;

    for (int piece = 1; piece < pieces; ++piece)
    {
        const double time = duration * piece / pieces;
        traj_opt::Pose2D point;
        if (time <= remaining)
        {
            const Eigen::Vector3d previous = previous_trajectory_.getPos(elapsed + time);
            point.position = previous.head<2>();
            point.yaw = previous.z();
        }
        else
        {
            const double distance = std::min(aim_distance, previous_aim_distance_ +
                (time - remaining) * params_.cruise_speed);
            point.position = pathPoint(distance);
            point.yaw = pathTangentYaw(distance, previous_yaw);
        }
        point.yaw = unwrapAngle(point.yaw, previous_yaw);
        previous_yaw = point.yaw;
        seed.points.push_back(point.position);
        seed.yaws.push_back(point.yaw);
    }
    return seed;
}

PlanManager::Seed PlanManager::makeColdStartSeed(const std::vector<Eigen::Vector2d> &route,
                                                 double start_yaw, double &aim_yaw) const
{
    Seed seed;
    std::vector<double> lengths(route.size(), 0.0);
    for (std::size_t i = 1; i < route.size(); ++i)
        lengths[i] = lengths[i - 1] + (route[i] - route[i - 1]).norm();
    const double length = lengths.back();
    if (length <= 1e-6)
        return seed;

    auto route_point = [&](double distance) -> Eigen::Vector2d {
        if (distance >= length)
            return route.back();
        const auto next = std::upper_bound(lengths.begin(), lengths.end(), distance);
        const auto index = static_cast<std::size_t>(next - lengths.begin());
        const double fraction = (distance - lengths[index - 1]) /
            (lengths[index] - lengths[index - 1]);
        return route[index - 1] + fraction * (route[index] - route[index - 1]);
    };

    const int pieces = seedPieceCount(length);
    const double spacing = length / pieces;
    seed.durations.assign(pieces, spacing / params_.cruise_speed);
    double yaw = start_yaw;
    for (int piece = 1; piece <= pieces; ++piece)
    {
        const double distance = spacing * piece;
        const Eigen::Vector2d tangent = route_point(std::min(length, distance + spacing * 0.5)) -
            route_point(std::max(0.0, distance - spacing * 0.5));
        if (tangent.norm() > 1e-8)
            yaw = unwrapAngle(std::atan2(tangent.y(), tangent.x()), yaw);
        if (piece < pieces)
        {
            seed.points.push_back(route_point(distance));
            seed.yaws.push_back(yaw);
        }
    }
    aim_yaw = yaw;
    return seed;
}

traj_opt::OptimizerResult PlanManager::optimizeToAim(
    const PlanarRobotState &state, const traj_opt::Pose2D &aim, bool touches_goal, Seed seed)
{
    traj_opt::OptimizerInput input;
    input.frame_id = path_frame_;
    input.esdf = esdf_;
    input.start.q << state.pose.position.x(), state.pose.position.y(), state.pose.yaw;
    const Eigen::Rotation2Dd start_rotation(state.pose.yaw);
    input.start.dq.head<2>() = start_rotation * Eigen::Vector2d(state.linear_velocity, 0.0);
    input.start.dq.z() = state.angular_velocity;
    input.start.ddq.head<2>() = start_rotation *
        Eigen::Vector2d(state.linear_acceleration, 0.0);
    input.start.ddq.z() = state.angular_acceleration;
    input.goal.q << aim.position.x(), aim.position.y(), aim.yaw;
    input.touches_goal = touches_goal;
    if (!touches_goal)
        input.goal.dq.head<2>() = params_.cruise_speed *
            Eigen::Vector2d(std::cos(aim.yaw), std::sin(aim.yaw));
    input.durations = Eigen::Map<const Eigen::VectorXd>(seed.durations.data(),
        static_cast<Eigen::Index>(seed.durations.size()));
    input.inner_points.resize(3, static_cast<Eigen::Index>(seed.points.size()));
    for (std::size_t index = 0; index < seed.points.size(); ++index)
    {
        input.inner_points.col(static_cast<Eigen::Index>(index)) <<
            seed.points[index].x(), seed.points[index].y(), seed.yaws[index];
    }
    return optimizer_.optimize(input);
}

bool PlanManager::commandIsClear(const traj_opt::Pose2D &pose, double speed, double yaw_rate) const
{
    const double duration = 2.0 * params_.control_period;
    const double center_offset = std::hypot(robot_model_.length() / 3.0, robot_model_.width() / 4.0);
    const double footprint_speed = std::abs(speed) + center_offset * std::abs(yaw_rate);
    const int steps = std::max(1, static_cast<int>(
        std::ceil(2.0 * duration * footprint_speed / esdf_->resolution())));
    for (int step = 0; step <= steps; ++step)
    {
        const double time = duration * step / steps;
        const double half_turn = 0.5 * yaw_rate * time;
        // Integrate the constant body velocity along its circular arc.
        const double travel = speed * time * (std::abs(half_turn) < 1e-6 ?
            1.0 : std::sin(half_turn) / half_turn);
        const double middle_yaw = pose.yaw + half_turn;
        const Eigen::Vector2d position = pose.position + travel *
            Eigen::Vector2d(std::cos(middle_yaw), std::sin(middle_yaw));
        if (robot_model_.clearance(position, pose.yaw + 2.0 * half_turn, *esdf_).distance < 0.0)
            return false;
    }
    return true;
}

void PlanManager::trackTrajectory(const traj_opt::OptimizerResult &plan, const traj_opt::Pose2D &pose,
                                  bool touches_goal, PlanManagerResult &result) const
{
    const auto &trajectory = plan.trajectory;
    constexpr double sample_step = 0.05;
    double time = 0.0;
    double distance = 0.0;
    Eigen::Vector2d previous_position = trajectory.getPos(time).head<2>();
    while (time < plan.validated_duration && distance < params_.tracking_distance)
    {
        const double next = std::min(time + sample_step, plan.validated_duration);
        const Eigen::Vector2d next_position = trajectory.getPos(next).head<2>();
        distance += (next_position - previous_position).norm();
        previous_position = next_position;
        time = next;
    }

    const Eigen::Vector3d desired = trajectory.getPos(time);
    const Eigen::Vector3d velocity = trajectory.getVel(time);
    const Eigen::Vector2d error = desired.head<2>() - pose.position;
    const double cosine = std::cos(pose.yaw);
    const double sine = std::sin(pose.yaw);
    const double forward_error = cosine * error.x() + sine * error.y();
    const double lateral_error = -sine * error.x() + cosine * error.y();
    const double error_squared = error.squaredNorm();
    const double forward_velocity = std::cos(desired.z()) * velocity.x() +
        std::sin(desired.z()) * velocity.y();
    double bearing = std::atan2(error.y(), error.x()) - pose.yaw;
    bearing = wrapAngle(bearing);
    double speed = std::min(params_.cruise_speed, std::max(0.0, forward_velocity) +
        params_.tracking_position_gain * std::max(0.0, forward_error));
    if (touches_goal)
    {
        const double goal_distance = (path_.back().position - pose.position).norm();
        speed = std::min(speed, std::sqrt(2.0 * params_.max_linear_acceleration *
            std::max(0.0, goal_distance - params_.position_tolerance / 2.0)));
    }
    speed *= std::max(0.0, std::cos(bearing));
    double yaw_rate = params_.tracking_lateral_gain * speed * lateral_error /
        std::max(0.01, error_squared);
    if (error_squared < 1e-6 || std::abs(bearing) > params_.rotate_threshold)
    {
        speed = 0.0;
        yaw_rate = params_.heading_gain * bearing;
    }

    const auto &limits = robot_model_.limits();
    const double max_yaw_rate = std::min(params_.max_rotation_velocity, limits.max_angular_velocity);
    const auto try_command = [&](double v, double w) {
        // A common scale preserves the curvature when either command reaches its peak limit.
        const double limited_v = std::clamp(v, 0.0, limits.max_linear_velocity);
        const double limited_w = std::clamp(w, -max_yaw_rate, max_yaw_rate);
        const double scale = std::min(v == 0.0 ? 1.0 : limited_v / v,
                                      w == 0.0 ? 1.0 : limited_w / w);
        if (!commandIsClear(pose, scale * v, scale * w))
            return false;
        result.linear_velocity = scale * v;
        result.angular_velocity = scale * w;
        return true;
    };
    if (try_command(speed, yaw_rate))
        return;

    const double near_time = std::min(params_.control_period, plan.validated_duration);
    const Eigen::Vector3d near_velocity = trajectory.getVel(near_time);
    const Eigen::Vector3d near_pose = trajectory.getPos(near_time);
    const double near_speed = std::cos(near_pose.z()) * near_velocity.x() +
        std::sin(near_pose.z()) * near_velocity.y();
    if (!try_command(near_speed, near_velocity.z()))
    {
        result.status = PlanStatus::OptimizationFailed;
        result.message = "Trajectory tracking command intersects the ESDF obstacle field";
    }
}

PlanManagerResult PlanManager::update(const PlanarRobotState &state)
{
    PlanManagerResult result;
    if (path_.empty())
    {
        result.message = "No segment path has been set";
        return result;
    }
    if (!state.pose.position.allFinite() || !std::isfinite(state.pose.yaw) ||
        !std::isfinite(state.linear_velocity) || !std::isfinite(state.angular_velocity) ||
        !std::isfinite(state.linear_acceleration) || !std::isfinite(state.angular_acceleration))
    {
        result.status = PlanStatus::InvalidInput;
        result.message = "Robot state must be finite";
        return result;
    }

    if (phase_ == Phase::NewPath)
    {
        Eigen::Vector2d direction = Eigen::Vector2d::Zero();
        double accumulated = 0.0;
        for (std::size_t i = 1; i < path_.size(); ++i)
        {
            const Eigen::Vector2d delta = path_[i].position - path_[i - 1].position;
            const double length = delta.norm();
            if (length <= 1e-9) continue;
            direction += delta / length;
            accumulated += length;
            if (accumulated >= 0.6) break;
        }
        alignment_yaw_ = direction.norm() > 1e-9 ?
            std::atan2(direction.y(), direction.x()) : state.pose.yaw;
        phase_ = std::abs(wrapAngle(alignment_yaw_ - state.pose.yaw)) > params_.rotate_threshold ?
            Phase::WaitingForStop : Phase::Tracking;
    }

    if (phase_ == Phase::Complete)
    {
        result.status = PlanStatus::SegmentComplete;
        result.segment_complete = true;
        return result;
    }
    if (phase_ == Phase::WaitingForStop || phase_ == Phase::GoalWaitingForStop)
    {
        result.status = phase_ == Phase::WaitingForStop ? PlanStatus::WaitingForStop :
            PlanStatus::GoalAligning;
        if (std::abs(state.linear_velocity) > params_.stopped_velocity_tolerance ||
            std::abs(state.angular_velocity) > params_.stopped_velocity_tolerance)
            return result;
        phase_ = phase_ == Phase::WaitingForStop ? Phase::Aligning : Phase::GoalAligning;
    }
    if (phase_ == Phase::Aligning || phase_ == Phase::GoalAligning)
    {
        const bool at_goal = phase_ == Phase::GoalAligning;
        const double target_yaw = at_goal ? goal_yaw_ : alignment_yaw_;
        const double tolerance = at_goal ? params_.yaw_tolerance : params_.start_yaw_tolerance;
        const double error = wrapAngle(target_yaw - state.pose.yaw);
        if (std::abs(error) <= tolerance)
        {
            phase_ = at_goal ? Phase::Complete : Phase::Tracking;
            if (at_goal)
            {
                result.status = PlanStatus::SegmentComplete;
                result.segment_complete = true;
                return result;
            }
        }
        else
        {
            const double acceleration_limit = std::abs(state.angular_velocity) +
                params_.max_rotation_acceleration * params_.control_period;
            const double limit = std::min(params_.max_rotation_velocity, acceleration_limit);
            result.angular_velocity = std::clamp(params_.heading_gain * error, -limit, limit);
            result.status = at_goal ? PlanStatus::GoalAligning : PlanStatus::Aligning;
            return result;
        }
    }

    if (phase_ == Phase::Tracking)
    {
        const Eigen::Vector2d position = state.pose.position;
        if ((position - path_.back().position).norm() <= params_.position_tolerance)
        {
            previous_trajectory_ = {};
            phase_ = Phase::GoalWaitingForStop;
            return update(state);
        }
        if (!esdf_ || !occupancy_grid_ || path_frame_ != esdf_->frameId())
        {
            result.status = PlanStatus::InvalidInput;
            result.message = "A matching ESDF map is required before tracking";
            return result;
        }

        const double aim_distance = findAimDistance(position);
        result.lookahead.position = pathPoint(aim_distance);
        result.lookahead.yaw = unwrapAngle(pathTangentYaw(aim_distance, state.pose.yaw), state.pose.yaw);
        const bool touches_goal = aim_distance >= path_lengths_.back() - 1e-6;

        traj_opt::OptimizerResult optimized;
        const double elapsed = static_cast<double>(state.stamp_nanoseconds - previous_start_nanoseconds_) *
            1e-9;
        const bool warm_start_valid = previous_trajectory_.getPieceNum() > 0 &&
            elapsed >= 0.0 && elapsed < previous_trajectory_.getTotalDuration();
        if (warm_start_valid)
        {
            optimized = optimizeToAim(state, result.lookahead, touches_goal,
                                      makeWarmStartSeed(state, aim_distance, elapsed));
        }

        if (!optimized.success())
        {
            previous_trajectory_ = {};
            SearchPath local_path = searchLocalPath(position, result.lookahead.position, !touches_goal);
            if (local_path.points.size() < 2)
            {
                result.status = PlanStatus::OptimizationFailed;
                double start_clearance = 0.0;
                double lookahead_clearance = 0.0;
                esdf_->query(position, start_clearance);
                esdf_->query(result.lookahead.position, lookahead_clearance);
                result.message = "Local A* could not connect the robot to the lookahead point (" +
                    (local_path.failure.empty() ? "no path" : local_path.failure) +
                    "). ESDF start " + std::to_string(start_clearance) +
                    " m, lookahead " + std::to_string(lookahead_clearance) +
                    " m, search radius " +
                    std::to_string(params_.astar_search_radius) + " m";
                return result;
            }

            auto seed = makeColdStartSeed(local_path.points, state.pose.yaw, result.lookahead.yaw);
            if (seed.durations.empty())
            {
                result.status = PlanStatus::OptimizationFailed;
                result.message = "Local A* returned a zero-length path";
                return result;
            }
            optimized = optimizeToAim(state, result.lookahead, touches_goal, std::move(seed));
        }
        if (!optimized.success())
        {
            result.status = PlanStatus::OptimizationFailed;
            result.message = optimized.message;
            return result;
        }

        result.status = PlanStatus::Tracking;
        trackTrajectory(optimized, state.pose, touches_goal, result);
        if (result.status == PlanStatus::OptimizationFailed)
        {
            previous_trajectory_ = {};
            return result;
        }

        result.trajectory = optimized.trajectory;
        previous_trajectory_ = std::move(optimized.trajectory);
        previous_start_nanoseconds_ = state.stamp_nanoseconds;
        previous_aim_distance_ = aim_distance;
        return result;
    }

    result.status = PlanStatus::Tracking;
    return result;
}

} // namespace navapex::local_planner::plan_manage

#include "route.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <tuple>
#include <utility>

#include "yaml-cpp/yaml.h"

namespace schedule
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

double yaw_between(XY from, XY to)
{
  return std::atan2(to.y - from.y, to.x - from.x);
}
}  // namespace

double wrap_angle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

double Segment::length() const
{
  double total = 0;
  for (size_t i = 1; i < poses.size(); ++i) {
    total += std::hypot(distance(poses[i - 1].xy, poses[i].xy), poses[i].z - poses[i - 1].z);
  }
  return total;
}

RoutePlanner::RoutePlanner(
  const std::filesystem::path & directory, double radius, double floor_tolerance,
  double stair_lateral_tolerance, double stair_vertical_tolerance)
: floor_tolerance_(floor_tolerance), stair_lateral_tolerance_(stair_lateral_tolerance),
  stair_vertical_tolerance_(stair_vertical_tolerance)
{
  const auto graph = YAML::LoadFile((directory / "stairs.yaml").string());
  frame_ = graph["frame_id"].as<std::string>();
  if (frame_.empty()) {throw std::runtime_error("empty map frame");}
  for (const auto & floor : graph["floors"]) {
    const auto id = floor["id"].as<std::string>();
    const auto height = floor["ground_z"].as<double>();
    if (id.empty() || !std::isfinite(height) || floors_.count(id)) {
      throw std::runtime_error("invalid or duplicate floor " + id);
    }
    const bool landing = floor["kind"].as<std::string>("floor") == "landing";
    floors_.emplace(id,
      Floor{height, landing, Grid(directory / floor["map"].as<std::string>(), radius)});
  }
  if (floors_.empty()) {throw std::runtime_error("map contains no floors");}
  for (const auto & item : graph["stairs"]) {
    auto read_end = [&](const YAML::Node & data) {
        Endpoint end{
          data["floor_id"].as<std::string>(),
          {{data["x"].as<double>(), data["y"].as<double>()},
            data["z"].as<double>(), data["yaw"].as<double>()}};
        if (!floors_.count(end.floor) || !std::isfinite(end.pose.xy.x) ||
          !std::isfinite(end.pose.xy.y) || !std::isfinite(end.pose.z) ||
          !std::isfinite(end.pose.yaw))
        {
          throw std::runtime_error("invalid endpoint on " + end.floor);
        }
        return end;
      };
    const auto bounds = item["walk_exclusion"].as<std::vector<double>>();
    const auto id = item["id"].as<std::string>();
    if (id.empty() || bounds.size() != 4 || bounds[0] >= bounds[2] || bounds[1] >= bounds[3] ||
      !std::all_of(bounds.begin(), bounds.end(), [](double value) {return std::isfinite(value);}) ||
      std::any_of(stairs_.begin(), stairs_.end(), [&](const Stair & stair) {return stair.id == id;}))
    {
      throw std::runtime_error("invalid or duplicate stair " + id);
    }
    Stair stair{id, {read_end(item["lower"]), read_end(item["upper"])},
      {bounds[0], bounds[1], bounds[2], bounds[3]}};
    const auto & [lower, upper] = stair.ends;
    if (lower.floor == upper.floor || lower.pose.z >= upper.pose.z ||
      distance(lower.pose.xy, upper.pose.xy) < 1e-6)
    {
      throw std::runtime_error("invalid endpoints for stair " + id);
    }
    // An edited map can close a stair entrance. Keep its geometry for pose
    // recognition, but add graph edges only where the endpoint has clearance.
    stairs_.push_back(std::move(stair));
  }

  const size_t count = 2 * stairs_.size();
  connections_.resize(count);
  for (size_t from = 0; from < count; ++from) {
    const auto & stair = stairs_[from / 2];
    const auto & entry = stair.ends[from % 2];
    const auto & exit = stair.ends[1 - from % 2];
    if (floors_.at(entry.floor).grid.fits(entry.pose.xy) &&
      floors_.at(exit.floor).grid.fits(exit.pose.xy))
    {
      connections_[from].push_back({from ^ 1U, flight(stair, from % 2)});
    }
    for (size_t to = 0; to < count; ++to) {
      const auto & next = stairs_[to / 2].ends[to % 2];
      if (from == to || entry.floor != next.floor) {continue;}
      Pose arrival = entry.pose;
      arrival.yaw = wrap_angle(arrival.yaw + kPi);
      if (auto segment = walk(arrival, next.pose, entry.floor)) {
        connections_[from].push_back({to, std::move(*segment)});
      }
    }
  }
}

std::optional<double> RoutePlanner::floor_height(const std::string & id) const
{
  const auto floor = floors_.find(id);
  if (floor == floors_.end()) {return std::nullopt;}
  return floor->second.height;
}

std::string RoutePlanner::locate_floor(Pose pose) const
{
  double best = std::numeric_limits<double>::infinity();
  std::string result;
  for (const auto & [id, floor] : floors_) {
    if (!floor.grid.contains_free(pose.xy)) {continue;}
    double error = std::abs(pose.z - floor.height);
    for (const auto & stair : stairs_) {
      for (const auto & end : stair.ends) {
        if (end.floor == id && distance(pose.xy, end.pose.xy) <= 0.65) {
          error = std::min(error, std::abs(pose.z - end.pose.z));
        }
      }
    }
    if (error <= floor_tolerance_ && error < best) {
      result = id;
      best = error;
    }
  }
  return result;
}

const RoutePlanner::Stair * RoutePlanner::locate_stair(Pose pose) const
{
  double best = std::numeric_limits<double>::infinity();
  const Stair * result = nullptr;
  for (const auto & stair : stairs_) {
    const auto & [xmin, ymin, xmax, ymax] = stair.bounds;
    const auto & [x, y] = pose.xy;
    if (x < xmin || x > xmax || y < ymin || y > ymax) {continue;}
    const auto & a = stair.ends[0].pose;
    const auto & b = stair.ends[1].pose;
    const double dx = b.xy.x - a.xy.x, dy = b.xy.y - a.xy.y;
    const double t = ((x - a.xy.x) * dx + (y - a.xy.y) * dy) / (dx * dx + dy * dy);
    if (t <= 0 || t >= 1) {continue;}
    const double lateral = distance(pose.xy, {a.xy.x + t * dx, a.xy.y + t * dy});
    const double vertical = std::abs(pose.z - (a.z + t * (b.z - a.z)));
    const double score = std::hypot(lateral / stair_lateral_tolerance_,
      vertical / stair_vertical_tolerance_);
    if (lateral <= stair_lateral_tolerance_ && vertical <= stair_vertical_tolerance_ &&
      score < best)
    {
      result = &stair;
      best = score;
    }
  }
  return result;
}

std::optional<Segment> RoutePlanner::walk(Pose from, Pose to, const std::string & floor) const
{
  const auto & surface = floors_.at(floor);
  const auto points = surface.grid.astar(from.xy, to.xy);
  if (points.empty()) {return std::nullopt;}
  Segment result{Motion::walk, floor, floor, "", {}};
  for (size_t i = 0; i + 1 < points.size(); ++i) {
    result.poses.push_back(
      {points[i], i == 0 ? from.z : surface.height, yaw_between(points[i], points[i + 1])});
  }
  result.poses.push_back(to);
  return result;
}

Segment RoutePlanner::flight(const Stair & stair, size_t side, std::optional<Pose> start) const
{
  const auto & entry = stair.ends[side];
  const auto & exit = stair.ends[1 - side];
  Pose from = start.value_or(entry.pose), to = exit.pose;
  from.yaw = entry.pose.yaw;
  to.yaw = wrap_angle(to.yaw + kPi);
  return {side == 0 ? Motion::stairs_up : Motion::stairs_down,
    entry.floor, exit.floor, stair.id, {from, to}};
}

std::vector<Segment> RoutePlanner::route_to_goal(
  const std::vector<std::vector<Edge>> & graph, size_t start, size_t goal,
  std::optional<size_t> forbidden_next) const
{
  using Cost = std::pair<size_t, double>;
  using Entry = std::pair<Cost, size_t>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
  std::vector<Cost> best(graph.size(),
    {std::numeric_limits<size_t>::max(), std::numeric_limits<double>::infinity()});
  std::vector<const Edge *> previous(graph.size(), nullptr);
  std::vector<size_t> parents(graph.size());
  best[start] = {0, 0};
  queue.emplace(best[start], start);
  while (!queue.empty()) {
    const auto [cost, node] = queue.top();
    queue.pop();
    if (cost != best[node]) {continue;}
    if (node == goal) {
      std::vector<Segment> result;
      for (size_t current = goal; current != start; current = parents[current]) {
        result.push_back(previous[current]->segment);
      }
      std::reverse(result.begin(), result.end());
      return result;
    }
    for (const auto & edge : graph[node]) {
      if (node == start && forbidden_next && edge.to == *forbidden_next) {continue;}
      const Cost candidate{cost.first + (edge.segment.motion != Motion::walk),
        cost.second + edge.segment.length()};
      if (candidate < best[edge.to]) {
        best[edge.to] = candidate;
        parents[edge.to] = node;
        previous[edge.to] = &edge;
        queue.emplace(candidate, edge.to);
      }
    }
  }
  return {};
}

std::vector<Segment> RoutePlanner::plan(Pose start, Pose goal, bool project_goal_to_floor) const
{
  const auto goal_floor = locate_floor(goal);
  if (goal_floor.empty()) {throw std::runtime_error("goal is outside a known walkable surface");}
  if (!floors_.at(goal_floor).grid.fits(goal.xy)) {
    throw std::runtime_error("goal lacks footprint clearance on " + goal_floor);
  }
  if (project_goal_to_floor) {goal.z = floors_.at(goal_floor).height;}
  const auto start_floor = locate_floor(start);
  const auto * on_stair = start_floor.empty() ? locate_stair(start) : nullptr;
  if (start_floor.empty() && !on_stair) {
    throw std::runtime_error("robot is outside a known walkable surface or stair");
  }
  if (start_floor == goal_floor) {
    if (auto direct = walk(start, goal, start_floor)) {return {std::move(*direct)};}
  }

  const size_t goal_node = connections_.size();
  auto graph = connections_;
  graph.emplace_back();
  for (size_t node = 0; node < goal_node; ++node) {
    const auto & end = stairs_[node / 2].ends[node % 2];
    if (end.floor != goal_floor) {continue;}
    Pose arrival = end.pose;
    arrival.yaw = wrap_angle(arrival.yaw + kPi);
    if (auto final_walk = walk(arrival, goal, goal_floor)) {
      graph[node].push_back({goal_node, std::move(*final_walk)});
    }
  }

  std::tuple<size_t, double, double> best{std::numeric_limits<size_t>::max(),
    std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()};
  std::vector<Segment> result;
  // On a landing, prefer continuing toward the goal over returning to a
  // main floor just because the previous flight is closer.
  const bool already_in_stairwell = on_stair || floors_.at(start_floor).landing;
  for (size_t entry = 0; entry < goal_node; ++entry) {
    const size_t side = entry % 2;
    const size_t exit = entry ^ 1U;
    const auto & stair = stairs_[entry / 2];
    const auto & end = stair.ends[side];
    const auto & exit_end = stair.ends[1 - side];
    if (!floors_.at(exit_end.floor).grid.fits(exit_end.pose.xy)) {continue;}
    std::optional<Segment> approach;
    if (on_stair) {
      if (&stair != on_stair) {continue;}
    } else {
      if (end.floor != start_floor) {continue;}
      approach = walk(start, end.pose, start_floor);
      if (!approach) {continue;}
    }
    auto tail = route_to_goal(graph, exit, goal_node, on_stair ? std::nullopt :
      std::optional<size_t>{entry});
    if (tail.empty()) {continue;}
    auto stairs = flight(stair, side, on_stair ? std::optional<Pose>{start} : std::nullopt);
    const double walking = approach ? approach->length() : 0;
    double total = walking + stairs.length();
    size_t flights = 1;
    for (const auto & segment : tail) {
      total += segment.length();
      flights += segment.motion != Motion::walk;
    }
    const auto rank = std::make_tuple(already_in_stairwell ? flights : 0,
      on_stair ? total : walking, total);
    if (rank >= best) {continue;}
    best = rank;
    result.clear();
    if (approach && (approach->poses.size() > 1 ||
      std::abs(wrap_angle(start.yaw - end.pose.yaw)) > 0.10))
    {
      result.push_back(std::move(*approach));
    }
    result.push_back(std::move(stairs));
    result.insert(result.end(), tail.begin(), tail.end());
  }
  if (result.empty()) {
    throw std::runtime_error("no connected route at the configured robot radius");
  }
  return result;
}
}  // namespace schedule

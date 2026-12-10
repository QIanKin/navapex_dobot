#include "grid.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <tuple>

#include "nav2_map_server/map_io.hpp"

namespace schedule
{
namespace
{
constexpr double kDiagonal = 1.4142135623730951;
constexpr double kEpsilon = 1e-9;
constexpr std::array<XY, 8> kSteps{{
  {-1, 0}, {1, 0}, {0, -1}, {0, 1}, {-1, -1}, {-1, 1}, {1, -1}, {1, 1}
}};

bool intersects_box(XY from, XY to, XY low, XY high)
{
  double enter = 0, leave = 1;
  for (auto [start, end, min, max] : {
      std::array{from.x, to.x, low.x, high.x}, std::array{from.y, to.y, low.y, high.y}})
  {
    if (start == end) {
      if (start < min || start > max) {return false;}
      continue;
    }
    const double t0 = (min - start) / (end - start), t1 = (max - start) / (end - start);
    enter = std::max(enter, std::min(t0, t1));
    leave = std::min(leave, std::max(t0, t1));
    if (enter > leave) {return false;}
  }
  return true;
}

bool capsule_touches_cell(XY from, XY to, double radius, int x, int y)
{
  if (intersects_box(from, to, {x - radius, double(y)}, {x + 1 + radius, y + 1.0}) ||
    intersects_box(from, to, {double(x), y - radius}, {x + 1.0, y + 1 + radius}))
  {
    return true;
  }

  // A square expanded by a disk is two strips and four rounded corners.
  const XY delta{to.x - from.x, to.y - from.y};
  const double squared = delta.x * delta.x + delta.y * delta.y;
  for (double corner_x : {double(x), x + 1.0}) {
    for (double corner_y : {double(y), y + 1.0}) {
      double t = 0;
      if (squared > 0) {
        t = std::clamp(
          ((corner_x - from.x) * delta.x + (corner_y - from.y) * delta.y) / squared,
          0.0, 1.0);
      }
      if (distance({corner_x, corner_y}, {from.x + t * delta.x, from.y + t * delta.y}) <=
        radius + kEpsilon)
      {
        return true;
      }
    }
  }
  return false;
}
}  // namespace

double distance(XY a, XY b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

Grid::Grid(const std::filesystem::path & yaml, double radius)
{
  const auto params = nav2_map_server::loadMapYaml(yaml.string());
  nav_msgs::msg::OccupancyGrid map;
  nav2_map_server::loadMapFromFile(params, map);
  width_ = static_cast<int>(map.info.width);
  height_ = static_cast<int>(map.info.height);
  resolution_ = params.resolution;
  if (!std::isfinite(resolution_) || resolution_ <= 0 || width_ <= 0 || height_ <= 0 ||
    static_cast<int64_t>(width_) * height_ > std::numeric_limits<int>::max())
  {
    throw std::runtime_error("invalid grid geometry in " + yaml.string());
  }
  radius_ = radius / resolution_;
  origin_ = {params.origin.at(0), params.origin.at(1)};
  cosine_ = std::cos(params.origin.at(2));
  sine_ = std::sin(params.origin.at(2));
  occupancy_ = std::move(map.data);
  clear_.resize(occupancy_.size());
  moves_.resize(occupancy_.size());
  if (2 * radius_ >= std::min(width_, height_)) {return;}

  std::array<std::vector<Cell>, 9> swept_cells;
  const int extent = static_cast<int>(std::ceil(radius_ + 1.5));
  for (size_t step = 0; step < swept_cells.size(); ++step) {
    XY end{0.5, 0.5};
    if (step < kSteps.size()) {
      end.x += kSteps[step].x;
      end.y += kSteps[step].y;
    }
    for (int y = -extent; y <= extent; ++y) {
      for (int x = -extent; x <= extent; ++x) {
        if (capsule_touches_cell({0.5, 0.5}, end, radius_, x, y)) {
          swept_cells[step].push_back({x, y});
        }
      }
    }
  }
  auto offsets_free = [&](Cell cell, const std::vector<Cell> & offsets) {
      return std::all_of(offsets.begin(), offsets.end(), [&](Cell offset) {
        return free({cell.x + offset.x, cell.y + offset.y});
      });
    };
  for (int y = 0; y < height_; ++y) {
    for (int x = 0; x < width_; ++x) {
      if (free({x, y})) {
        clear_[index({x, y})] = offsets_free({x, y}, swept_cells.back());
      }
    }
  }
  for (int y = 0; y < height_; ++y) {
    for (int x = 0; x < width_; ++x) {
      const int id = index({x, y});
      if (!clear_[id]) {continue;}
      for (size_t step = 0; step < kSteps.size(); ++step) {
        const int dx = static_cast<int>(kSteps[step].x), dy = static_cast<int>(kSteps[step].y);
        if (!free({x + dx, y + dy}) || !clear_[index({x + dx, y + dy})]) {continue;}
        if (dx && dy && (!clear_[index({x + dx, y})] || !clear_[index({x, y + dy})])) {
          continue;
        }
        if (offsets_free({x, y}, swept_cells[step])) {
          moves_[id] |= static_cast<uint8_t>(1U << step);
        }
      }
    }
  }
}

int Grid::index(Cell cell) const
{
  return cell.y * width_ + cell.x;
}

bool Grid::free(Cell cell) const
{
  return cell.x >= 0 && cell.x < width_ && cell.y >= 0 && cell.y < height_ &&
         occupancy_[index(cell)] == 0;
}

XY Grid::to_grid(XY point) const
{
  const double dx = point.x - origin_.x, dy = point.y - origin_.y;
  return {(cosine_ * dx + sine_ * dy) / resolution_, (cosine_ * dy - sine_ * dx) / resolution_};
}

XY Grid::to_world(int id) const
{
  const double x = (id % width_ + 0.5) * resolution_;
  const double y = (id / width_ + 0.5) * resolution_;
  return {origin_.x + cosine_ * x - sine_ * y, origin_.y + sine_ * x + cosine_ * y};
}

bool Grid::contains_free(XY point) const
{
  const XY p = to_grid(point);
  return p.x >= 0 && p.x < width_ && p.y >= 0 && p.y < height_ &&
         free({static_cast<int>(p.x), static_cast<int>(p.y)});
}

bool Grid::fits(XY point) const
{
  const auto p = to_grid(point);
  return segment_clear(p, p);
}

bool Grid::segment_clear(XY start, XY goal) const
{
  const double left = std::min(start.x, goal.x) - radius_;
  const double right = std::max(start.x, goal.x) + radius_;
  const double bottom = std::min(start.y, goal.y) - radius_;
  const double top = std::max(start.y, goal.y) + radius_;
  if (!(left > 0 && bottom > 0 && right < width_ && top < height_)) {return false;}
  for (int y = static_cast<int>(std::ceil(bottom)) - 1; y <= static_cast<int>(top); ++y) {
    for (int x = static_cast<int>(std::ceil(left)) - 1; x <= static_cast<int>(right); ++x) {
      if (!free({x, y}) && capsule_touches_cell(start, goal, radius_, x, y)) {
        return false;
      }
    }
  }
  return true;
}

std::optional<int> Grid::connect(XY point) const
{
  if (!segment_clear(point, point)) {return std::nullopt;}
  const int x = static_cast<int>(point.x), y = static_cast<int>(point.y);
  std::optional<int> best;
  double nearest = std::numeric_limits<double>::infinity();
  for (int row = std::max(0, y - 1); row <= std::min(height_ - 1, y + 1); ++row) {
    for (int col = std::max(0, x - 1); col <= std::min(width_ - 1, x + 1); ++col) {
      const int id = index({col, row});
      const XY center{col + 0.5, row + 0.5};
      const double length = distance(point, center);
      if (clear_[id] && length < nearest && segment_clear(point, center)) {
        best = id;
        nearest = length;
      }
    }
  }
  return best;
}

std::vector<XY> Grid::astar(XY start, XY goal) const
{
  const auto a = to_grid(start), b = to_grid(goal);
  if (segment_clear(a, b)) {
    if (distance(start, goal) < kEpsilon) {return {goal};}
    return {start, goal};
  }
  const auto first = connect(a), last = connect(b);
  if (!first || !last) {return {};}
  auto heuristic = [&](int id) {
      const int dx = std::abs(id % width_ - *last % width_);
      const int dy = std::abs(id / width_ - *last / width_);
      return std::max(dx, dy) + (kDiagonal - 1) * std::min(dx, dy);
    };
  using Entry = std::tuple<double, double, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
  std::vector<double> cost(occupancy_.size(), std::numeric_limits<double>::infinity());
  std::vector<int> parents(occupancy_.size(), -1);
  cost[*first] = 0;
  queue.emplace(heuristic(*first), 0, *first);
  while (!queue.empty()) {
    const auto [priority, negative_g, id] = queue.top();
    queue.pop();
    if (-negative_g != cost[id]) {continue;}
    if (id == *last) {
      std::vector<XY> path{goal};
      for (int node = id; node != -1; node = parents[node]) {
        const auto center = to_world(node);
        if (distance(path.back(), center) > kEpsilon) {path.push_back(center);}
      }
      if (distance(path.back(), start) > kEpsilon) {path.push_back(start);}
      std::reverse(path.begin(), path.end());
      return path;
    }
    for (size_t step = 0; step < kSteps.size(); ++step) {
      if (!(moves_[id] & (1U << step))) {continue;}
      const int next = id + static_cast<int>(kSteps[step].y) * width_ +
        static_cast<int>(kSteps[step].x);
      const double next_cost = cost[id] + (step < 4 ? 1.0 : kDiagonal);
      if (next_cost + kEpsilon < cost[next]) {
        cost[next] = next_cost;
        parents[next] = id;
        queue.emplace(next_cost + heuristic(next), -next_cost, next);
      }
    }
  }
  return {};
}
}  // namespace schedule

#pragma once

#include <map>
#include <string>

#include "grid.hpp"

namespace schedule
{
struct Pose
{
  XY xy;
  double z, yaw;
};

enum class Motion {walk, stairs_up, stairs_down};

struct Segment
{
  Motion motion;
  std::string from_floor, to_floor, stair_id;
  std::vector<Pose> poses;
  double length() const;
};

double wrap_angle(double angle);

class RoutePlanner
{
public:
  RoutePlanner(
    const std::filesystem::path & directory, double radius, double floor_tolerance,
    double stair_lateral_tolerance, double stair_vertical_tolerance);

  const std::string & frame() const {return frame_;}
  std::optional<double> floor_height(const std::string & id) const;
  std::string locate_floor(Pose pose) const;
  std::vector<Segment> plan(Pose start, Pose goal, bool project_goal_to_floor = false) const;
  std::optional<Segment> walk(Pose from, Pose to, const std::string & floor) const;

private:
  struct Floor {double height; bool landing; Grid grid;};
  struct Endpoint {std::string floor; Pose pose;};
  struct Stair
  {
    std::string id;
    std::array<Endpoint, 2> ends;
    std::array<double, 4> bounds;
  };
  struct Edge {size_t to; Segment segment;};

  const Stair * locate_stair(Pose pose) const;
  Segment flight(const Stair & stair, size_t side, std::optional<Pose> start = {}) const;
  std::vector<Segment> route_to_goal(
    const std::vector<std::vector<Edge>> & graph, size_t start, size_t goal,
    std::optional<size_t> forbidden_next) const;

  std::string frame_;
  std::map<std::string, Floor> floors_;
  std::vector<Stair> stairs_;
  std::vector<std::vector<Edge>> connections_;
  double floor_tolerance_, stair_lateral_tolerance_, stair_vertical_tolerance_;
};
}  // namespace schedule

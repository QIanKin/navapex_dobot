#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "schedule_scheduler/msg/route_plan.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "tf2/exceptions.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "yaml-cpp/yaml.h"

#include "route.hpp"

namespace schedule
{
namespace
{
using PoseStamped = geometry_msgs::msg::PoseStamped;
using Path = nav_msgs::msg::Path;
using RoutePlan = schedule_scheduler::msg::RoutePlan;
using RouteSegment = schedule_scheduler::msg::RouteSegment;
using GoalId = std_msgs::msg::UInt8;
using Clock = std::chrono::steady_clock;

std::map<std::uint8_t, Pose> load_goals(
  const std::filesystem::path & file, const RoutePlanner & planner)
{
  std::map<std::uint8_t, Pose> goals;
  if (!std::filesystem::exists(file)) {return goals;}
  const auto catalog = YAML::LoadFile(file.string());
  if (!catalog.IsMap()) {throw std::runtime_error("expected a goal map in " + file.string());}
  for (const auto & entry : catalog) {
    const auto id = entry.first.as<int>();
    const auto & data = entry.second;
    const auto floor = data["floor"].as<std::string>();
    const auto height = planner.floor_height(floor);
    if (!height) {
      throw std::runtime_error(
              "unknown floor " + floor + " for goal " + std::to_string(id));
    }
    const Pose pose{{data["x"].as<double>(), data["y"].as<double>()},
      *height, data["yaw"].as<double>()};
    if (id < 0 || id > std::numeric_limits<std::uint8_t>::max() ||
      !std::isfinite(pose.xy.x) || !std::isfinite(pose.xy.y) || !std::isfinite(pose.yaw) ||
      !goals.emplace(static_cast<std::uint8_t>(id), pose).second)
    {
      throw std::runtime_error("invalid or duplicate goal " + std::to_string(id));
    }
  }
  return goals;
}

std::optional<Pose> read_pose(const PoseStamped & message, double z_offset)
{
  const auto & p = message.pose.position;
  const auto & q = message.pose.orientation;
  const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
    !std::isfinite(norm) || norm < 1e-6)
  {
    return std::nullopt;
  }
  const double x = q.x / norm, y = q.y / norm, z = q.z / norm, w = q.w / norm;
  return Pose{{p.x, p.y}, p.z - z_offset,
    std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))};
}

Path make_path(const std_msgs::msg::Header & header, const std::vector<Pose> & poses)
{
  Path path;
  path.header = header;
  path.poses.reserve(poses.size());
  for (const auto & pose : poses) {
    PoseStamped point;
    point.header = header;
    point.pose.position.x = pose.xy.x;
    point.pose.position.y = pose.xy.y;
    point.pose.position.z = pose.z;
    point.pose.orientation.z = std::sin(pose.yaw / 2);
    point.pose.orientation.w = std::cos(pose.yaw / 2);
    path.poses.push_back(std::move(point));
  }
  return path;
}
}  // namespace

class Scheduler : public rclcpp::Node
{
public:
  Scheduler()
  : Node("schedule_scheduler"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    const auto directory = declare_parameter<std::string>("map_dir",
      ament_index_cpp::get_package_share_directory("schedule_scheduler") + "/map");
    const auto pose_topic = declare_parameter<std::string>("pose_topic", "/localization/pose");
    const auto goal_topic = declare_parameter<std::string>("goal_topic", "/goal_pose");
    const auto goal_id_topic = declare_parameter<std::string>("goal_id_topic", "/schedule/goal_id");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    pose_child_frame_ = declare_parameter<std::string>("pose_child_frame", "body");
    const double radius = declare_parameter("robot_radius", std::hypot(0.45, 0.25));
    pose_z_offset_ = declare_parameter("pose_z_offset", 0.49);
    project_goal_to_floor_ = declare_parameter("project_goal_to_floor", false);
    const double floor_z_tolerance = declare_parameter("floor_z_tolerance", 0.45);
    const double stair_lateral_tolerance = declare_parameter("stair_lateral_tolerance", 0.60);
    const double stair_z_tolerance = declare_parameter("stair_z_tolerance", 0.46);
    max_pose_age_ = declare_parameter("max_pose_age", 2.0);
    for (const double value : {radius, floor_z_tolerance, stair_lateral_tolerance,
        stair_z_tolerance, max_pose_age_})
    {
      if (!std::isfinite(value) || value <= 0) {
        throw std::invalid_argument("radius, tolerances and max_pose_age must be positive");
      }
    }
    if (base_frame_.empty() || pose_child_frame_.empty() || !std::isfinite(pose_z_offset_)) {
      throw std::invalid_argument("invalid base_frame, pose_child_frame or pose_z_offset");
    }
    planner_ = std::make_unique<RoutePlanner>(directory, radius, floor_z_tolerance,
      stair_lateral_tolerance, stair_z_tolerance);
    goals_ = load_goals(std::filesystem::path(directory) / "goals.yaml", *planner_);

    const auto retained = rclcpp::QoS(1).reliable().transient_local();
    plan_pub_ = create_publisher<RoutePlan>("/schedule/plan", retained);
    path_pub_ = create_publisher<Path>("/schedule/path", retained);
    pose_sub_ = create_subscription<PoseStamped>(pose_topic, rclcpp::SensorDataQoS(),
      [this](const PoseStamped & pose) {on_pose(pose);});
    goal_sub_ = create_subscription<PoseStamped>(goal_topic, rclcpp::QoS(10),
      [this](const PoseStamped & goal) {on_goal(goal);});
    goal_id_sub_ = create_subscription<GoalId>(goal_id_topic, rclcpp::QoS(10),
      [this](const GoalId & goal) {on_goal_id(goal.data);});
    RCLCPP_INFO(get_logger(), "Loaded %s in %s; planning radius %.2f m, %s ground z offset %.2f m",
      directory.c_str(), planner_->frame().c_str(), radius, base_frame_.c_str(), pose_z_offset_);
    RCLCPP_INFO(get_logger(), "Loaded %zu preset goals on %s", goals_.size(), goal_id_topic.c_str());
  }

private:
  bool fresh_pose() const
  {
    return pose_ && std::chrono::duration<double>(Clock::now() - pose_received_).count() <=
           max_pose_age_;
  }

  void on_pose(const PoseStamped & message)
  {
    if (message.header.frame_id != planner_->frame() || !read_pose(message, 0.0)) {
      pose_.reset();
      return;
    }

    try {
      PoseStamped base_pose = message;
      if (pose_child_frame_ != base_frame_) {
        // The localization message already contains map_from_body at this stamp.
        const auto extrinsic = tf_buffer_.lookupTransform(
          pose_child_frame_, base_frame_, rclcpp::Time(message.header.stamp));
        tf2::Transform map_from_body, body_from_base;
        tf2::fromMsg(message.pose, map_from_body);
        tf2::fromMsg(extrinsic.transform, body_from_base);
        tf2::toMsg(map_from_body * body_from_base, base_pose.pose);
      }
      const auto pose = read_pose(base_pose, pose_z_offset_);
      if (!pose) {
        pose_.reset();
        return;
      }
      pose_ = pose;
      pose_received_ = Clock::now();
      if (goal_ && waiting_for_pose_) {compute_plan();}
    } catch (const tf2::TransformException & error) {
      pose_.reset();
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Cannot transform localization pose from %s to %s: %s",
        pose_child_frame_.c_str(), base_frame_.c_str(), error.what());
    }
  }

  void on_goal(const PoseStamped & message)
  {
    if (message.header.frame_id != planner_->frame()) {
      accept_goal(std::nullopt, "goal frame must be " + planner_->frame());
      return;
    }
    accept_goal(read_pose(message, 0.0), "goal must have finite XYZ and a valid orientation");
  }

  void on_goal_id(std::uint8_t id)
  {
    const auto goal = goals_.find(id);
    if (goal == goals_.end()) {
      const auto detail = "unknown goal ID " + std::to_string(id);
      RCLCPP_WARN(get_logger(), "%s", detail.c_str());
      accept_goal(std::nullopt, detail);
      return;
    }
    accept_goal(goal->second);
  }

  void accept_goal(std::optional<Pose> goal, const std::string & error = {})
  {
    plan_id_ = std::to_string(get_clock()->now().nanoseconds()) + "-" + std::to_string(++sequence_);
    segments_.clear();
    goal_ = goal;
    waiting_for_pose_ = false;
    if (!goal_) {
      publish(RoutePlan::FAILED, error);
    } else if (!fresh_pose()) {
      waiting_for_pose_ = true;
      publish(RoutePlan::WAITING_FOR_POSE, "waiting for a fresh localization pose");
    } else {
      compute_plan();
    }
  }

  void compute_plan()
  {
    waiting_for_pose_ = false;
    const auto start_time = Clock::now();
    try {
      segments_ = planner_->plan(*pose_, *goal_, project_goal_to_floor_);
    } catch (const std::runtime_error & error) {
      RCLCPP_WARN(get_logger(), "%s", error.what());
      publish(RoutePlan::FAILED, error.what());
      return;
    }
    RCLCPP_INFO(get_logger(), "Plan %s: %zu segments in %.2f ms", plan_id_.c_str(), segments_.size(),
      std::chrono::duration<double, std::milli>(Clock::now() - start_time).count());
    waiting_for_pose_ = false;
    publish(RoutePlan::READY, "");
  }

  void publish(uint8_t state, const std::string & detail)
  {
    state_ = state;
    RoutePlan plan;
    plan.header.frame_id = planner_->frame();
    plan.header.stamp = now();
    plan.plan_id = plan_id_;
    plan.status = state;
    plan.detail = detail;
    Path full_path;
    full_path.header = plan.header;
    if (state == RoutePlan::READY) {
      for (const auto & segment : segments_) {
        RouteSegment message;
        message.path = make_path(plan.header, segment.poses);
        full_path.poses.insert(full_path.poses.end(),
          message.path.poses.begin(), message.path.poses.end());
        plan.segments.push_back(std::move(message));
      }
    }
    plan_pub_->publish(plan);
    path_pub_->publish(full_path);
  }

  std::unique_ptr<RoutePlanner> planner_;
  std::map<std::uint8_t, Pose> goals_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::optional<Pose> pose_, goal_;
  Clock::time_point pose_received_;
  double pose_z_offset_, max_pose_age_;
  std::string base_frame_, pose_child_frame_;
  bool project_goal_to_floor_;
  bool waiting_for_pose_{false};
  std::string plan_id_;
  uint64_t sequence_{0};
  uint8_t state_{RoutePlan::WAITING_FOR_POSE};
  std::vector<Segment> segments_;
  rclcpp::Subscription<PoseStamped>::SharedPtr pose_sub_, goal_sub_;
  rclcpp::Subscription<GoalId>::SharedPtr goal_id_sub_;
  rclcpp::Publisher<RoutePlan>::SharedPtr plan_pub_;
  rclcpp::Publisher<Path>::SharedPtr path_pub_;
};
}  // namespace schedule

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int status = 0;
  try {
    rclcpp::spin(std::make_shared<schedule::Scheduler>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("schedule_scheduler"), "%s", error.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}

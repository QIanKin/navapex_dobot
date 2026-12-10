#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <grid_map_core/GridMap.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

namespace
{
using Cloud = sensor_msgs::msg::PointCloud2;
using Costmap = nav_msgs::msg::OccupancyGrid;
using Transform = geometry_msgs::msg::Transform;
using namespace std::chrono_literals;

Eigen::Isometry3d toEigen(const Transform & transform)
{
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  const auto & q = transform.rotation;
  const auto & p = transform.translation;
  result.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
  result.translation() << p.x, p.y, p.z;
  return result;
}

std::optional<std::array<size_t, 3>> xyzOffsets(const Cloud & cloud)
{
  if (cloud.is_bigendian || cloud.row_step < size_t{cloud.width} * cloud.point_step ||
    cloud.data.size() < size_t{cloud.height} * cloud.row_step)
  {
    return std::nullopt;
  }
  std::array<size_t, 3> offsets{};
  const std::array<std::string, 3> axes = {"x", "y", "z"};
  for (size_t dim = 0; dim < axes.size(); ++dim) {
    const auto field = std::find_if(cloud.fields.begin(), cloud.fields.end(), [&](const auto & f) {
      return f.name == axes[dim];
    });
    if (field == cloud.fields.end() || field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
      field->count != 1 || size_t{field->offset} + sizeof(float) > cloud.point_step)
    {
      return std::nullopt;
    }
    offsets[dim] = field->offset;
  }
  return offsets;
}

struct CellObservation
{
  unsigned int count = 0;
  float lowest = std::numeric_limits<float>::infinity();
  float highest = -std::numeric_limits<float>::infinity();
};

class LocalElevationMap : public rclcpp::Node
{
public:
  LocalElevationMap()
  : Node("local_elevation_map"),
    odom_frame_(declare_parameter<std::string>("odom_frame", "odom")),
    robot_frame_(declare_parameter<std::string>("robot_frame", "base_link")),
    gravity_frame_(declare_parameter<std::string>("gravity_frame", "map")),
    terrain_frame_(declare_parameter<std::string>("terrain_frame", "local_terrain")),
    min_range_(declare_parameter("min_range", declare_parameter("min_radius", 0.40))),
    max_range_(declare_parameter("max_range", 4.0)),
    min_relative_z_(declare_parameter("min_relative_z", -1.20)),
    max_relative_z_(declare_parameter("max_relative_z", 1.50)),
    observation_timeout_(declare_parameter("observation_timeout", 1.0)),
    obstacle_height_(declare_parameter("obstacle_height", 0.20)),
    fill_elevation_gaps_(declare_parameter("fill_elevation_gaps", true)),
    min_points_(declare_parameter("min_points_per_cell", 1)),
    tf_buffer_(get_clock()), tf_listener_(tf_buffer_), terrain_tf_(this),
    grid_({"elevation", "surface_max", "height_range", "observation_count", "age"})
  {
    const double length = declare_parameter("length", 8.0);
    const double resolution = declare_parameter("resolution", 0.05);
    if (odom_frame_.empty() || robot_frame_.empty() || gravity_frame_.empty() ||
      terrain_frame_.empty() || terrain_frame_ == odom_frame_ || terrain_frame_ == robot_frame_ ||
      terrain_frame_ == gravity_frame_ ||
      !std::isfinite(length) || !std::isfinite(resolution) || resolution <= 0.0 || length < resolution ||
      !std::isfinite(min_range_) || min_range_ < 0.0 || !std::isfinite(max_range_) ||
      max_range_ <= min_range_ || !std::isfinite(min_relative_z_) ||
      !std::isfinite(max_relative_z_) || max_relative_z_ <= min_relative_z_ ||
      !std::isfinite(observation_timeout_) || observation_timeout_ <= 0.0 || min_points_ < 1)
    {
      throw std::invalid_argument("Invalid local elevation map parameters");
    }
    if (!std::isfinite(obstacle_height_) || obstacle_height_ <= 0.0)
    {
      throw std::invalid_argument("obstacle_height must be finite and positive");
    }

    grid_.setFrameId(terrain_frame_);
    grid_.setGeometry(grid_map::Length(length, length), resolution);
    grid_.setBasicLayers({"elevation"});
    observations_.resize(grid_.getSize().prod());
    costmap_elevations_.resize(observations_.size());

    map_pub_ = create_publisher<grid_map_msgs::msg::GridMap>("perception/local_elevation_map", 1);
    costmap_pub_ = create_publisher<Costmap>("perception/local_costmap", 1);
    cloud_pub_ = create_publisher<Cloud>("perception/local_elevation_cloud", rclcpp::SensorDataQoS());
    cloud_sub_ = create_subscription<Cloud>(
      "/cloud_registered_body", rclcpp::SensorDataQoS().keep_last(2),
      [this](Cloud::ConstSharedPtr cloud) {
        const rclcpp::Time stamp(cloud->header.stamp);
        if (stamp.nanoseconds() > last_stamp_.nanoseconds() &&
          (!pending_ || stamp > rclcpp::Time(pending_->header.stamp)))
        {
          if (!pending_) {
            pending_since_ = std::chrono::steady_clock::now();
          }
          pending_ = std::move(cloud);
        }
      });
    update_timer_ = create_wall_timer(10ms, [this]() {processPending();});
  }

private:
  void levelFrame(const rclcpp::Time & stamp)
  {
    if (terrain_from_odom_) {
      return;
    }
    const auto gravity_from_odom = toEigen(
      tf_buffer_.lookupTransform(gravity_frame_, odom_frame_, stamp).transform);
    const Eigen::Vector3d up_in_odom = gravity_from_odom.linear().transpose() * Eigen::Vector3d::UnitZ();
    const auto terrain_from_odom =
      Eigen::Quaterniond::FromTwoVectors(up_in_odom, Eigen::Vector3d::UnitZ());
    const auto odom_from_terrain = terrain_from_odom.conjugate();

    // Freeze only the vertical alignment. Keep the origin in local odometry.
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = stamp;
    transform.header.frame_id = odom_frame_;
    transform.child_frame_id = terrain_frame_;
    transform.transform.rotation.x = odom_from_terrain.x();
    transform.transform.rotation.y = odom_from_terrain.y();
    transform.transform.rotation.z = odom_from_terrain.z();
    transform.transform.rotation.w = odom_from_terrain.w();
    terrain_tf_.sendTransform(transform);
    terrain_from_odom_ = terrain_from_odom.toRotationMatrix();
  }

  void processPending()
  {
    if (!pending_) {
      return;
    }
    const rclcpp::Time stamp(pending_->header.stamp);
    Eigen::Isometry3d odom_from_cloud = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d odom_from_robot;
    try {
      odom_from_robot = toEigen(
        tf_buffer_.lookupTransform(odom_frame_, robot_frame_, stamp).transform);
      if (pending_->header.frame_id != odom_frame_) {
        odom_from_cloud = toEigen(
          tf_buffer_.lookupTransform(odom_frame_, pending_->header.frame_id, stamp).transform);
      }
      levelFrame(stamp);
    } catch (const tf2::TransformException & error) {
      // DDS can deliver the scan before the TF with the same timestamp.
      if (std::chrono::steady_clock::now() - pending_since_ >= 250ms) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Dropping scan: %s", error.what());
        pending_.reset();
      }
      return;
    }

    const auto cloud = std::move(pending_);
    const auto offsets = xyzOffsets(*cloud);
    if (!offsets) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Invalid PointCloud2 XYZ layout");
      return;
    }

    const Eigen::Isometry3d terrain_from_cloud = *terrain_from_odom_ * odom_from_cloud;
    const Eigen::Vector3d robot = *terrain_from_odom_ * odom_from_robot.translation();
    grid_.move(robot.head<2>());
    std::fill(observations_.begin(), observations_.end(), CellObservation{});
    const int rows = grid_.getSize().x();
    const double min_range_squared = min_range_ * min_range_;
    const double max_range_squared = max_range_ * max_range_;

    for (uint32_t row = 0; row < cloud->height; ++row) {
      for (uint32_t col = 0; col < cloud->width; ++col) {
        const auto * bytes = cloud->data.data() + size_t{row} * cloud->row_step +
          size_t{col} * cloud->point_step;
        Eigen::Vector3f xyz;
        for (size_t dim = 0; dim < offsets->size(); ++dim) {
          std::memcpy(&xyz[dim], bytes + (*offsets)[dim], sizeof(float));
        }
        if (!xyz.allFinite()) {
          continue;
        }

        const Eigen::Vector3d point = terrain_from_cloud * xyz.cast<double>();
        const Eigen::Vector3d relative = point - robot;
        grid_map::Index index;
        const double horizontal_range_squared = relative.head<2>().squaredNorm();
        if (horizontal_range_squared < min_range_squared ||
          horizontal_range_squared > max_range_squared ||
          relative.z() < min_relative_z_ || relative.z() > max_relative_z_ ||
          !grid_.getIndex(point.head<2>(), index))
        {
          continue;
        }

        auto & observation = observations_[index.x() + rows * index.y()];
        const float height = static_cast<float>(point.z());
        ++observation.count;
        observation.lowest = std::min(observation.lowest, height);
        observation.highest = std::max(observation.highest, height);
      }
    }

    const float elapsed = static_cast<float>((stamp - last_stamp_).seconds());
    updateLayers(elapsed);
    last_stamp_ = stamp;
    grid_.setTimestamp(stamp.nanoseconds());
    map_pub_->publish(grid_map::GridMapRosConverter::toMessage(grid_));
    publishCostmap(stamp, robot);
    if (cloud_pub_->get_subscription_count() > 0) {
      Cloud points;
      grid_map::GridMapRosConverter::toPointCloud(grid_, "elevation", points);
      cloud_pub_->publish(points);
    }
  }

  void updateLayers(float elapsed)
  {
    auto * elevation = grid_["elevation"].data();
    auto * surface_max = grid_["surface_max"].data();
    auto * height_range = grid_["height_range"].data();
    auto * count = grid_["observation_count"].data();
    auto * age = grid_["age"].data();
    constexpr float unknown = std::numeric_limits<float>::quiet_NaN();
    for (size_t i = 0; i < observations_.size(); ++i) {
      const auto & observation = observations_[i];
      if (observation.count >= static_cast<unsigned int>(min_points_)) {
        elevation[i] = observation.lowest;
        surface_max[i] = observation.highest;
        height_range[i] = observation.highest - observation.lowest;
        count[i] = static_cast<float>(observation.count);
        age[i] = 0.0f;
      } else if (std::isfinite(age[i])) {
        age[i] += elapsed;
        if (age[i] >= observation_timeout_) {
          elevation[i] = surface_max[i] = height_range[i] = count[i] = age[i] = unknown;
        }
      }
    }
  }

  void publishCostmap(const rclcpp::Time & stamp, const Eigen::Vector3d & robot)
  {
    const int width = grid_.getSize().x();
    const int height = grid_.getSize().y();
    const double resolution = grid_.getResolution();
    const grid_map::Position origin = grid_.getPosition() - 0.5 * grid_.getLength().matrix();

    Costmap costmap;
    costmap.header.frame_id = grid_.getFrameId();
    costmap.header.stamp = stamp;
    costmap.info.map_load_time = stamp;
    costmap.info.resolution = resolution;
    costmap.info.width = width;
    costmap.info.height = height;
    costmap.info.origin.position.x = origin.x();
    costmap.info.origin.position.y = origin.y();
    costmap.info.origin.orientation.w = 1.0;
    costmap.data.resize(costmap_elevations_.size(), -1);
    std::fill(costmap_elevations_.begin(), costmap_elevations_.end(),
      std::numeric_limits<float>::quiet_NaN());

    // Sample in OccupancyGrid order so the rolling buffer offset never affects world coordinates.
    const auto & elevation = grid_["elevation"];
    const auto & height_range = grid_["height_range"];
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < width; ++x) {
        const auto offset = static_cast<size_t>(y) * width + x;
        const grid_map::Position center = origin +
          resolution * grid_map::Position(x + 0.5, y + 0.5);
        grid_map::Index index;
        if (grid_.getIndex(center, index) && std::isfinite(elevation(index.x(), index.y()))) {
          costmap_elevations_[offset] = elevation(index.x(), index.y());
          costmap.data[offset] = occupancyValue(height_range(index.x(), index.y()));
        }
      }
    }

    // Test each pair once and apply the occupancy result to both sides of the edge.
    constexpr std::array<std::array<int, 2>, 4> neighbors = {{{1, 0}, {-1, 1}, {0, 1}, {1, 1}}};
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < width; ++x) {
        const auto offset = static_cast<size_t>(y) * width + x;
        const float current = costmap_elevations_[offset];
        if (!std::isfinite(current)) {
          continue;
        }
        for (const auto & delta : neighbors) {
          const int nx = x + delta[0];
          const int ny = y + delta[1];
          if (nx < 0 || nx >= width || ny >= height) {
            continue;
          }
          const auto neighbor = static_cast<size_t>(ny) * width + nx;
          const float adjacent = costmap_elevations_[neighbor];
          if (!std::isfinite(adjacent)) {
            continue;
          }
          const auto cost = occupancyValue(std::abs(adjacent - current));
          costmap.data[offset] = std::max(costmap.data[offset], cost);
          costmap.data[neighbor] = std::max(costmap.data[neighbor], cost);
        }
      }
    }
    if (fill_elevation_gaps_) {
      fillElevationGaps(costmap, origin, robot);
    }
    costmap_pub_->publish(costmap);
  }

  void fillElevationGaps(
    Costmap & costmap, const grid_map::Position & origin, const Eigen::Vector3d & robot) const
  {
    // Like D5, read each ring from the original observations for this map update.
    const auto observed = costmap.data;
    const int width = static_cast<int>(costmap.info.width);
    const int height = static_cast<int>(costmap.info.height);
    constexpr int search_cells = 3;
    constexpr float max_support_height_diff = 0.08f;
    const double resolution = grid_.getResolution();
    const double min_range_squared = min_range_ * min_range_;
    const double max_range_squared = max_range_ * max_range_;

    for (int y = 1; y + 1 < height; ++y) {
      for (int x = 1; x + 1 < width; ++x) {
        const auto offset = static_cast<size_t>(y) * width + x;
        if (observed[offset] != -1) {
          continue;
        }
        const grid_map::Position relative = origin +
          resolution * grid_map::Position(x + 0.5, y + 0.5) - robot.head<2>();
        const double range_squared = relative.squaredNorm();
        if (range_squared < min_range_squared || range_squared > max_range_squared) {
          continue;
        }

        float lowest = std::numeric_limits<float>::infinity();
        float highest = -std::numeric_limits<float>::infinity();
        const int full_rings = std::min({search_cells, x, y, width - 1 - x, height - 1 - y});
        for (int radius = 1; radius <= full_rings; ++radius) {
          // Give each perimeter cell to one side, including corners.
          std::array<bool, 4> support{};
          bool has_obstacle = false;
          for (int step = -radius; step < radius; ++step) {
            const std::array<std::array<int, 2>, 4> ring = {{{step, -radius},
              {radius, step}, {-step, radius}, {-radius, -step}}};
            for (size_t side = 0; side < ring.size(); ++side) {
              const int nx = x + ring[side][0];
              const int ny = y + ring[side][1];
              const auto neighbor = static_cast<size_t>(ny) * width + nx;
              if (observed[neighbor] == 100) {
                has_obstacle = true;
              } else if (observed[neighbor] == 0) {
                support[side] = true;
                lowest = std::min(lowest, costmap_elevations_[neighbor]);
                highest = std::max(highest, costmap_elevations_[neighbor]);
              }
            }
          }
          const float spread = highest - lowest;
          if (has_obstacle || spread > max_support_height_diff || spread >= obstacle_height_) {
            break;
          }
          const bool vertical_support = support[0] && support[2];
          const bool horizontal_support = support[1] && support[3];
          const bool surrounded = radius == 1 ? vertical_support || horizontal_support :
            vertical_support && horizontal_support;
          if (surrounded && lowest - robot.z() >= min_relative_z_ &&
            highest - robot.z() <= max_relative_z_)
          {
            costmap.data[offset] = 0;
            break;
          }
        }
      }
    }
  }

  int8_t occupancyValue(double difference) const
  {
    return difference >= obstacle_height_ ? 100 : 0;
  }

  const std::string odom_frame_, robot_frame_, gravity_frame_, terrain_frame_;
  const double min_range_, max_range_, min_relative_z_, max_relative_z_, observation_timeout_;
  const double obstacle_height_;
  const bool fill_elevation_gaps_;
  const int min_points_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::StaticTransformBroadcaster terrain_tf_;
  std::optional<Eigen::Matrix3d> terrain_from_odom_;
  grid_map::GridMap grid_;
  std::vector<CellObservation> observations_;
  std::vector<float> costmap_elevations_;
  rclcpp::Time last_stamp_{0, 0, RCL_ROS_TIME};
  Cloud::ConstSharedPtr pending_;
  std::chrono::steady_clock::time_point pending_since_;
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr map_pub_;
  rclcpp::Publisher<Costmap>::SharedPtr costmap_pub_;
  rclcpp::Publisher<Cloud>::SharedPtr cloud_pub_;
  rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_;
  rclcpp::TimerBase::SharedPtr update_timer_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocalElevationMap>());
  rclcpp::shutdown();
  return 0;
}

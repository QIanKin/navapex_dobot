#include "plan_manage/plan_manager.hpp"
#include "rover_x1_control/rover_client.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <schedule_scheduler/msg/route_plan.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace navapex::local_planner::ros2_adapter
{
using Clock = std::chrono::steady_clock;
using OccupancyGrid = nav_msgs::msg::OccupancyGrid;
using RoutePlan = schedule_scheduler::msg::RoutePlan;
using RouteSegment = schedule_scheduler::msg::RouteSegment;

struct RoverSample
{
    rover_x1_control::RobotState state;
    double linear_acceleration = 0.0;
    double angular_acceleration = 0.0;
    Clock::time_point received;
    bool valid = false;
};

struct VelocityCommand
{
    double vx = 0.0;
    double wz = 0.0;
};

class LocalPlannerNode final : public rclcpp::Node
{
public:
    LocalPlannerNode()
        : Node("local_planner_node"),
          tf_buffer_(get_clock()),
          tf_listener_(tf_buffer_)
    {
        const std::string share = ament_index_cpp::get_package_share_directory(
            "navapex_local_planner_ros");
        const std::string config = share + "/config/";
        const std::string planner_config = declare_parameter(
            "planner_config", config + "plan_manager.json");
        const std::string optimizer_config = declare_parameter("optimizer_config", config + "ddr.json");
        const std::string robot_config = declare_parameter("robot_model_config", config + "robot.json");
        plan_manager_ = std::make_unique<plan_manage::PlanManager>(
            planner_config, optimizer_config, robot_config);

        const std::string plan_topic = declare_parameter("plan_topic", "/schedule/plan");
        const std::string costmap_topic = declare_parameter(
            "costmap_topic", "/perception/local_costmap");
        const std::string pose_topic = declare_parameter("pose_topic", "/localization/pose");
        const std::string robot_address = declare_parameter(
            "robot_address", "192.168.5.2:50051");
        base_frame_ = declare_parameter("base_frame", "base_link");
        velocity_frame_ = declare_parameter("rover_velocity_frame", "base_link");
        planner_period_ = declare_parameter("planner_period", 0.1);
        command_period_ = declare_parameter("command_period", 0.01);
        state_poll_period_ = declare_parameter("state_poll_period", 0.01);
        trajectory_visualization_period_ = declare_parameter("trajectory_visualization_period", 0.1);
        max_pose_age_ = declare_parameter("max_pose_age", 0.5);
        max_map_age_ = declare_parameter("max_map_age", 1.0);
        max_state_age_ = declare_parameter("max_state_age", 0.5);
        if (base_frame_.empty() || velocity_frame_.empty() ||
            !std::isfinite(planner_period_) || planner_period_ <= 0.0 ||
            !std::isfinite(command_period_) || command_period_ <= 0.0 ||
            !std::isfinite(state_poll_period_) || state_poll_period_ <= 0.0 ||
            !std::isfinite(trajectory_visualization_period_) || trajectory_visualization_period_ <= 0.0 ||
            !std::isfinite(max_pose_age_) || max_pose_age_ <= 0.0 ||
            !std::isfinite(max_map_age_) || max_map_age_ <= 0.0 ||
            !std::isfinite(max_state_age_) || max_state_age_ <= 0.0)
            throw std::invalid_argument("Invalid local planner node parameters");

        rover_command_ = std::make_unique<rover_x1_control::RoverClient>(robot_address);
        rover_state_ = std::make_unique<rover_x1_control::RoverClient>(robot_address);

        const auto plan_qos = rclcpp::QoS(1).reliable().transient_local();
        plan_sub_ = create_subscription<RoutePlan>(plan_topic, plan_qos,
            [this](RoutePlan::ConstSharedPtr message) {onPlan(*message);});
        costmap_sub_ = create_subscription<OccupancyGrid>(costmap_topic, rclcpp::QoS(1).reliable(),
            [this](OccupancyGrid::ConstSharedPtr message) {onCostmap(*message);});
        pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            pose_topic, rclcpp::SensorDataQoS(),
            [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {onPose(*message);});
        command_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
            "/local_planner/cmd_vel", rclcpp::QoS(10));
        measured_velocity_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
            "/local_planner/measured_velocity", rclcpp::QoS(10));
        trajectory_pub_ = create_publisher<nav_msgs::msg::Path>(
            "/local_planner/optimized_trajectory", rclcpp::QoS(10));

        const auto planner_group = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        const auto planner_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(planner_period_));
        planner_timer_ = create_wall_timer(planner_period,
            std::bind(&LocalPlannerNode::planOnce, this), planner_group);

        state_thread_ = std::thread(&LocalPlannerNode::pollRobotState, this);
        command_thread_ = std::thread(&LocalPlannerNode::sendLatestCommand, this);
        RCLCPP_INFO(get_logger(), "Planner period %.0f ms, velocity sequence duration %.0f ms",
                    planner_period_ * 1000.0, command_period_ * 1000.0);
    }

    ~LocalPlannerNode() override
    {
        running_.store(false);
        if (command_thread_.joinable()) command_thread_.join();
        if (state_thread_.joinable()) state_thread_.join();
        if (navigation_prepared_.load() && rover_command_)
        {
            rover_command_->send_velocity(0.0f, 0.0f, 0.0f,
                                          static_cast<float>(command_period_));
            rover_command_->stop_navigation();
        }
    }

private:
    void onPlan(const RoutePlan &message)
    {
        std::lock_guard<std::mutex> lock(input_mutex_);
        pending_plan_ = message;
        ++plan_revision_;
    }

    void onCostmap(const OccupancyGrid &message)
    {
        auto grid = std::make_shared<esdf::OccupancyGrid2D>();
        grid->frame_id = message.header.frame_id;
        grid->stamp_nanoseconds = rclcpp::Time(message.header.stamp).nanoseconds();
        grid->resolution = message.info.resolution;
        grid->width = static_cast<int>(message.info.width);
        grid->height = static_cast<int>(message.info.height);
        grid->origin_x = message.info.origin.position.x;
        grid->origin_y = message.info.origin.position.y;
        grid->origin_yaw = tf2::getYaw(message.info.origin.orientation);
        grid->data = message.data;

        std::lock_guard<std::mutex> lock(input_mutex_);
        occupancy_grid_ = std::move(grid);
        map_received_ = Clock::now();
        ++map_revision_;
    }

    void onPose(const geometry_msgs::msg::PoseStamped &message)
    {
        if (message.header.frame_id.empty()) return;
        std::lock_guard<std::mutex> lock(input_mutex_);
        localization_frame_ = message.header.frame_id;
        pose_received_ = Clock::now();
    }

    void pollRobotState()
    {
        rover_x1_control::RobotState previous;
        Clock::time_point previous_time{};
        double filtered_linear_acceleration = 0.0;
        double filtered_angular_acceleration = 0.0;
        bool have_previous = false;
        const auto period = std::chrono::duration<double>(state_poll_period_);

        while (running_.load())
        {
            rover_x1_control::RobotState measured;
            const Clock::time_point now = Clock::now();
            const bool success = rover_state_->get_state(measured);
            RoverSample sample;
            if (success)
            {
                if (have_previous)
                {
                    const double elapsed = std::chrono::duration<double>(now - previous_time).count();
                    if (elapsed > 1e-4)
                    {
                        const double linear_acceleration = (measured.vx - previous.vx) / elapsed;
                        const double angular_acceleration = (measured.wz - previous.wz) / elapsed;
                        filtered_linear_acceleration = 0.5 * filtered_linear_acceleration +
                            0.5 * linear_acceleration;
                        filtered_angular_acceleration = 0.5 * filtered_angular_acceleration +
                            0.5 * angular_acceleration;
                    }
                }
                previous = measured;
                previous_time = now;
                have_previous = true;
                sample.state = measured;
                sample.linear_acceleration = filtered_linear_acceleration;
                sample.angular_acceleration = filtered_angular_acceleration;
                sample.received = now;
                sample.valid = true;

                geometry_msgs::msg::TwistStamped message;
                message.header.stamp = this->now();
                message.header.frame_id = velocity_frame_;
                message.twist.linear.x = measured.vx;
                message.twist.linear.y = measured.vy;
                message.twist.angular.z = measured.wz;
                measured_velocity_pub_->publish(message);
            }

            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                rover_sample_ = sample;
            }
            std::this_thread::sleep_for(period);
        }
    }

    void sendLatestCommand()
    {
        const auto command_period = std::chrono::duration<float>(command_period_);
        while (running_.load())
        {
            if (navigation_prepared_.load())
            {
                VelocityCommand command;
                {
                    std::lock_guard<std::mutex> lock(command_mutex_);
                    command = latest_command_;
                }
                const bool sent = rover_command_->send_velocity(
                    static_cast<float>(command.vx), 0.0f,
                    static_cast<float>(command.wz), command_period.count());
                if (!sent)
                {
                    setCommand(0.0, 0.0);
                    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                                          "Rover velocity RPC failed; caching zero command");
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
            }
            else
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }

    void setCommand(double vx, double wz)
    {
        if (!std::isfinite(vx) || !std::isfinite(wz))
        {
            vx = 0.0;
            wz = 0.0;
        }
        {
            std::lock_guard<std::mutex> lock(command_mutex_);
            latest_command_ = {vx, wz};
        }

        geometry_msgs::msg::TwistStamped message;
        message.header.stamp = now();
        message.header.frame_id = base_frame_;
        message.twist.linear.x = vx;
        message.twist.angular.z = wz;
        command_pub_->publish(message);
    }

    void publishTrajectory(const traj_opt::DDRTrajectory *trajectory,
                           const std::string &frame_id)
    {
        nav_msgs::msg::Path path;
        path.header.stamp = now();
        path.header.frame_id = frame_id;
        if (trajectory && !trajectory->empty() && !frame_id.empty())
        {
            const double duration = trajectory->duration();
            if (std::isfinite(duration) && duration > 0.0)
            {
                const int intervals = std::max(1, static_cast<int>(std::ceil(
                    duration / trajectory_visualization_period_)));
                path.poses.reserve(static_cast<std::size_t>(intervals + 1));
                for (int index = 0; index <= intervals; ++index)
                {
                    const double time = duration * index / intervals;
                    const auto sample = trajectory->sample(time);
                    geometry_msgs::msg::PoseStamped pose;
                    pose.header = path.header;
                    pose.pose.position.x = sample.pose.position.x();
                    pose.pose.position.y = sample.pose.position.y();
                    pose.pose.orientation.z = std::sin(sample.pose.yaw * 0.5);
                    pose.pose.orientation.w = std::cos(sample.pose.yaw * 0.5);
                    path.poses.push_back(std::move(pose));
                }
            }
        }
        trajectory_pub_->publish(path);
    }

    bool installPlan(const RoutePlan &plan,
                     const std::shared_ptr<const esdf::OccupancyGrid2D> &grid)
    {
        if (plan.status != RoutePlan::READY)
        {
            route_active_ = false;
            route_segments_.clear();
            segment_index_ = 0;
            plan_manager_->reset();
            setCommand(0.0, 0.0);
            return true;
        }
        if (!grid || plan.segments.empty())
            return false;
        if (!navigation_prepared_.load())
        {
            if (!rover_command_->prepare_for_navigation())
            {
                RCLCPP_ERROR(get_logger(), "Cannot prepare Rover X1 for wheel-loco velocity commands");
                return false;
            }
            navigation_prepared_.store(true);
        }

        std::vector<std::vector<traj_opt::Pose2D>> segments;
        segments.reserve(plan.segments.size());
        try
        {
            for (const RouteSegment &segment : plan.segments)
            {
                const std::string source_frame = segment.path.header.frame_id.empty() ?
                    plan.header.frame_id : segment.path.header.frame_id;
                if (source_frame.empty() || segment.path.poses.empty())
                    return false;
                const auto transform = tf_buffer_.lookupTransform(
                    grid->frame_id, source_frame, tf2::TimePointZero);
                std::vector<traj_opt::Pose2D> path;
                path.reserve(segment.path.poses.size());
                for (const auto &source_pose : segment.path.poses)
                {
                    geometry_msgs::msg::PoseStamped pose = source_pose;
                    pose.header.frame_id = source_frame;
                    geometry_msgs::msg::PoseStamped transformed;
                    tf2::doTransform(pose, transformed, transform);
                    path.push_back({Eigen::Vector2d(transformed.pose.position.x,
                                                    transformed.pose.position.y),
                                    tf2::getYaw(transformed.pose.orientation)});
                }
                segments.push_back(std::move(path));
            }
        }
        catch (const tf2::TransformException &error)
        {
            RCLCPP_WARN(get_logger(), "Cannot transform route into %s: %s",
                        grid->frame_id.c_str(), error.what());
            return false;
        }

        std::string error;
        plan_manager_->reset();
        plan_manager_->setMap(*grid);
        if (!plan_manager_->setPath(segments.front(), grid->frame_id, &error))
        {
            RCLCPP_ERROR(get_logger(), "Cannot install route segment: %s", error.c_str());
            return false;
        }
        route_id_ = plan.plan_id;
        route_segments_ = std::move(segments);
        segment_index_ = 0;
        route_active_ = true;
        return true;
    }

    bool makeRobotState(const std::string &map_frame, const RoverSample &sample,
                        plan_manage::PlanarRobotState &state)
    {
        try
        {
            const auto transform = tf_buffer_.lookupTransform(
                map_frame, base_frame_, tf2::TimePointZero);
            state.pose.position = {transform.transform.translation.x,
                                   transform.transform.translation.y};
            state.pose.yaw = tf2::getYaw(transform.transform.rotation);

            geometry_msgs::msg::Vector3Stamped body_velocity;
            body_velocity.header.frame_id = velocity_frame_;
            body_velocity.vector.x = sample.state.vx;
            body_velocity.vector.y = sample.state.vy;
            geometry_msgs::msg::Vector3Stamped base_velocity;
            tf_buffer_.transform(body_velocity, base_velocity, base_frame_);
            state.linear_velocity = base_velocity.vector.x;

            geometry_msgs::msg::Vector3Stamped body_angular_velocity;
            body_angular_velocity.header.frame_id = velocity_frame_;
            body_angular_velocity.vector.z = sample.state.wz;
            geometry_msgs::msg::Vector3Stamped base_angular_velocity;
            tf_buffer_.transform(body_angular_velocity, base_angular_velocity, base_frame_);
            state.angular_velocity = base_angular_velocity.vector.z;

            geometry_msgs::msg::Vector3Stamped body_acceleration;
            body_acceleration.header.frame_id = velocity_frame_;
            body_acceleration.vector.x = sample.linear_acceleration;
            geometry_msgs::msg::Vector3Stamped base_acceleration;
            tf_buffer_.transform(body_acceleration, base_acceleration, base_frame_);
            state.linear_acceleration = base_acceleration.vector.x;
            state.angular_acceleration = sample.angular_acceleration;
            state.stamp_nanoseconds = now().nanoseconds();
            return true;
        }
        catch (const tf2::TransformException &error)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "Cannot transform base_link state into %s: %s",
                                 map_frame.c_str(), error.what());
            return false;
        }
    }

    void planOnce()
    {
        std::shared_ptr<const esdf::OccupancyGrid2D> grid;
        std::uint64_t map_revision = 0;
        std::uint64_t plan_revision = 0;
        std::optional<RoutePlan> pending_plan;
        std::string localization_frame;
        Clock::time_point pose_received;
        Clock::time_point map_received;
        {
            std::lock_guard<std::mutex> lock(input_mutex_);
            grid = occupancy_grid_;
            map_revision = map_revision_;
            plan_revision = plan_revision_;
            pending_plan = pending_plan_;
            localization_frame = localization_frame_;
            pose_received = pose_received_;
            map_received = map_received_;
        }

        if (grid && map_revision != installed_map_revision_)
        {
            try
            {
                plan_manager_->setMap(*grid);
                installed_map_revision_ = map_revision;
            }
            catch (const std::exception &error)
            {
                setCommand(0.0, 0.0);
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                                      "Cannot build ESDF from local costmap: %s", error.what());
                return;
            }
        }

        if (plan_revision != installed_plan_revision_ && pending_plan)
        {
            if (!installPlan(*pending_plan, grid))
            {
                setCommand(0.0, 0.0);
                return;
            }
            installed_plan_revision_ = plan_revision;
        }

        if (!route_active_)
        {
            setCommand(0.0, 0.0);
            return;
        }
        const Clock::time_point steady_now = Clock::now();
        if (!grid || grid->frame_id.empty() ||
            std::chrono::duration<double>(steady_now - map_received).count() > max_map_age_ ||
            localization_frame.empty() ||
            std::chrono::duration<double>(steady_now - pose_received).count() > max_pose_age_)
        {
            setCommand(0.0, 0.0);
            return;
        }

        RoverSample sample;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            sample = rover_sample_;
        }
        if (!sample.valid ||
            std::chrono::duration<double>(steady_now - sample.received).count() > max_state_age_)
        {
            setCommand(0.0, 0.0);
            return;
        }

        plan_manage::PlanarRobotState state;
        if (!makeRobotState(grid->frame_id, sample, state))
        {
            setCommand(0.0, 0.0);
            return;
        }

        plan_manage::PlanManagerResult result;
        try
        {
            result = plan_manager_->update(state);
        }
        catch (const std::exception &error)
        {
            route_active_ = false;
            plan_manager_->reset();
            setCommand(0.0, 0.0);
            publishTrajectory(nullptr, grid->frame_id);
            RCLCPP_ERROR(get_logger(), "Local planning threw an exception: %s", error.what());
            return;
        }
        if (result.segment_complete)
        {
            setCommand(0.0, 0.0);
            publishTrajectory(nullptr, grid->frame_id);
            ++segment_index_;
            if (segment_index_ >= route_segments_.size())
            {
                route_active_ = false;
                RCLCPP_INFO(get_logger(), "Route %s completed", route_id_.c_str());
                return;
            }
            std::string error;
            if (!plan_manager_->setPath(route_segments_[segment_index_], grid->frame_id, &error))
            {
                route_active_ = false;
                RCLCPP_ERROR(get_logger(), "Cannot install next route segment: %s", error.c_str());
            }
            return;
        }
        if (result.status == plan_manage::PlanStatus::InvalidInput ||
            result.status == plan_manage::PlanStatus::OptimizationFailed)
        {
            setCommand(0.0, 0.0);
            publishTrajectory(nullptr, grid->frame_id);
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "Local planning stopped: %s", result.message.c_str());
            return;
        }
        setCommand(result.linear_velocity, result.angular_velocity);
        publishTrajectory(result.status == plan_manage::PlanStatus::Tracking ?
            &result.trajectory : nullptr, grid->frame_id);
    }

    std::unique_ptr<plan_manage::PlanManager> plan_manager_;
    std::unique_ptr<rover_x1_control::RoverClient> rover_command_;
    std::unique_ptr<rover_x1_control::RoverClient> rover_state_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    std::string base_frame_;
    std::string velocity_frame_;
    double planner_period_ = 0.1;
    double command_period_ = 0.01;
    double state_poll_period_ = 0.01;
    double trajectory_visualization_period_ = 0.1;
    double max_pose_age_ = 0.5;
    double max_map_age_ = 1.0;
    double max_state_age_ = 0.5;

    std::mutex input_mutex_;
    std::optional<RoutePlan> pending_plan_;
    std::shared_ptr<const esdf::OccupancyGrid2D> occupancy_grid_;
    std::string localization_frame_;
    Clock::time_point pose_received_{};
    Clock::time_point map_received_{};
    std::uint64_t plan_revision_ = 0;
    std::uint64_t map_revision_ = 0;
    std::uint64_t installed_plan_revision_ = 0;
    std::uint64_t installed_map_revision_ = 0;

    std::mutex state_mutex_;
    RoverSample rover_sample_;
    std::mutex command_mutex_;
    VelocityCommand latest_command_;
    std::atomic<bool> running_{true};
    std::atomic<bool> navigation_prepared_{false};
    std::thread state_thread_;
    std::thread command_thread_;

    std::string route_id_;
    std::vector<std::vector<traj_opt::Pose2D>> route_segments_;
    std::size_t segment_index_ = 0;
    bool route_active_ = false;

    rclcpp::Subscription<RoutePlan>::SharedPtr plan_sub_;
    rclcpp::Subscription<OccupancyGrid>::SharedPtr costmap_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr command_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr measured_velocity_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr trajectory_pub_;
    rclcpp::TimerBase::SharedPtr planner_timer_;
};

} // namespace navapex::local_planner::ros2_adapter

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<navapex::local_planner::ros2_adapter::LocalPlannerNode>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    executor.remove_node(node);
    node.reset();
    rclcpp::shutdown();
    return 0;
}

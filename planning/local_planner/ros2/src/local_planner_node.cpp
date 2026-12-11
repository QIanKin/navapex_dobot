#include "plan_manage/plan_manager.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <schedule_scheduler/msg/route_plan.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace navapex::local_planner::ros2_adapter
{
using Clock = std::chrono::steady_clock;
using OccupancyGrid = nav_msgs::msg::OccupancyGrid;
using Odometry = nav_msgs::msg::Odometry;
using RoutePlan = schedule_scheduler::msg::RoutePlan;
using RouteSegment = schedule_scheduler::msg::RouteSegment;

struct VelocitySample
{
    geometry_msgs::msg::Twist velocity;
    rclcpp::Time stamp;
    Clock::time_point received{};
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
        const std::string optimizer_config = declare_parameter("optimizer_config", config + "diff.json");
        const std::string robot_config = declare_parameter("robot_model_config", config + "robot.json");
        plan_manager_ = std::make_unique<plan_manage::PlanManager>(
            planner_config, optimizer_config, robot_config);

        const std::string plan_topic = declare_parameter("plan_topic", "/schedule/plan");
        const std::string costmap_topic = declare_parameter(
            "costmap_topic", "/perception/local_costmap");
        const std::string pose_topic = declare_parameter("pose_topic", "/localization/pose");
        const std::string command_topic = declare_parameter("command_topic", "/planner/vel_cmd");
        const std::string odometry_topic = declare_parameter("odometry_topic", "/Odometry");
        base_frame_ = declare_parameter("base_frame", "base_link");
        planner_period_ = declare_parameter("planner_period", 0.1);
        command_repeat_period_ = declare_parameter("command_repeat_period", 0.02);
        trajectory_visualization_period_ = declare_parameter("trajectory_visualization_period", 0.1);
        max_pose_age_ = declare_parameter("max_pose_age", 0.5);
        max_map_age_ = declare_parameter("max_map_age", 1.0);
        max_state_age_ = declare_parameter("max_state_age", 0.5);
        if (base_frame_.empty() || command_topic.empty() || odometry_topic.empty() ||
            !std::isfinite(planner_period_) || planner_period_ <= 0.0 ||
            !std::isfinite(command_repeat_period_) || command_repeat_period_ <= 0.0 ||
            !std::isfinite(trajectory_visualization_period_) || trajectory_visualization_period_ <= 0.0 ||
            !std::isfinite(max_pose_age_) || max_pose_age_ <= 0.0 ||
            !std::isfinite(max_map_age_) || max_map_age_ <= 0.0 ||
            !std::isfinite(max_state_age_) || max_state_age_ <= 0.0)
            throw std::invalid_argument("Invalid local planner node parameters");

        const auto plan_qos = rclcpp::QoS(1).reliable().transient_local();
        plan_sub_ = create_subscription<RoutePlan>(plan_topic, plan_qos,
            [this](RoutePlan::ConstSharedPtr message) {onPlan(*message);});
        costmap_sub_ = create_subscription<OccupancyGrid>(costmap_topic, rclcpp::QoS(1).reliable(),
            [this](OccupancyGrid::ConstSharedPtr message) {onCostmap(*message);});
        pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            pose_topic, rclcpp::SensorDataQoS(),
            [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {onPose(*message);});
        odometry_sub_ = create_subscription<Odometry>(odometry_topic, rclcpp::SensorDataQoS().keep_last(1),
            [this](Odometry::ConstSharedPtr message) {onOdometry(*message);});
        chassis_command_pub_ = create_publisher<geometry_msgs::msg::Twist>(
            command_topic, rclcpp::QoS(1).reliable().durability_volatile());
        command_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
            "/local_planner/cmd_vel", rclcpp::QoS(10));
        measured_velocity_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
            "/local_planner/measured_velocity", rclcpp::QoS(10));
        trajectory_pub_ = create_publisher<nav_msgs::msg::Path>(
            "/local_planner/optimized_trajectory", rclcpp::QoS(10));

        planner_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        const auto planner_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(planner_period_));
        planner_timer_ = create_wall_timer(planner_period,
            std::bind(&LocalPlannerNode::planOnce, this), planner_group_);
        const auto command_repeat_period = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(command_repeat_period_));
        command_repeat_timer_ = create_wall_timer(command_repeat_period,
            std::bind(&LocalPlannerNode::trackOnce, this));

        RCLCPP_INFO(get_logger(), "Planner period %.0f ms, tracking period %.0f ms, output %s, velocity feedback %s",
                    planner_period_ * 1000.0, command_repeat_period_ * 1000.0,
                    command_topic.c_str(), odometry_topic.c_str());
    }

    void stop()
    {
        std::lock_guard<std::mutex> lock(command_mutex_);
        stopping_ = true;
        publishCommand(0.0, 0.0);
    }

private:
    struct ActiveCommand
    {
        std::shared_ptr<const plan_manage::PlanManagerResult> plan;
        std::shared_ptr<const esdf::EsdfMap2D> map;
        std::uint64_t route_revision = 0;
        plan_manage::PlanarRobotState state;
        Clock::time_point state_received;
        Clock::time_point expires;
    };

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

    void onOdometry(const Odometry &message)
    {
        if (message.child_frame_id.empty()) return;

        VelocitySample sample;
        sample.stamp = rclcpp::Time(message.header.stamp);
        sample.received = Clock::now();
        const auto &twist = message.twist.twist;
        const tf2::Vector3 linear(twist.linear.x, twist.linear.y, twist.linear.z);
        const tf2::Vector3 angular(twist.angular.x, twist.angular.y, twist.angular.z);
        try
        {
            // Odometry twist describes the child frame at its own origin.
            const auto base_from_body = tf_buffer_.lookupTransform(
                base_frame_, message.child_frame_id, sample.stamp);
            tf2::Quaternion rotation;
            tf2::fromMsg(base_from_body.transform.rotation, rotation);
            const auto &translation = base_from_body.transform.translation;
            const tf2::Vector3 body_origin_in_base(translation.x, translation.y, translation.z);
            const auto angular_base = tf2::quatRotate(rotation, angular);
            const auto linear_base = tf2::quatRotate(rotation, linear) +
                body_origin_in_base.cross(angular_base);
            sample.velocity.linear.x = linear_base.x();
            sample.velocity.linear.y = linear_base.y();
            sample.velocity.angular.z = angular_base.z();
        }
        catch (const tf2::TransformException &error)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "Cannot transform odometry velocity into %s: %s",
                                 base_frame_.c_str(), error.what());
            return;
        }
        const double vx = sample.velocity.linear.x;
        const double vy = sample.velocity.linear.y;
        const double wz = sample.velocity.angular.z;
        if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz))
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            velocity_sample_.reset();
            return;
        }
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (velocity_sample_)
            {
                const auto &previous = *velocity_sample_;
                const double dt = (sample.stamp - previous.stamp).seconds();
                const double receive_gap = std::chrono::duration<double>(
                    sample.received - previous.received).count();
                if (receive_gap <= max_state_age_ && dt <= 0.0)
                    return;
            }
            velocity_sample_ = sample;
        }

        geometry_msgs::msg::TwistStamped measured;
        measured.header.stamp = sample.stamp;
        measured.header.frame_id = base_frame_;
        measured.twist = sample.velocity;
        measured_velocity_pub_->publish(measured);
    }

    void publishCommand(double vx, double wz)
    {
        if (!std::isfinite(vx) || !std::isfinite(wz))
        {
            vx = 0.0;
            wz = 0.0;
        }
        geometry_msgs::msg::TwistStamped message;
        message.header.stamp = now();
        message.header.frame_id = base_frame_;
        message.twist.linear.x = vx;
        message.twist.angular.z = wz;
        chassis_command_pub_->publish(message.twist);
        last_published_vx_ = vx;
        last_command_time_ = Clock::now();
        command_pub_->publish(message);
    }

    void trackOnce()
    {
        std::optional<VelocitySample> sample;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            sample = velocity_sample_;
        }
        std::unique_lock<std::mutex> input_lock(input_mutex_, std::defer_lock);
        std::unique_lock<std::mutex> command_lock(command_mutex_, std::defer_lock);
        std::lock(input_lock, command_lock);
        if (stopping_ || !active_command_)
            return;

        const auto wall_now = Clock::now();
        auto &command = *active_command_;
        if (wall_now >= command.expires || plan_revision_ != command.route_revision || !sample ||
            wall_now - sample->received > std::chrono::duration<double>(max_state_age_) ||
            wall_now - pose_received_ > std::chrono::duration<double>(max_pose_age_) ||
            wall_now - map_received_ > std::chrono::duration<double>(max_map_age_) ||
            !occupancy_grid_ || occupancy_grid_->frame_id != command.map->frameId())
        {
            active_command_.reset();
            publishCommand(0.0, 0.0);
            return;
        }
        input_lock.unlock();

        double vx = command.plan->linear_velocity;
        double wz = command.plan->angular_velocity;
        if (command.plan->status == plan_manage::PlanStatus::Tracking)
        {
            plan_manage::PlanarRobotState state;
            // Odometry may arrive before its matching localization transform.
            if (sample->stamp.nanoseconds() > command.state.stamp_nanoseconds &&
                makeRobotState(command.map->frameId(), *sample, state, 0.0))
            {
                command.state = state;
                command.state_received = sample->received;
            }
            const auto execution_time = now().nanoseconds();
            const double command_dt = last_command_time_ == Clock::time_point{} ?
                command_repeat_period_ : std::clamp(std::chrono::duration<double>(
                    wall_now - last_command_time_).count(), 0.0, 2.0 * command_repeat_period_);
            if (wall_now - command.state_received > std::chrono::duration<double>(max_state_age_) ||
                !plan_manager_->trackTrajectory(*command.plan, command.state, execution_time,
                                                *command.map, last_published_vx_, command_dt, vx, wz))
            {
                active_command_.reset();
                publishCommand(0.0, 0.0);
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                    "Trajectory expired or tracking command failed the clearance check");
                return;
            }
        }
        publishCommand(vx, wz);
    }

    void publishTrajectory(const poly_traj::Trajectory<3> *trajectory,
                           const std::string &frame_id)
    {
        nav_msgs::msg::Path path;
        path.header.stamp = now();
        path.header.frame_id = frame_id;
        if (trajectory && trajectory->getPieceNum() > 0 && !frame_id.empty())
        {
            const double duration = trajectory->getTotalDuration();
            if (std::isfinite(duration) && duration > 0.0)
            {
                const int intervals = std::max(1, static_cast<int>(std::ceil(
                    duration / trajectory_visualization_period_)));
                path.poses.reserve(static_cast<std::size_t>(intervals + 1));
                for (int index = 0; index <= intervals; ++index)
                {
                    const double time = duration * index / intervals;
                    const Eigen::Vector3d sample = trajectory->getPos(time);
                    geometry_msgs::msg::PoseStamped pose;
                    pose.header = path.header;
                    pose.pose.position.x = sample.x();
                    pose.pose.position.y = sample.y();
                    pose.pose.orientation.z = std::sin(sample.z() * 0.5);
                    pose.pose.orientation.w = std::cos(sample.z() * 0.5);
                    path.poses.push_back(std::move(pose));
                }
            }
        }
        trajectory_pub_->publish(path);
    }

    bool installPlan(const RoutePlan &plan,
                     const std::shared_ptr<const esdf::OccupancyGrid2D> &grid)
    {
        // READY in the source scheduler and ACTIVE in older generated headers
        // share status value zero, which also preserves playback of recorded plans.
        if (plan.status != 0)
        {
            route_active_ = false;
            route_segments_.clear();
            segment_index_ = 0;
            plan_manager_->reset();
            return true;
        }
        if (!grid || plan.segments.empty())
            return false;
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

    bool makeRobotState(const std::string &map_frame, const VelocitySample &sample,
                        plan_manage::PlanarRobotState &state, double tf_timeout = 0.02)
    {
        try
        {
            // Localization publishes map -> odom in response to this same odometry sample.
            const auto transform = tf_buffer_.lookupTransform(
                map_frame, base_frame_, sample.stamp, rclcpp::Duration::from_seconds(tf_timeout));
            state.pose.position = {transform.transform.translation.x,
                                   transform.transform.translation.y};
            state.pose.yaw = tf2::getYaw(transform.transform.rotation);

            state.linear_velocity = sample.velocity.linear.x;
            state.angular_velocity = sample.velocity.angular.z;
            // FAST-LIO /Odometry supplies twist, not acceleration. Keep the
            // Diff boundary acceleration at zero instead of differentiating
            // noisy 10 Hz velocity samples.
            state.stamp_nanoseconds = sample.stamp.nanoseconds();
            return true;
        }
        catch (const tf2::TransformException &error)
        {
            if (tf_timeout > 0.0)
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                     "Cannot transform base_link state into %s: %s",
                                     map_frame.c_str(), error.what());
            return false;
        }
    }

    void stopPlanning(const std::shared_ptr<const esdf::OccupancyGrid2D> &grid)
    {
        {
            std::lock_guard<std::mutex> lock(command_mutex_);
            active_command_.reset();
            if (!stopping_)
                publishCommand(0.0, 0.0);
        }
        if (grid && !grid->frame_id.empty())
            publishTrajectory(nullptr, grid->frame_id);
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
                std::lock_guard<std::mutex> lock(command_mutex_);
                if (active_command_ && active_command_->map->frameId() == grid->frame_id)
                    active_command_->map = plan_manager_->map();
            }
            catch (const std::exception &error)
            {
                stopPlanning(grid);
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                                      "Cannot build ESDF from local costmap: %s", error.what());
                return;
            }
        }

        if (plan_revision != installed_plan_revision_ && pending_plan)
        {
            stopPlanning(grid);
            if (!installPlan(*pending_plan, grid))
            {
                return;
            }
            installed_plan_revision_ = plan_revision;
        }

        if (!route_active_)
        {
            stopPlanning(grid);
            return;
        }
        const auto have_fresh_map_and_pose = [&](Clock::time_point time) {
            return grid && !grid->frame_id.empty() && !localization_frame.empty() &&
                time - map_received <= std::chrono::duration<double>(max_map_age_) &&
                time - pose_received <= std::chrono::duration<double>(max_pose_age_);
        };
        if (!have_fresh_map_and_pose(Clock::now()))
        {
            stopPlanning(grid);
            return;
        }

        std::optional<VelocitySample> sample;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            sample = velocity_sample_;
        }
        if (!sample || Clock::now() - sample->received > std::chrono::duration<double>(max_state_age_))
        {
            stopPlanning(grid);
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "Waiting for fresh odometry velocity");
            return;
        }

        plan_manage::PlanarRobotState state;
        if (!makeRobotState(grid->frame_id, *sample, state))
        {
            stopPlanning(grid);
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
            stopPlanning(grid);
            RCLCPP_ERROR(get_logger(), "Local planning threw an exception: %s", error.what());
            return;
        }
        if (result.segment_complete)
        {
            stopPlanning(grid);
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
            stopPlanning(grid);
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "Local planning stopped: %s", result.message.c_str());
            return;
        }
        const auto finished = Clock::now();
        if (!have_fresh_map_and_pose(finished) ||
            finished - sample->received > std::chrono::duration<double>(max_state_age_))
        {
            stopPlanning(grid);
            return;
        }
        const auto plan = std::make_shared<const plan_manage::PlanManagerResult>(std::move(result));
        {
            std::scoped_lock lock(input_mutex_, command_mutex_);
            if (stopping_ || plan_revision_ != plan_revision)
                return;
            active_command_ = ActiveCommand{plan, plan_manager_->map(), plan_revision, state,
                sample->received, finished + std::chrono::duration_cast<Clock::duration>(
                    std::chrono::duration<double>(2.0 * planner_period_))};
        }
        publishTrajectory(plan->status == plan_manage::PlanStatus::Tracking ?
            &plan->trajectory : nullptr, grid->frame_id);
    }

    std::unique_ptr<plan_manage::PlanManager> plan_manager_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    std::string base_frame_;
    double planner_period_ = 0.1;
    double command_repeat_period_ = 0.02;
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
    std::optional<VelocitySample> velocity_sample_;
    std::mutex command_mutex_;
    std::optional<ActiveCommand> active_command_;
    double last_published_vx_ = 0.0;
    Clock::time_point last_command_time_{};
    bool stopping_ = false;

    std::string route_id_;
    std::vector<std::vector<traj_opt::Pose2D>> route_segments_;
    std::size_t segment_index_ = 0;
    bool route_active_ = false;

    rclcpp::Subscription<RoutePlan>::SharedPtr plan_sub_;
    rclcpp::Subscription<OccupancyGrid>::SharedPtr costmap_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    rclcpp::Subscription<Odometry>::SharedPtr odometry_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr chassis_command_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr command_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr measured_velocity_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr trajectory_pub_;
    rclcpp::CallbackGroup::SharedPtr planner_group_;
    rclcpp::TimerBase::SharedPtr planner_timer_;
    rclcpp::TimerBase::SharedPtr command_repeat_timer_;
};

} // namespace navapex::local_planner::ros2_adapter

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<navapex::local_planner::ros2_adapter::LocalPlannerNode>();
    const auto context = node->get_node_base_interface()->get_context();
    context->add_pre_shutdown_callback([node = std::weak_ptr(node)] {
        if (const auto planner = node.lock())
            planner->stop();
    });
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    executor.remove_node(node);
    if (rclcpp::ok(context))
        rclcpp::shutdown(context);
    return 0;
}

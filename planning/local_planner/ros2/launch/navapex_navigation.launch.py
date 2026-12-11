import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def default_map_file():
    for root in Path(__file__).resolve().parents:
        for relative_path in (
            "localization/map/map.pcd",
            "tmp/local_rviz/map.pcd",
            "localization/map/map_01.pcd",
        ):
            candidate = root / relative_path
            if candidate.is_file():
                return str(candidate)
    return "/home/robot/navapex_dobot/localization/map/map.pcd"


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    pose_topic = LaunchConfiguration("pose_topic")
    goal_topic = LaunchConfiguration("goal_topic")
    map_file_path = LaunchConfiguration("map_file_path")
    pose_z_offset = LaunchConfiguration("pose_z_offset")
    obstacle_height = LaunchConfiguration("obstacle_height")
    trajectory_visualization_period = LaunchConfiguration("trajectory_visualization_period")

    localization_launch = PathJoinSubstitution([
        FindPackageShare("fast_lio2_bridge"),
        "launch",
        "rover_localization.launch.py",
    ])
    elevation_launch = PathJoinSubstitution([
        FindPackageShare("local_elevation_map"),
        "launch",
        "local_elevation_map.launch.py",
    ])

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("start_lidar", default_value="true"),
        DeclareLaunchArgument("pose_topic", default_value="/localization/pose"),
        DeclareLaunchArgument("goal_topic", default_value="/goal_pose"),
        DeclareLaunchArgument("pose_z_offset", default_value="0.49"),
        DeclareLaunchArgument("robot_radius", default_value="0.30"),
        DeclareLaunchArgument("obstacle_height", default_value="0.20"),
        DeclareLaunchArgument("trajectory_visualization_period", default_value="0.1"),
        DeclareLaunchArgument(
            "map_file_path",
            default_value=os.environ.get("NAVAPEX_MAP_PCD", default_map_file()),
            description="PCD used by FAST-LIO localization. Defaults to the PCD referenced by the schedule map.",
        ),
        DeclareLaunchArgument("command_topic", default_value="/planner/vel_cmd"),
        DeclareLaunchArgument("odometry_topic", default_value="/Odometry"),
        DeclareLaunchArgument("command_repeat_period", default_value="0.02"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(localization_launch),
            launch_arguments={
                "map_file_path": map_file_path,
                "use_sim_time": use_sim_time,
                "start_lidar": LaunchConfiguration("start_lidar"),
                "rviz": "false",
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(elevation_launch),
            launch_arguments={
                "use_sim_time": use_sim_time,
                "cloud_topic": "/cloud_registered_body",
                "odom_frame": "odom",
                "robot_frame": "base_link",
                "gravity_frame": "map",
                "obstacle_height": obstacle_height,
            }.items(),
        ),
        Node(
            package="schedule_scheduler",
            executable="scheduler",
            name="schedule_scheduler",
            output="screen",
            parameters=[{
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                "pose_topic": pose_topic,
                "goal_topic": goal_topic,
                "base_frame": "base_link",
                "pose_z_offset": ParameterValue(pose_z_offset, value_type=float),
                "robot_radius": ParameterValue(LaunchConfiguration("robot_radius"), value_type=float),
            }],
        ),
        Node(
            package="navapex_local_planner_ros",
            executable="local_planner_node",
            name="local_planner_node",
            output="screen",
            parameters=[{
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                "pose_topic": pose_topic,
                "plan_topic": "/schedule/plan",
                "costmap_topic": "/perception/local_costmap",
                "command_topic": LaunchConfiguration("command_topic"),
                "odometry_topic": LaunchConfiguration("odometry_topic"),
                "base_frame": "base_link",
                "planner_period": 0.1,
                "command_repeat_period": ParameterValue(
                    LaunchConfiguration("command_repeat_period"), value_type=float),
                "trajectory_visualization_period": ParameterValue(
                    trajectory_visualization_period, value_type=float),
            }],
        ),
    ])
